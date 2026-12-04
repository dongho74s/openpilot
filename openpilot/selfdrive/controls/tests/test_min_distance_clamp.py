"""Minimum-distance clamp (min_distance_clamp.py, ported from aabc88/openpilot ej, user request 2026-11-18): it replaces
the laneless view offsets. Signs as carrot logs them: model y + right, curvature + right."""
import ast
import importlib
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import min_distance_clamp as mdc
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_JERK, clip_curvature, lateral_jerk_limit

ROOT = Path(__file__).resolve().parents[3]
X = np.linspace(0.0, 100.0, 33)


def line(y):
  return NS(x=list(X), y=[float(y)] * len(X), t=list(np.linspace(0, 10, 33)))


def model(path_y=0.0, left=-1.75, right=1.75, l_prob=0.9, r_prob=0.9, left_edge=-3.5, right_edge=3.5, edge_std=0.2):
  return NS(position=NS(x=list(X), y=[float(path_y)] * len(X)),
            laneLines=[line(-5.25), line(left), line(right), line(5.25)],
            laneLineProbs=[0.5, l_prob, r_prob, 0.5],
            roadEdges=[line(left_edge), line(right_edge)], roadEdgeStds=[edge_std, edge_std])


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self, dt=0.01):
    self.t += dt
    return self.t


def run(c, md, v, seconds, settings=mdc.ClampSettings(), lane_changing=False, clock=None):
  clock = clock or Clock()
  out = 0.0
  for _ in range(int(round(seconds / 0.01))):
    out = c.update(md, v, lane_changing, settings, now=clock())
  return out, clock


def test_centred_in_the_lane_changes_nothing():
  c = mdc.ClampSteerCorrector()
  out, _ = run(c, model(), 25.0, 2.0)
  assert out == 0.0 and not c.alert_active


def test_too_close_to_the_left_line_steers_right_and_eases_in():
  c = mdc.ClampSteerCorrector()
  md = model(path_y=-1.75 + 0.85)            # 85 cm from the left line, 50 cm inside the 1.35 m bound
  clock = Clock()
  first = c.update(md, 25.0, False, mdc.ClampSettings(), now=clock())
  assert first == 0.0                        # starts from zero ...
  out, _ = run(c, md, 25.0, 0.1, clock=clock)
  assert 0 < out < 0.002                     # ... and eases in (filter and slew limit) ...
  out, _ = run(c, md, 25.0, 3.0, clock=clock)
  ahead = 25.0 * mdc.LOOKAHEAD_TIME
  expected = min(2 * (0.50 - mdc.DEADZONE) / ahead ** 2, mdc.MAX_LAT_ACCEL / 25.0 ** 2)
  assert out == pytest.approx(expected, rel=1e-3)   # + = right, away from the left line (pure pursuit on the excess)
  assert c.alert_active


def test_too_close_to_the_right_line_steers_left():
  c = mdc.ClampSteerCorrector()
  out, _ = run(c, model(path_y=1.75 - 0.95), 25.0, 2.0)
  assert out < 0


def pursuit(excess, v=25.0):
  return 2 * excess / (v * mdc.LOOKAHEAD_TIME) ** 2


def test_only_the_part_beyond_ten_centimetres_is_corrected_and_in_proportion():
  c = mdc.ClampSteerCorrector()
  bound = -1.75 + 1.35
  out, clock = run(c, model(path_y=bound - 0.08), 25.0, 3.0)               # 8 cm past the bound: nothing
  assert out == 0.0 and not c.correcting
  out, clock = run(c, model(path_y=bound - 0.15), 25.0, 3.0, clock=clock)  # 15 cm: 5 cm worth
  assert out == pytest.approx(pursuit(0.05), rel=1e-2)
  out, clock = run(c, model(path_y=bound - 0.25), 25.0, 3.0, clock=clock)  # 25 cm: 15 cm worth, three times as much
  assert out == pytest.approx(pursuit(0.15), rel=1e-2)
  out, clock = run(c, model(path_y=bound - 0.12), 25.0, 3.0, clock=clock)  # back to 12 cm: 2 cm worth, not held at 15
  assert out == pytest.approx(pursuit(0.02), rel=1e-2) and c.correcting
  out, clock = run(c, model(path_y=bound - 0.05), 25.0, 3.0, clock=clock)  # under 10 cm: eased out to 0
  assert out == 0.0 and not c.correcting


def test_a_plan_flickering_around_the_old_thresholds_gives_a_steady_correction():
  # 2026-11-30 Traverse: the plan went past 20 cm, the correction switched on, the plan fell under 10 cm within
  # 0.2-0.5 s and it switched off again, 9 times in 32 s. Here the plan flips between 8 and 22 cm every 0.25 s: the
  # correction settles on the average excess and ripples only a little, instead of going between 0 and full.
  c = mdc.ClampSteerCorrector()
  bound, clock, outs = -1.75 + 1.35, Clock(), []
  for i in range(40):                                                       # 10 s
    out, clock = run(c, model(path_y=bound - (0.22 if i % 2 else 0.08)), 25.0, 0.25, clock=clock)
    if i >= 20:
      outs.append(out)
  mean = pursuit(0.15 - mdc.DEADZONE)                                        # the average violation is 15 cm
  assert min(outs) > 0.4 * mean and max(outs) < 1.6 * mean


def test_a_single_frame_spike_barely_moves_it():
  c = mdc.ClampSteerCorrector()
  bound = -1.75 + 1.35
  _, clock = run(c, model(), 25.0, 1.0)
  out, clock = run(c, model(path_y=bound - 0.60), 25.0, 0.05, clock=clock)   # one 20 Hz model frame 60 cm past
  peak = out
  for _ in range(100):
    peak = max(peak, run(c, model(), 25.0, 0.01, clock=clock)[0])
  assert peak < 0.2 * pursuit(0.60 - mdc.DEADZONE)


def test_it_lets_go_more_slowly_than_it_takes_hold():
  # at 30 km/h a correction is big enough for the rate limits to show: it grows at most SLEW_RATE, shrinks at most
  # RELEASE_RATE, so letting go of a full correction takes longer than taking hold of it
  c, clock, v = mdc.ClampSteerCorrector(), Clock(), 8.3
  far = model(path_y=-1.75 + 0.85)                                            # 50 cm past the bound
  full = min(pursuit(0.50 - mdc.DEADZONE, v), mdc.curvature_cap(v))
  last, t_hold = 0.0, 0.0
  while (out := c.update(far, v, False, mdc.ClampSettings(), now=clock())) < 0.9 * full:
    assert out - last <= mdc.SLEW_RATE * 0.01 + 1e-12
    last, t_hold = out, t_hold + 0.01
  last = run(c, far, v, 3.0, clock=clock)[0]
  t_release = 0.0
  while (out := c.update(model(), v, False, mdc.ClampSettings(), now=clock())) > 0.1 * full:
    assert last - out <= mdc.RELEASE_RATE * 0.01 + 1e-12
    last, t_release = out, t_release + 0.01
  assert t_release > 1.5 * t_hold


def test_a_side_that_breaks_does_not_carry_its_push_over_to_the_other_side():
  # Codex review 2026-12-04: the left line it was pushing away from breaks in the same frame the plan goes 30 cm past
  # the right bound. The correction must not keep growing to the right on the left side's filtered history.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  out, clock = run(c, model(path_y=-1.75 + 0.85, edge_std=0.9), v, 0.25, settings=s1, clock=clock)
  assert out > 0
  broken = model(path_y=1.75 - 1.35 + 0.30, edge_std=0.9)
  broken.laneLines[1].x = []
  before, crossed = out, None
  for i in range(100):
    out = c.update(broken, v, False, s1, now=clock())
    assert out <= before + 1e-12                                              # never further right
    if crossed is None and out < 0:
      crossed = (i + 1) * 0.01
  assert crossed is not None and crossed < 0.5                                # and soon to the left


def test_losing_every_boundary_lets_go_and_never_pushes_harder():
  # Codex review 2026-12-04: the lines fade (probability 0.9 -> 0.2) with unsure road edges right after a violation
  # starts. With nothing left to measure against, the correction must not grow (nor ding) on the filtered history.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  out, clock = run(c, model(path_y=-1.75 + 0.85, edge_std=0.9), v, 0.15, settings=s1, clock=clock)
  assert out > 0
  alert_before, before = c.alert_active, out
  gone = model(path_y=-1.75 + 0.85, l_prob=0.2, r_prob=0.2, edge_std=0.9)
  for _ in range(300):
    out = c.update(gone, v, False, s1, now=clock())
    assert out <= before + 1e-12
    assert c.alert_active <= alert_before
  assert out == 0.0


def test_one_frame_past_the_other_bound_does_not_wipe_a_steady_correction():
  # Codex review 2 (2026-12-04): both lines valid, a steady 50 cm push off the left bound, then one 20 Hz model frame
  # 11 cm past the right bound. The filter is there for such a frame; it must not throw the left history away.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 25.0, mdc.ClampSettings(gain=1.0)
  left = model(path_y=-1.75 + 0.85)
  steady, clock = run(c, left, v, 3.0, settings=s1, clock=clock)
  assert steady == pytest.approx(pursuit(0.50 - mdc.DEADZONE, v), rel=1e-3)
  lowest, clock = run(c, model(path_y=1.75 - 1.35 + 0.11), v, 0.05, settings=s1, clock=clock)
  back = None
  for i in range(200):
    out = c.update(left, v, False, s1, now=clock())
    lowest = min(lowest, out)
    if back is None and out >= 0.9 * steady:
      back = (i + 1) * 0.01
  assert lowest > 0.6 * steady                                                # 1e97e3eb: 0.16
  assert back is not None and back < 0.5                                      # 1e97e3eb: 0.83 s


def test_a_plan_now_and_then_one_frame_the_other_way_still_gets_corrected():
  # Codex review 2: four frames 20 cm past the left bound, one 11 cm past the right, over and over
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 25.0, mdc.ClampSettings(gain=1.0)
  outs = []
  for i in range(200):
    path = 1.75 - 1.35 + 0.11 if i % 5 == 4 else -1.75 + 1.35 - 0.20
    out, clock = run(c, model(path_y=path), v, 0.05, settings=s1, clock=clock)
    if i >= 40:
      outs.append(out)
  assert min(outs) > 0                                                        # 1e97e3eb: 0 throughout


def test_it_never_crosses_zero_on_a_filter_that_the_current_frame_does_not_back():
  # Codex review 2: a left push, then the plan past the right bound long enough to bring the output nearly to 0, then
  # back to the middle of the lane. Nothing asks for a right-hand correction any more, so none may start.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  out, clock = run(c, model(path_y=-1.75 + 0.85), v, 3.0, settings=s1, clock=clock)
  assert out > 0
  step = mdc.SLEW_RATE * 0.05
  for _ in range(200):                                                        # one model frame at a time
    out, clock = run(c, model(path_y=1.75 - 1.35 + 0.50), v, 0.05, settings=s1, clock=clock)
    if 0 < out <= step + 1e-12:
      break
  assert 0 < out <= step + 1e-12
  last = out
  for _ in range(200):
    out = c.update(model(), v, False, s1, now=clock())
    assert 0.0 <= out <= last + 1e-12                                         # 1e97e3eb: -8.7e-5 for 470 ms
    last = out
  assert out == 0.0


def test_the_side_it_pushed_off_breaking_lets_go_at_once_when_the_other_side_is_fine():
  # Codex review 2: the left line it was pushing off breaks, the right line is fine and the plan is inside it. The
  # left history must go with the left line: it starts letting go in the very next cycle (1e97e3eb held 160 ms).
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  before, clock = run(c, model(path_y=-1.75 + 0.85, edge_std=0.9), v, 0.25, settings=s1, clock=clock)
  assert before > 0
  broken = model(path_y=-1.75 + 0.85, edge_std=0.9)
  broken.laneLines[1].x = []
  last, t = before, 0.0
  while last > 0.0:
    out = c.update(broken, v, False, s1, now=clock())
    assert out < last                                                         # every cycle a little less
    assert last - out <= mdc.RELEASE_RATE * 0.01 + 1e-12                      # at the letting-go rate
    last, t = out, t + 0.01
  assert t <= before / mdc.RELEASE_RATE + 0.02


@pytest.mark.parametrize("edge_y", [-1.80, -1.86])   # the plan 11 cm / 5 cm past the edge's bound
@pytest.mark.parametrize("gain", [1.0, 0.2])
def test_a_line_flickering_against_the_road_edge_behind_it_keeps_the_lines_correction(edge_y, gain):
  # Codex reviews 3-5 (2026-12-04): the left line (prob 0.9) is lost for one model frame in five (0.2) and the sure
  # road edge just behind it takes over. The plan is 20 cm past the line's bound four frames in five, so the swaps must
  # neither wipe the filter (f9775d70: 0 throughout) nor cut it to the edge's smaller violation (most of it gone). In
  # the edge's frames it may let go a little: at most RELEASE_RATE for one model frame.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=gain)
  line_only = gain * pursuit(0.20 - mdc.DEADZONE, v)
  outs = []
  for i in range(200):
    md = model(path_y=-0.60, left_edge=edge_y, edge_std=0.4, l_prob=0.2 if i % 5 == 4 else 0.9)
    out, clock = run(c, md, v, 0.05, settings=s1, clock=clock)
    if i >= 40:
      outs.append(out)
  assert min(outs) >= 0.98 * line_only - mdc.RELEASE_RATE * 0.05
  assert max(outs) <= line_only + 1e-9


def test_a_swap_in_the_frame_the_plan_comes_back_inside_lets_go_at_once():
  # Codex review 5: the line's bound swapped for the road edge's in the same frame the plan comes back inside both.
  # The line's history moves out with the bound (41 cm), past 0, so it goes (48beb16a held it 160 ms).
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  before, clock = run(c, model(path_y=-0.90, left_edge=-2.04, edge_std=0.2), v, 0.25, settings=s1, clock=clock)
  assert before > 0
  back = model(path_y=-0.35, left_edge=-2.04, edge_std=0.2, l_prob=0.2)
  out = c.update(back, v, False, s1, now=clock())
  assert before - out == pytest.approx(mdc.RELEASE_RATE * 0.01)
  assert c.violation < mdc.DEADZONE


@pytest.mark.parametrize("inward", [True, False])
@pytest.mark.parametrize("pre", [0.25, 3.0])
def test_a_swap_as_the_plan_comes_back_inside_both_bounds_lets_go_no_later_than_no_swap(inward, pre):
  # Codex review 6: the left road edge (bound -0.81) swapped for the left line (-0.40), or the other way, in the same
  # frame the plan comes back inside both. 255498f4 moved the history in by the bound's 41 cm and held 430 ms.
  v, s1 = 8.3, mdc.ClampSettings(gain=1.0)
  old_prob, new_prob = (0.2, 0.9) if inward else (0.9, 0.2)
  far = -0.81 - 0.50 if inward else -0.40 - 0.50                    # 50 cm past the bound it starts with

  def released(swap):
    c, clock = mdc.ClampSteerCorrector(), Clock()
    run(c, model(path_y=far, left_edge=-2.04, edge_std=0.2, l_prob=old_prob), v, pre, settings=s1, clock=clock)
    back = model(path_y=-0.35, left_edge=-2.04, edge_std=0.2, l_prob=new_prob if swap else old_prob)
    last, first_drop, zero = c.correction, None, None
    assert last > 0
    for i in range(300):
      out = c.update(back, v, False, s1, now=clock())
      if first_drop is None and out < last:
        first_drop = i
      if out == 0.0:
        zero = i
        break
      last = out
    return first_drop, zero
  with_swap, without = released(True), released(False)
  assert with_swap[0] <= without[0] and with_swap[1] <= without[1]


def test_a_swap_with_no_bound_on_the_other_side_stays_a_number():
  # Codex review 5: no bound on the right (line unseen, edge unsure), the left line swapped for the sure left edge.
  # 48beb16a filled the missing right bound with -inf and the filter became NaN for good.
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)

  def md(l_prob, path_y=-0.90):
    m = model(path_y=path_y, left_edge=-2.04, l_prob=l_prob, r_prob=0.2)
    m.roadEdgeStds = [0.2, 0.9]
    return m
  before, clock = run(c, md(0.9), v, 0.25, settings=s1, clock=clock)
  assert before > 0
  last = before
  for _ in range(100):
    out = c.update(md(0.2), v, False, s1, now=clock())
    assert np.isfinite(out) and np.isfinite(c.violation) and out <= last + 1e-12
    last = out
  out, clock = run(c, md(0.9), v, 3.0, settings=s1, clock=clock)
  assert np.isfinite(out) and out == pytest.approx(pursuit(0.50 - mdc.DEADZONE, v), rel=1e-3)


def test_a_speed_that_is_not_a_number_is_a_protective_stop():
  # Codex review 6: carState.vEgo NaN for one cycle made the cap NaN and the output NaN after the reset
  c, clock = mdc.ClampSteerCorrector(), Clock()
  out, clock = run(c, model(path_y=-1.75 + 0.85), 25.0, 3.0, clock=clock)
  assert out > 0 and c.alert_active
  for v in (float('nan'), float('inf')):
    assert c.update(model(path_y=-1.75 + 0.85), v, False, mdc.ClampSettings(), now=clock()) == 0.0
    assert c.violation == 0.0 and not c.alert_active
  out, clock = run(c, model(path_y=-1.75 + 0.85), 25.0, 3.0, clock=clock)
  assert out > 0


def test_a_number_that_is_not_one_resets_it():
  c, clock = mdc.ClampSteerCorrector(), Clock()
  run(c, model(path_y=-1.75 + 0.85), 25.0, 1.0, clock=clock)
  c.violation = float('nan')
  out = c.update(model(path_y=-1.75 + 0.85), 25.0, False, mdc.ClampSettings(), now=clock())
  assert out == 0.0 and c.violation == 0.0
  out, clock = run(c, model(path_y=-1.75 + 0.85), 25.0, 3.0, clock=clock)
  assert out > 0


def test_a_line_that_fades_to_a_road_edge_the_plan_is_inside_lets_go_at_once():
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  before, clock = run(c, model(path_y=-1.75 + 0.85, edge_std=0.2), v, 0.25, settings=s1, clock=clock)
  assert before > 0
  faded = model(path_y=-1.75 + 0.85, l_prob=0.2, edge_std=0.2)     # the left edge (-3.5) is far: nothing to keep off
  out = c.update(faded, v, False, s1, now=clock())
  assert before - out == pytest.approx(mdc.RELEASE_RATE * 0.01)


def test_a_line_swapped_for_a_road_edge_the_plan_breaks_by_less_than_ten_cm_lets_go_at_once():
  # Codex review 4: 50 cm past the left line's bound, then the line fades and the sure road edge takes over; the plan
  # is 9 cm past that, which asks for nothing. The line's history must not hold the correction (9dfd2717: 280 ms).
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  before, clock = run(c, model(path_y=-0.90, left_edge=-2.04, edge_std=0.2), v, 0.25, settings=s1, clock=clock)
  assert before > 0
  swapped = model(path_y=-0.90, left_edge=-2.04, edge_std=0.2, l_prob=0.2)
  last = before
  while last > 0.0:
    out = c.update(swapped, v, False, s1, now=clock())
    assert last - out == pytest.approx(min(mdc.RELEASE_RATE * 0.01, last))
    last = out


def broken_edges_both_x_empty(md):
  md.roadEdges[0].x = md.roadEdges[1].x = []


def broken_edges_one_point(md):
  for e in md.roadEdges:
    e.x, e.y = [], e.y[:1]


def broken_edges_only_the_left_one_left(md):
  md.roadEdges = [md.roadEdges[0]]
  md.roadEdges[0].x, md.roadEdges[0].y = [], md.roadEdges[0].y[:2]


@pytest.mark.parametrize("breakage", [broken_edges_both_x_empty, broken_edges_one_point,
                                      broken_edges_only_the_left_one_left])
def test_sure_road_edges_breaking_stops_at_once(breakage):
  # Codex reviews 3 and 4: no lines, steering off sure road edges, then their arrays stop fitting together. That is
  # broken data, a protective stop, not an edge that is no longer seen (which eases out over seconds).
  c, clock, v, s1 = mdc.ClampSteerCorrector(), Clock(), 8.3, mdc.ClampSettings(gain=1.0)
  edges_only = dict(l_prob=0.2, r_prob=0.2, edge_std=0.2)
  out, clock = run(c, model(path_y=-2.80, **edges_only), v, 3.0, settings=s1, clock=clock)
  assert out > 0.005 and c.alert_active
  md = model(path_y=-2.80, **edges_only)
  breakage(md)
  assert c.update(md, v, False, s1, now=clock()) == 0.0
  assert not c.alert_active


def test_lane_change_and_turn_signal_hold_it_off_for_two_seconds_after():
  c = mdc.ClampSteerCorrector()
  md = model(path_y=-1.75 + 0.9)
  out, clock = run(c, md, 25.0, 1.0, lane_changing=True)
  assert out == 0.0
  out, clock = run(c, md, 25.0, 1.9, clock=clock)
  assert out == 0.0                          # still in the hold-off
  out, clock = run(c, md, 25.0, 1.0, clock=clock)
  assert out > 0


def test_off_switches_and_low_speed():
  md = model(path_y=-1.75 + 0.9)
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0, settings=mdc.ClampSettings(enabled=False))[0] == 0.0
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0, settings=mdc.ClampSettings(gain=0.0))[0] == 0.0
  assert run(mdc.ClampSteerCorrector(), md, 1.0, 2.0)[0] == 0.0           # 3.6 km/h: faded out
  c = mdc.ClampSteerCorrector()
  run(c, md, 25.0, 2.0, settings=mdc.ClampSettings(alert=False))
  assert not c.alert_active and c.correction > 0                          # alert off: the correction still works


def test_unseen_line_falls_back_to_a_sure_road_edge_only():
  md = model(path_y=-3.5 + 0.8, l_prob=0.1, left_edge=-3.5, edge_std=0.2)   # no left line, 80 cm from the edge
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0)[0] > 0
  md = model(path_y=-3.5 + 0.8, l_prob=0.1, left_edge=-3.5, edge_std=0.8)   # unsure edge: no bound
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0)[0] == 0.0


def test_narrow_lane_goes_to_its_middle():
  lo, hi = mdc.bounds(-1.2, 1.2, 0.0, 0.0, True, True, 9.0, 9.0, mdc.ClampSettings())
  assert lo > hi and float(mdc.clamp_target(0.5, lo, hi)) == pytest.approx(0.0)


def test_bad_model_data_gives_no_correction():
  c = mdc.ClampSteerCorrector()
  md = model(path_y=-1.0)
  md.position = NS(x=[], y=[])
  assert run(c, md, 25.0, 1.0)[0] == 0.0
  md = model(path_y=float('nan'))
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 1.0)[0] == 0.0


def test_alert_cools_down_for_five_seconds():
  c = mdc.ClampSteerCorrector()
  clock = Clock()
  run(c, model(path_y=-1.75 + 0.9), 25.0, 2.0, clock=clock)
  assert c.alert_active
  run(c, model(), 25.0, 1.0, clock=clock)
  assert not c.alert_active
  run(c, model(path_y=-1.75 + 0.9), 25.0, 2.0, clock=clock)
  assert not c.alert_active                  # within the cooldown: the correction works, no new ding
  run(c, model(path_y=-1.75 + 0.9), 25.0, 3.0, clock=clock)
  assert c.alert_active


class FakeParams:
  def __init__(self, values=None, raises=False):
    self.values, self.raises = values or {}, raises

  def get(self, key, return_default=False):
    if self.raises:
      raise RuntimeError("UnknownKeyName")
    return self.values.get(key)


def test_settings_read_with_safe_fallbacks():
  s = mdc.read_clamp_settings(FakeParams({"ClampEnable": False, "ClampMinDistLane": 150, "ClampMinDistEdge": 100,
                                          "ClampSteerGain": 15, "ClampSteerAlert": False}))
  assert s == mdc.ClampSettings(False, 1.5, 1.0, 1.5, False)
  assert mdc.read_clamp_settings(FakeParams(raises=True)) == mdc.ClampSettings()
  bad = mdc.read_clamp_settings(FakeParams({"ClampMinDistLane": 5000, "ClampSteerGain": -3, "ClampEnable": "x"}))
  assert bad == mdc.ClampSettings()


@pytest.mark.parametrize("setting, expected", [(20, 2.0), (50, 5.0), (75, 7.5), (100, 10.0), (19, MAX_LATERAL_JERK),
                                               (101, MAX_LATERAL_JERK), (None, MAX_LATERAL_JERK), (True, MAX_LATERAL_JERK),
                                               ("60", MAX_LATERAL_JERK), (60.0, MAX_LATERAL_JERK)])
def test_jerk_limit_setting(setting, expected):
  assert lateral_jerk_limit(setting) == pytest.approx(expected)


def test_jerk_limit_sets_how_fast_curvature_may_change():
  v = 20.0
  for jerk in (2.0, 5.0, 8.0):
    out, _ = clip_curvature(v, 0.0, 0.05, 0.0, max_lat_jerk=jerk)
    assert out == pytest.approx(jerk / v ** 2 * 0.01)
  assert clip_curvature(v, 0.0, 0.05, 0.0)[0] == pytest.approx(MAX_LATERAL_JERK / v ** 2 * 0.01)   # stock default


def lane_planner():
  if 'openpilot.common.params_pyx' not in sys.modules:
    try:
      importlib.import_module('openpilot.common.params_pyx')
    except ImportError:
      stub = ModuleType('openpilot.common.params')
      stub.Params = lambda: FakeParams()
      sys.modules['openpilot.common.params'] = stub
  return importlib.import_module('openpilot.selfdrive.controls.lib.lane_planner_2').LanePlanner()


def test_lane_mode_path_clamp_bounds_only_the_violation():
  lp = lane_planner()
  lp.ll_x, lp.lll_y, lp.rll_y = X, np.full(33, -1.75), np.full(33, 1.75)
  lp.l_prob = lp.r_prob = 0.9
  lp.edges_valid = False
  path = np.stack([X, np.linspace(0.0, -0.9, 33), np.zeros(33)], axis=1)   # drifting left toward the line
  out = lp.apply_min_distance_clamp(path.copy(), 25.0)
  assert np.allclose(out[:10, 1], path[:10, 1])                           # untouched where it keeps its distance
  assert out[:, 1].min() == pytest.approx(-1.75 + 1.35)                   # pushed back to the bound, no further
  assert lp.clamp_sides == "L" and lp.clamp_max_correction == pytest.approx(0.9 - 0.4)
  lp.lane_change_multiplier = 0.0                                         # during a lane change: off
  assert np.allclose(lp.apply_min_distance_clamp(path.copy(), 25.0)[:, 1], path[:, 1])
  lp.lane_change_multiplier = 1.0
  lp.clamp_settings = mdc.ClampSettings(enabled=False)
  assert np.allclose(lp.apply_min_distance_clamp(path.copy(), 25.0)[:, 1], path[:, 1])


def test_controlsd_reads_the_settings_once_a_second_not_per_cycle():
  src = (ROOT / "selfdrive" / "controls" / "controlsd.py").read_text()
  tree = ast.parse(src)
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "Controls")
  calls = {}
  for fn in (n for n in cls.body if isinstance(n, ast.FunctionDef)):
    for node in ast.walk(fn):
      if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr in (
          'read_clamp_settings', 'read_lat_jerk_limit'):
        calls.setdefault(fn.name, []).append(node.func.attr)
  assert set(calls) == {'__init__', 'update'}                             # never from state_control (100 Hz)
  update = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update')
  assert "self.sm.frame % 100 == 0" in ast.get_source_segment(src, update)
  state_control = ast.get_source_segment(src, next(
    n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'state_control'))
  assert not any(key in state_control for key in ('"Clamp', '"LatJerkMax"', 'read_clamp_settings('))


# ---- Codex cross-review (2026-11-18) R1-R7

def settled(md=None, v=25.0):
  c = mdc.ClampSteerCorrector()
  out, clock = run(c, md or model(path_y=-1.75 + 0.9), v, 2.0)
  assert out > 0.001
  return c, clock


@pytest.mark.parametrize("change", ["lane_change", "disabled", "gain0", "unusable", "bad_data", "slow"])
def test_protective_stops_are_immediate_not_eased(change):
  c, clock = settled()
  md, v, settings, lane_changing, usable = model(path_y=-1.75 + 0.9), 25.0, mdc.ClampSettings(), False, True
  if change == "lane_change":
    lane_changing = True
  elif change == "disabled":
    settings = mdc.ClampSettings(enabled=False)
  elif change == "gain0":
    settings = mdc.ClampSettings(gain=0.0)
  elif change == "unusable":
    usable = False
  elif change == "bad_data":
    md.position = NS(x=[], y=[])
  elif change == "slow":
    v = 1.0
  out = c.update(md, v, lane_changing, settings, now=clock(), usable=usable)
  assert out == 0.0 and not c.alert_active                # the very next cycle (R1, R3)


def test_lane_change_outside_laneless_still_holds_it_off_and_ends_the_alert():
  c, clock = settled()
  assert c.alert_active
  md = model(path_y=-1.75 + 0.9)
  for _ in range(30):                                     # lane mode / not steering, a lane change meanwhile (R4)
    assert c.update(md, 25.0, True, mdc.ClampSettings(), now=clock(), usable=False) == 0.0
  assert not c.alert_active
  out, clock = run(c, md, 25.0, 1.9, clock=clock)         # back in laneless: still in the 2 s hold-off
  assert out == 0.0
  out, clock = run(c, md, 25.0, 1.0, clock=clock)
  assert out > 0 and not c.alert_active                   # correcting again, but within the 5 s alert cooldown


def test_output_stays_under_the_current_speeds_cap_while_speeding_up():
  c = mdc.ClampSteerCorrector()
  md = model(path_y=-1.75 + 0.35)                         # a 1 m violation: the target sits at the cap
  v, clock = 9.0, Clock()
  for _ in range(300):
    c.update(md, v, False, mdc.ClampSettings(), now=clock())
  for _ in range(20):                                     # 3 m/s^2 for 0.2 s (R5)
    v += 0.03
    out = c.update(md, v, False, mdc.ClampSettings(), now=clock())
    assert abs(out) <= mdc.curvature_cap(v) + 1e-12


def test_one_bad_side_does_not_take_the_other_sides_bound():
  md = model(path_y=-1.75 + 0.95, right=float('nan'))     # a NaN right line (R6)
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0)[0] > 0
  md = model(path_y=-1.75 + 0.95)
  md.roadEdges = [NS(x=[], y=[0.0, 0.0]), NS(x=[], y=[0.0, 0.0])]   # unusable edges, not needed with both lines
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0)[0] > 0


def test_lane_mode_path_clamp_rests_for_turn_signals_and_two_seconds_after():
  lp = lane_planner()
  lp.ll_x, lp.lll_y, lp.rll_y = X, np.full(33, -1.75), np.full(33, 1.75)
  lp.l_prob = lp.r_prob = 0.9
  lp.edges_valid = False
  path = np.stack([X, np.full(33, -0.8), np.zeros(33)], axis=1)
  t = 1000.0
  assert np.allclose(lp.apply_min_distance_clamp(path.copy(), 25.0, True, now=t)[:, 1], path[:, 1])   # signal on (R2)
  assert np.allclose(lp.apply_min_distance_clamp(path.copy(), 25.0, False, now=t + 1.9)[:, 1], path[:, 1])
  assert lp.apply_min_distance_clamp(path.copy(), 25.0, False, now=t + 2.1)[:, 1].min() > -0.8   # clamps again


def test_selfdrived_ignores_a_stale_clamp_flag():
  src = (ROOT / "selfdrive" / "selfdrived" / "selfdrived.py").read_text()
  line = next(ln for ln in src.splitlines() if "clampSteerActive" in ln and ln.strip().startswith("if "))
  assert "valid['controlsState']" in line and "alive['controlsState']" in line          # R7


# ---- Codex re-check (2026-11-18): the two remaining data-error cases

def test_both_boundaries_broken_stops_at_once():
  for broken in ("nan", "empty_x"):
    c, clock = settled()
    md = model(path_y=-1.75 + 0.9)
    if broken == "nan":
      md.laneLines[1].y = [float('nan')] * 33
      md.laneLines[2].y = [float('nan')] * 33
    else:
      md.laneLines[1].x = []
      md.laneLines[2].x = []
    md.roadEdgeStds = [0.9, 0.9]                       # no sure edge to fall back on
    assert c.update(md, 25.0, False, mdc.ClampSettings(), now=clock()) == 0.0, broken
    assert not c.alert_active


def test_one_sides_empty_line_keeps_the_other_sides_line():
  md = model(path_y=-1.75 + 0.95, edge_std=0.9)
  md.laneLines[2].y = []                               # the right line's array is empty
  assert run(mdc.ClampSteerCorrector(), md, 25.0, 2.0)[0] > 0


def test_a_broken_line_keeps_blocking_the_road_edge_while_it_stays_broken():
  for side in (1, 2):
    c = mdc.ClampSteerCorrector()
    out, clock = run(c, model(path_y=-1.75 + 0.9 if side == 1 else 1.75 - 0.9, left_edge=-2.0, right_edge=2.0), 25.0, 2.0)
    assert abs(out) > 0.001
    md = model(path_y=-1.75 + 0.9 if side == 1 else 1.75 - 0.9, left_edge=-2.0, right_edge=2.0)
    md.laneLines[1].x = []
    md.laneLines[2].x = []
    for _ in range(200):                                  # 2 s of the same broken message (Codex re-check 3)
      assert c.update(md, 25.0, False, mdc.ClampSettings(), now=clock()) == 0.0
    good = model(path_y=-1.75 + 0.9 if side == 1 else 1.75 - 0.9, left_edge=-2.0, right_edge=2.0)
    out, clock = run(c, good, 25.0, 2.0, clock=clock)     # the lines come back: it corrects again
    assert out != 0.0


# ---- Codex review of the same clamp in huni6 cluster_egpu 27595aa7 (F2): broken edge or line arrays must not stop
# plannerd

def test_lane_mode_path_clamp_survives_broken_edge_and_line_arrays():
  lp = lane_planner()
  md = NS(laneLines=[line(-5.25), line(-1.75), line(1.75), line(5.25)], laneLineProbs=[0.5, 0.9, 0.9, 0.5],
          laneLineStds=[0.1, 0.1, 0.1, 0.1], roadEdges=[line(-3.5), line(3.5)], roadEdgeStds=[0.2, 0.2],
          meta=NS(desireState=[]))
  md.roadEdges[0].x = []                                  # t and y whole, x empty
  lp.parse_model(md)
  assert not lp.edges_valid
  lp.l_prob = lp.r_prob = 0.9
  path = np.stack([X, np.full(33, -0.95), np.zeros(33)], axis=1)
  out = lp.apply_min_distance_clamp(path.copy(), 25.0, now=500.0)
  assert out[:, 1].min() == pytest.approx(-0.40)           # the lines still bound it
  lp.lll_y = np.zeros(5)                                  # a line message that does not fit its x
  out = lp.apply_min_distance_clamp(path.copy(), 25.0, now=501.0)
  assert np.allclose(out[:, 1], path[:, 1])               # no line bound, no usable edge: left as it is
  lp.edges_valid, lp.edge_x = True, np.zeros(2)            # and edges that still break the interpolation
  out = lp.apply_min_distance_clamp(path.copy(), 25.0, now=502.0)
  assert np.allclose(out[:, 1], path[:, 1])


# ---- parse_model takes the lines and the edges only from whole arrays, so neither get_d_path nor the clamp stops
# plannerd on a broken model message (Codex review of e516320e)

class PlannerParams:
  def get_int(self, key, block=False, return_default=False):
    return 0

  def get_float(self, key, block=False, return_default=False):
    return 0.0


def lane_message(left=-1.75, right=1.75, **kw):
  md = model(left=left, right=right, **kw)
  md.laneLineStds = [0.1, 0.1, 0.1, 0.1]
  md.meta = NS(desireState=[0.0] * 8)
  return md


def planner():
  lp = lane_planner()
  lp.params = PlannerParams()
  return lp


def plan_once(lp, md, now):
  lp.parse_model(md)
  lp.lanefull_mode, lp.d_prob_count = True, 1000                 # lane mode, past its one second wait
  path = np.stack([X, np.full(33, -0.95), np.zeros(33)], axis=1)
  path, _ = lp.get_d_path(NS(), 25.0, np.linspace(0.0, 10.0, 33), path, 0.0)
  return lp.apply_min_distance_clamp(path, 25.0, now=now)


BROKEN_LINES = {
  "no lane lines": lambda md: setattr(md, 'laneLines', []),
  "short left line y": lambda md: setattr(md.laneLines[1], 'y', [-1.5] * 5),
  "empty right line y": lambda md: setattr(md.laneLines[2], 'y', []),
  "short line x": lambda md: setattr(md.laneLines[1], 'x', list(X[:5])),
  "empty right line x": lambda md: setattr(md.laneLines[2], 'x', []),
  "short right line t": lambda md: setattr(md.laneLines[2], 't', [0.0] * 5),
  "short probs": lambda md: setattr(md, 'laneLineProbs', [0.5]),
  "no stds": lambda md: setattr(md, 'laneLineStds', []),
}

BROKEN_EDGES = {
  "no road edges": lambda md: setattr(md, 'roadEdges', []),
  "one road edge": lambda md: setattr(md, 'roadEdges', md.roadEdges[:1]),
  "no edge stds": lambda md: setattr(md, 'roadEdgeStds', []),
  "short right edge y": lambda md: setattr(md.roadEdges[1], 'y', [3.5] * 5),
  "empty left edge t": lambda md: setattr(md.roadEdges[0], 't', []),
}


@pytest.mark.parametrize("name", BROKEN_LINES)
def test_broken_lane_lines_keep_the_last_whole_ones(name):
  first = lane_message()
  BROKEN_LINES[name](first)
  assert np.all(np.isfinite(plan_once(planner(), first, now=500.0)))   # broken from the start: the initial arrays

  lp = planner()
  plan_once(lp, lane_message(), now=500.0)
  md = lane_message(left=-1.5, right=1.5, l_prob=0.6, r_prob=0.6)    # every other value differs as well
  BROKEN_LINES[name](md)
  out = plan_once(lp, md, now=501.0)
  assert np.allclose(lp.lll_y, -1.75) and np.allclose(lp.rll_y, 1.75)
  assert len(lp.ll_x) == len(lp.ll_t) == 33 and lp.lll_prob == pytest.approx(0.9)
  assert np.all(np.isfinite(out))


@pytest.mark.parametrize("name", BROKEN_EDGES)
def test_broken_road_edges_fall_back_to_the_lines(name):
  lp = planner()
  plan_once(lp, lane_message(), now=500.0)
  assert lp.edges_valid
  md = lane_message()
  BROKEN_EDGES[name](md)
  out = plan_once(lp, md, now=501.0)
  assert not lp.edges_valid and lp.le_y is lp.lll_y and lp.re_y is lp.rll_y
  assert np.all(np.isfinite(out))


def test_short_desire_state_is_ignored():
  lp = planner()
  md = lane_message()
  md.meta.desireState = [0.0, 0.0, 0.0, 0.7]                   # stops before laneChangeRight
  lp.parse_model(md)
  assert lp.l_lane_change_prob == 0.0 and lp.r_lane_change_prob == 0.0
  md.meta.desireState = [0.0, 0.0, 0.0, 0.7, 0.2, 0.0, 0.0, 0.0]
  lp.parse_model(md)
  assert lp.l_lane_change_prob == pytest.approx(0.7) and lp.r_lane_change_prob == pytest.approx(0.2)


def test_broken_lane_lines_are_held_half_a_second_then_count_as_unseen():
  lp = planner()
  hold = sys.modules[type(lp).__module__].LINES_HOLD_FRAMES
  assert hold == 10                                             # 0.5 s of 20 Hz model messages
  plan_once(lp, lane_message(), now=500.0)
  broken = lane_message()
  broken.laneLines = []
  now = 500.0
  for _ in range(hold):                            # held: a dropped message or two changes nothing
    now += 0.05
    plan_once(lp, broken, now=now)
  assert lp.lll_prob == pytest.approx(0.9) and lp.rll_prob == pytest.approx(0.9)
  out = plan_once(lp, broken, now=now + 0.05)                  # then the stale lines are no longer trusted
  assert lp.lll_prob == 0.0 and lp.rll_prob == 0.0 and lp.d_prob == 0.0
  assert np.allclose(lp.lll_y, -1.75) and np.all(np.isfinite(out))   # but stay whole for the arithmetic
  plan_once(lp, lane_message(), now=now + 0.1)                 # a whole message brings them back at once
  assert lp.lll_prob == pytest.approx(0.9) and lp.lines_broken_frames == 0
