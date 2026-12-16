"""lowSpeedLaneDeparture (user request 2026-12-16): below the minimum steering speed openpilot does not steer; hands off
the wheel and close to a lane line, selfdrived warns with sound. Alert only."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived import low_speed_lane_alert as m
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Priority
from openpilot.selfdrive.selfdrived.low_speed_lane_alert import LowSpeedLaneAlert, line_gaps

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
TRAVERSE_MIN = 10 / 3.6
NEAR = (-0.05, 0.4)     # the left line 5 cm inside the threshold
FAR = (0.4, 0.4)


def frame(**kw):
  args = {'lat_expected': True, 'lat_active': False, 'v_ego': 7 / 3.6, 'min_steer_speed': TRAVERSE_MIN,
          'standstill': False, 'drive': True, 'blinker': False, 'lane_change': False, 'steering_pressed': False,
          'model_ok': True, 'model_age': 0.02, 'gaps': NEAR}
  args.update(kw)
  return args


def run(alert, t0, t1, dt=0.01, **kw):
  """Frames from t0 to t1 (exclusive); the times the alert was raised."""
  out = []
  n = round((t1 - t0) / dt)
  for i in range(n):
    t = t0 + i * dt
    if alert.update(t, **frame(**kw)):
      out.append(round(t, 3))
  return out


def warm(alert, t=100.0, **kw):
  """Hands off and no blinker for long enough before t, the line far."""
  run(alert, t - 6.0, t, dt=0.1, **{**kw, 'gaps': FAR})
  return alert


def at(t):
  return pytest.approx(t, abs=0.015)   # frames are 10 ms apart, and float sums land just either side


def test_warns_after_the_line_has_been_near_for_a_moment_and_stays_while_it_holds():
  a = warm(LowSpeedLaneAlert())
  on = run(a, 100.0, 103.0)
  assert on[0] == at(100.3)
  assert on[-1] == at(102.99)


@pytest.mark.parametrize('kw', [
  {'lat_expected': False},                     # openpilot would not steer anyway (not engaged, no Always Lateral)
  {'lat_active': True},                        # openpilot steers (after its first second, below)
  {'v_ego': TRAVERSE_MIN + 1.01},              # above the minimum steering speed and its margin
  {'v_ego': 2 / 3.6},                          # a walk: parking
  {'standstill': True},
  {'drive': False},
  {'lane_change': True},
  {'model_ok': False},
  {'gaps': (None, None)},                      # no line seen
  {'gaps': (0.01, 0.01)},                      # both lines just outside the threshold
])
def test_no_warning_when_a_condition_is_missing(kw):
  a = warm(LowSpeedLaneAlert(), **kw)
  assert run(a, 100.0, 102.0, **kw) == []


def test_a_recent_blinker_or_wheel_touch_holds_it_off():
  a = warm(LowSpeedLaneAlert())
  a.update(99.0, **frame(blinker=True, gaps=FAR))
  assert run(a, 100.0, 103.9) == []                    # 5 s after the blinker
  assert run(a, 103.9, 104.5)[0] == at(104.3)
  a = warm(LowSpeedLaneAlert())
  a.update(99.5, **frame(steering_pressed=True, gaps=FAR))
  assert run(a, 100.0, 101.0)[0] == at(100.8)   # 1 s of hands off, then 0.3 s near


def test_steering_that_just_turned_on_still_counts_as_off():
  # the Traverse EPS torque takes about 0.5 s to build after latActive turns on (log check 2026-12-16)
  a = warm(LowSpeedLaneAlert())
  a.update(99.95, **frame(lat_active=True, v_ego=TRAVERSE_MIN + 0.1, gaps=FAR))
  on = run(a, 100.0, 101.5, lat_active=True, v_ego=TRAVERSE_MIN + 0.1)
  assert on[0] == at(100.3) and on[-1] == at(100.94)   # ends when latActive is 1 s old,
  assert on[-1] - on[0] < m.MIN_ON_S                                          # inside the minimum on time too


def test_minimum_on_time_unless_the_driver_steers():
  a = warm(LowSpeedLaneAlert())
  assert len(run(a, 100.0, 100.32)) == 1
  on = run(a, 100.32, 102.5, gaps=FAR)          # the line moved away at once: still shown to 1.5 s
  assert on[-1] == at(101.8)
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  assert a.update(100.4, **frame(steering_pressed=True)) is False   # the driver steers: it ends at once


def test_a_one_frame_dropout_of_the_near_line_does_not_re_arm():
  # Codex review 2026-12-16 round 3 B-1: the near line's probability dipped for one 20 Hz frame, the far line stayed
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  a.update(100.35, **frame(steering_pressed=True))      # the driver steered: it ends
  run(a, 100.36, 101.0)
  run(a, 101.0, 101.05, gaps=(None, 0.4))               # the left line missed for one model frame
  assert run(a, 101.05, 108.0) == []                    # never moved away: no second warning
  run(a, 108.0, 111.1, gaps=(None, 0.4))                # not seen for over 3 s while the model is current: re-armed
  assert run(a, 111.1, 112.0)[0] == at(111.4)


def test_the_other_side_still_warns_after_one_side_did():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  a.update(100.35, **frame(steering_pressed=True))
  assert run(a, 106.0, 107.0, gaps=(0.3, -0.05))[0] == at(106.3)   # the right line, armed all along


def test_a_stale_model_sample_never_counts_as_near():
  # Codex review 2026-12-16 round 3 B-2: one near sample, then modelV2 stalls for 0.4 s
  a = warm(LowSpeedLaneAlert())
  out = []
  for i in range(60):
    t = 100.0 + i * 0.01
    out += [t] if a.update(t, **frame(model_age=round(t - 100.0, 3))) else []
  assert out == []
  assert run(a, 100.6, 101.0, model_age=0.2) == []      # over the 0.15 s limit throughout
  assert run(a, 101.0, 101.5, model_age=0.05)[0] == at(101.3)


def test_nothing_is_assumed_from_before_the_first_frame():
  # Codex review 2026-12-16 round 3 B-4: the wheel and blinker holds count from the first frame (a restart, say)
  a = LowSpeedLaneAlert()
  on = run(a, 0.0, 6.0)
  assert on and on[0] == at(5.3)                        # the 5 s blinker hold, then 0.3 s near


def test_disengaging_or_steering_ends_it_inside_the_minimum_time():
  # documented: the driver steering, openpilot steering for 1 s, or openpilot no longer meant to steer end it at once
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 100.32)
  assert a.update(100.5, **frame(lat_expected=False, gaps=FAR)) is False


def test_once_per_approach_then_again_after_moving_away_and_the_cooldown():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 101.0)
  a.update(101.0, **frame(steering_pressed=True))      # the driver took the wheel
  assert run(a, 102.1, 110.0) == []                    # still near: not again
  run(a, 110.0, 110.5, gaps=(0.1, 0.4))                # a little away, not enough to re-arm
  assert run(a, 110.5, 112.0) == []
  run(a, 112.0, 112.5, gaps=FAR)                       # well away: re-armed
  assert run(a, 112.5, 113.0)[0] == at(112.8)


def test_cooldown_after_an_alert_that_ended():
  a = warm(LowSpeedLaneAlert())
  run(a, 100.0, 102.0)
  run(a, 102.0, 102.1, gaps=FAR)                       # ended at 102.0, re-armed
  assert run(a, 102.1, 106.0) == []                    # near again within 5 s
  assert run(a, 106.0, 107.5)[0] == at(107.0)


def lines(left_y, right_y, left_p=0.9, right_p=0.9):
  ll = [SimpleNamespace(y=[0.0]) for _ in range(4)]
  ll[1].y, ll[2].y = [left_y], [right_y]
  return ll, [0.1, left_p, right_p, 0.1]


def test_line_gaps_from_the_car_s_centre_with_the_stock_ldw_camera_offset():
  left, right = line_gaps(*lines(-1.17, 1.12))
  assert left == pytest.approx(-0.02) and right == pytest.approx(0.01)   # 1.15 m from the centre, 4 cm off the camera
  assert line_gaps(*lines(-1.17, 1.12, left_p=0.4)) == (None, pytest.approx(0.01))
  assert line_gaps([], []) == (None, None)


def test_event_is_a_permanent_take_the_wheel_warning_with_sound():
  assert set(EVENTS[EventName.lowSpeedLaneDeparture]) == {ET.PERMANENT}
  alert = EVENTS[EventName.lowSpeedLaneDeparture][ET.PERMANENT]
  assert alert.audible_alert == AudibleAlert.warningSoft and alert.visual_alert == VisualAlert.steerRequired
  assert alert.priority == Priority.MID > EVENTS[EventName.belowSteerSpeed][ET.WARNING](
    car.CarParams(minSteerSpeed=TRAVERSE_MIN), car.CarState(), None, True, 0, None).priority
  assert alert.alert_text_1 == "핸들을 잡으세요"


def test_selfdrived_feeds_it_from_carcontrol_and_the_model():
  from pathlib import Path
  src = Path(m.__file__).with_name('selfdrived.py').read_text()
  block = src[src.index('self.low_speed_lane.update('):src.index('self.events.add(EventName.lowSpeedLaneDeparture)')]
  for part in ("(self.active or CS.alwaysLateral) and CS.latEnabled", "self.sm['carControl'].latActive",
               "self.CP.minSteerSpeed", "CS.steeringPressed", "line_gaps(md.laneLines, md.laneLineProbs)",
               "self.sm.valid['modelV2'] and self.sm.alive['modelV2']", "model_age=now - self.sm.logMonoTime['modelV2']"):
    assert part in block, part
