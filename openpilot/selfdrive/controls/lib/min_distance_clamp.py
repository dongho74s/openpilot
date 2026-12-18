"""Minimum-distance clamp: keeps the car a minimum distance away from the lane lines, or from the road edge on a side
where no line is seen.

Ported from aabc88/openpilot `ej` (2026-11-17, commits be252819 18c0344b 399efba7 916a79f0 6a06a6ce 2c50e890) and
replaces carrot's laneless view offsets (LanelessCenterOffset / LanelessEdgeOffset / LanelessLineGap), which moved
the car by shifting what the model sees.

- Lane mode: LanePlanner.apply_min_distance_clamp (lane_planner_2.py) bounds the final path the lateral planner
  follows; it only moves the path where it breaks the bound, and only by as much.
- Laneless: steering follows the model's own curvature, so the planner's path never reaches the wheel. controlsd adds
  ClampSteerCorrector's curvature to the model's: zero unless the model's plan, one second ahead, comes closer to a
  line than the bound by more than 10 cm, and then a pure-pursuit nudge for the part beyond those 10 cm, capped at
  1.5 m/s^2 and 0.02 1/m. It grows and shrinks with that excess; it is never switched on or off (see
  ClampSteerCorrector for why).

Settings are read by controlsd once a second and by the lateral planner with its other settings (2 Hz), never per
control cycle (ej read eight Params files every 10 ms in controlsd). Signs (as carrot logs them, checked with GPS heading): model y is + to the right
(laneLines[1] is the left line, negative), curvature is + for a right turn.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

PROB_ON = 0.5           # a lane line counts once its probability goes above this ...
PROB_OFF = 0.3          # ... and stops counting only below this (no flicker at the boundary)
EDGE_STD_MAX = 0.5      # the road edge is used only when the model is this sure of it (std, m)
EDGE_STD_MARGIN = 0.4   # and taken this many of its stds inward (as lane_planner_2 parses the edges)
FADE_IN_KPH = (5.0, 10.0)   # off below 5 km/h, full from 10 km/h (crosswalks, parking lines)

DEFAULT_MIN_LANE_M = 1.35   # car centre to a lane line (lane_planner_2 KEEP_MIN_DISTANCE_FROM_LANE)
DEFAULT_MIN_EDGE_M = 1.15   # car centre to the road edge (KEEP_MIN_DISTANCE_FROM_EDGELANE)
MIN_LANE_RANGE_CM = (60, 200)
MIN_EDGE_RANGE_CM = (40, 180)
GAIN_RANGE = (0, 20)        # x0.1
GAIN_MAX = 2.0

# laneless steering correction
LOOKAHEAD_TIME = 1.0                     # s: where it looks (speed x 1 s) ...
LOOKAHEAD_MIN, LOOKAHEAD_MAX = 5.0, 30.0   # ... within these distances, m
MAX_LAT_ACCEL = 1.5                      # m/s^2 the correction itself may add
MAX_CURVATURE = 0.02                     # 1/m, so it never oversteers at low speed
DEADZONE = 0.10                          # m: the plan may break the bound by this much; only the excess is corrected
VIOLATION_TAU = 0.3                      # s: low-pass on the violation (the plan and the lines jitter frame to frame)
SLEW_RATE = 0.01                         # 1/m/s: a correction grows at most this fast (0 to the cap: 2 s at 30 km/h,
                                         # 0.2 s at 108 km/h, when the violation is big enough for this to govern) ...
RELEASE_RATE = 0.005                     # ... and shrinks at most half as fast
LANE_CHANGE_HOLDOFF_S = 2.0              # no correction for this long after a lane change (the car is still settling)
GAP_RESET_S = 0.5                        # not called for this long (lane mode, not steering): start again from 0
ALERT_ON, ALERT_OFF = 0.001, 0.0005      # 1/m: about 0.28 m/s^2 at 60 km/h, a correction the driver feels
ALERT_COOLDOWN_S = 5.0                   # no new ding for this long after one ends


@dataclass(frozen=True)
class ClampSettings:
  enabled: bool = True
  min_lane: float = DEFAULT_MIN_LANE_M
  min_edge: float = DEFAULT_MIN_EDGE_M
  gain: float = 1.0
  alert: bool = True


def _int_setting(value, lo: int, hi: int):
  if isinstance(value, bool) or not isinstance(value, int) or not lo <= value <= hi:
    return None
  return value


def read_clamp_settings(params) -> ClampSettings:
  """The clamp settings, read once a second by the caller. Missing, unregistered (an old native registry) or corrupt
  values fall back to the defaults, so the clamp neither switches itself off nor dies."""
  def get(key):
    try:
      return params.get(key, return_default=True)
    except Exception:
      return None
  enabled, alert = get("ClampEnable"), get("ClampSteerAlert")
  lane = _int_setting(get("ClampMinDistLane"), *MIN_LANE_RANGE_CM)
  edge = _int_setting(get("ClampMinDistEdge"), *MIN_EDGE_RANGE_CM)
  gain = _int_setting(get("ClampSteerGain"), *GAIN_RANGE)
  return ClampSettings(
    enabled=enabled if isinstance(enabled, bool) else True,
    min_lane=DEFAULT_MIN_LANE_M if lane is None else lane / 100.0,
    min_edge=DEFAULT_MIN_EDGE_M if edge is None else edge / 100.0,
    gain=1.0 if gain is None else min(gain / 10.0, GAIN_MAX),
    alert=alert if isinstance(alert, bool) else True,
  )


def fade_in(v_ego: float) -> float:
  return float(np.interp(v_ego * 3.6, FADE_IN_KPH, [0.0, 1.0]))


def bounds(left_line, right_line, left_edge, right_edge, left_on: bool, right_on: bool, left_std: float,
           right_std: float, settings: ClampSettings):
  """(lo, hi): the plan must stay right of lo and left of hi (model y, + right). A seen line wins over the road edge
  on its side; an unsure edge (std above EDGE_STD_MAX) gives no bound. Works on scalars or arrays."""
  lo = left_line + settings.min_lane if left_on else (
    left_edge + settings.min_edge if left_std < EDGE_STD_MAX else -np.inf)
  hi = right_line - settings.min_lane if right_on else (
    right_edge - settings.min_edge if right_std < EDGE_STD_MAX else np.inf)
  return lo, hi


def clamp_target(path_y, lo, hi):
  """Where the plan should be: as it is inside the bounds, pushed back by the violation outside them, and halfway
  between them when the lane is too narrow for both (lo > hi)."""
  target = np.clip(path_y, lo, hi)
  return np.where(lo > hi, (lo + hi) / 2.0, target)


def array_state(xy) -> str:
  """'ok' (x and y of the same length, at least 2), 'missing' (both empty) or 'broken' (anything else)."""
  try:
    nx, ny = len(xy.x), len(xy.y)
  except (TypeError, AttributeError):
    return 'broken'
  if nx == 0 and ny == 0:
    return 'missing'
  return 'ok' if nx >= 2 and nx == ny else 'broken'


def pushed_back_to(bounds, side: int) -> float:
  """Where these bounds (lo, hi; None: none on that side) push back a plan far past `side` (0 left, 1 right): that
  side's bound, or the middle of a lane too narrow for both."""
  lo, hi = bounds
  far = -1e3 if side == 0 else 1e3
  return float(clamp_target(far, -np.inf if lo is None else lo, np.inf if hi is None else hi))


class LineHysteresis:
  def __init__(self):
    self.left = self.right = False

  @staticmethod
  def _step(on: bool, prob) -> bool:
    if prob is None:                 # this side's line is unusable: it no longer counts (the other side is untouched)
      return False
    return True if prob > PROB_ON else False if prob < PROB_OFF else on

  def update(self, l_prob, r_prob) -> tuple[bool, bool]:
    self.left, self.right = self._step(self.left, l_prob), self._step(self.right, r_prob)
    return self.left, self.right

  def reset(self):
    self.left = self.right = False


def curvature_cap(v_ego: float) -> float:
  """The most curvature the laneless correction itself may add at this speed (1/m)."""
  return min(MAX_LAT_ACCEL / max(v_ego, 1.0) ** 2, MAX_CURVATURE)


class ClampSteerCorrector:
  """The laneless half of the clamp: update() returns a curvature (1/m, + right) to add to the model's.

  The correction is proportional: the violation one second ahead, low-passed (VIOLATION_TAU), less DEADZONE, as a
  pure-pursuit curvature. Until 2026-12-04 it was switched on past 20 cm and off under 10 cm. On the Traverse (11/30,
  00000285 segment 47, 25-33 km/h right curves) that cycled 9 times in 32 s, on for 0.25 s (median): once on, the car
  and the model's own curvature turned out of the curve and the plan one second ahead fell under 10 cm within 0.2-0.5 s,
  so it switched off, the model cut the corner again and it switched back on, the wheel unwinding about 9 deg and
  winding back about 13 deg each time. Lowering the gain kept the cycle, so the driver switched it off. Proportional,
  there is no switch to cycle; at high gains the car and the model can still sway against it (a closed-loop toy swayed
  from about gain 0.5, with a third to a half of the old rule's amplitude at 1.0).

  The filter holds history, so two rules keep stale history from steering: the correction moves away from 0 (further
  on its side, or over to the other side) only as far as the current frame on its own also asks (a filter still full
  of a violation that is gone never pushes it further, nor past 0). The history is dropped when no boundary is seen or
  the bound it was kept off is gone or broken. When that bound is swapped between line and road edge the history moves
  with it, by as much as the bound moved, and goes if that takes it to 0 or past: it filters where the plan is, not
  the jump between two bounds (a line lost one frame in five against the edge behind it lets go a little in those
  frames, at most RELEASE_RATE for one model frame); moving in, it grows no further than it was or the current frame
  shows, so the swap itself adds nothing (afterwards a tighter new bound is filtered like any other, and a plan just
  inside its 10 cm can take a little longer to let go than against the looser one). A valid bound the plan crosses the other way for a frame
  or two keeps it all: that is what the filter is for. It grows at most SLEW_RATE and lets go at
  most RELEASE_RATE, unless the current frame asks the other way (then SLEW_RATE). A protective stop is immediate
  instead: a lane change or a turn signal (and LANE_CHANGE_HOLDOFF_S after), the clamp switched off
  or its gain at 0, below 5 km/h, stale or invalid model input (usable=False), the laneless branch not running, a speed
  that is not a number and bad model data all set the output to 0 at once (controlsd's 0.1 s filter and clip_curvature's jerk limit still smooth
  the request). The output never exceeds the current speed's cap, also after the slew limit. alert_active is the ding
  (controlsState.clampSteerActive): on above ALERT_ON, off below ALERT_OFF, then quiet for ALERT_COOLDOWN_S.

  controlsd calls it every control cycle, also when the laneless branch is not steering (usable=False), so the lane
  change hold-off and the alert's cooldown keep their history."""

  def __init__(self):
    self.lines = LineHysteresis()
    self.correcting = False      # the filtered violation is past DEADZONE (the output is heading away from 0)
    self.correction = 0.0        # the last output
    self.demand = 0.0            # what the last frame on its own asked for (read by GmCurveHold, not used here)
    self.violation = 0.0         # the low-passed violation one second ahead (m, + = push right)
    self.alert_active = False
    self._alert_quiet_until = 0.0
    self._holdoff_until = 0.0
    self._last_t: float | None = None
    self._left_lost = self._right_lost = False   # a line it was using is broken (sticky until it is fine or gone)
    self._sides: tuple | None = None             # last frame's bound on each side: 'line', 'edge' or None ...
    self._bounds: tuple | None = None            # ... and where it was (m, model y; None: no bound)

  def update(self, md, v_ego: float, lane_changing: bool, settings: ClampSettings, now: float | None = None,
             usable: bool = True) -> float:
    now = time.monotonic() if now is None else now
    self.demand = 0.0
    measured = self._target(md, v_ego, lane_changing, settings, now, usable)
    if measured is None:                         # a protective stop: off at once
      self.correcting = False
      self.correction = self.violation = 0.0
      self._sides = self._bounds = None
    elif self._last_t is None or now - self._last_t > GAP_RESET_S:
      self.correcting = False                    # it was not running: start from zero
      self.correction = self.violation = 0.0
      self._sides, self._bounds = measured[2], measured[3]
    else:
      violation, ahead, sides, bounds, strength = measured
      dt = min(max(now - self._last_t, 0.0), 0.1)
      before, self._sides = self._sides, sides
      before_bounds, self._bounds = self._bounds, bounds
      if violation is None:                      # no boundary seen: nothing to keep off, the history goes too
        violation = self.violation = 0.0
      elif before is not None and ((self.violation > 0.0 and sides[0] != before[0]) or
                                   (self.violation < 0.0 and sides[1] != before[1])):
        # the bound its history was kept off (+ left, - right) is gone, broken or swapped line <-> edge. Swapped, the
        # history moves with the bound, by as much as the bound moved (it keeps filtering where the plan is, not the
        # jump between the two bounds), and goes if that takes it to 0 or past it; gone or broken, it goes. Moving in,
        # it grows no further than it was or this frame now shows, so the swap itself adds nothing; from then on it
        # filters the new bound's violation like any other. A valid bound the plan only briefly crosses the other way
        # keeps it all: the filter is for that.
        side = 0 if self.violation > 0.0 else 1
        if before_bounds is None or before_bounds[side] is None or bounds[side] is None:
          self.violation = 0.0
        else:
          sign = math.copysign(1.0, self.violation)
          moved = sign * (self.violation + pushed_back_to(bounds, side) - pushed_back_to(before_bounds, side))
          moved = min(moved, max(abs(self.violation), sign * violation))
          self.violation = sign * moved if moved > 0.0 else 0.0
      self.violation += (violation - self.violation) * dt / (VIOLATION_TAU + dt)
      excess = math.copysign(max(abs(self.violation) - DEADZONE, 0.0), self.violation)
      raw_excess = math.copysign(max(abs(violation) - DEADZONE, 0.0), violation)
      self.correcting = excess != 0.0
      cap = curvature_cap(v_ego)
      # pure pursuit: the curvature that takes the plan back by the excess at `ahead` metres (+ y right -> + right)
      k = 2.0 * strength * settings.gain / ahead ** 2
      goal = float(np.clip(k * excess, -cap, cap))
      demand = float(np.clip(k * raw_excess, -cap, cap))   # what this frame on its own asks for
      self.demand = demand if math.isfinite(demand) else 0.0
      now_c = self.correction
      if goal * now_c < 0.0 or abs(goal) > abs(now_c):
        # away from 0, or over to the other side of it: only as far as this frame also asks (the filter may still hold
        # a violation that is gone); on its own side it may stay where it is
        reach = abs(demand) if demand * goal > 0.0 else 0.0
        hold = abs(now_c) if goal * now_c > 0.0 else 0.0
        goal = math.copysign(min(abs(goal), max(reach, hold)), goal)
      away = goal * now_c < 0.0 or abs(goal) > abs(now_c)
      step = (SLEW_RATE if away or demand * now_c < 0.0 else RELEASE_RATE) * dt
      self.correction = now_c + float(np.clip(goal - now_c, -step, step))
    if not (math.isfinite(self.correction) and math.isfinite(self.violation)):
      self.correcting = False                    # never steer on, or keep, a number that is not one
      self.correction = self.violation = 0.0
      self._sides = self._bounds = None
    cap = curvature_cap(v_ego) if math.isfinite(v_ego) else 0.0
    self.correction = float(np.clip(self.correction, -cap, cap))   # the cap shrinks as the car speeds up
    self._last_t = now
    self._update_alert(settings, now)
    return self.correction

  def _target(self, md, v_ego, lane_changing, settings, now, usable):
    """_compute's answer (the violation one second ahead in m, + = push right, ...) and the fade-in, or None for a
    protective stop."""
    if lane_changing:                            # crossing the line is the point; hold off a while after it too
      self._holdoff_until = now + LANE_CHANGE_HOLDOFF_S
    if lane_changing or now < self._holdoff_until or not usable or not settings.enabled or settings.gain <= 0.0 or \
       not math.isfinite(v_ego):
      self.lines.reset()
      return None
    strength = fade_in(v_ego)
    if strength <= 0.0:
      return None
    try:
      measured = self._compute(md, v_ego, settings)
    except (IndexError, ValueError, TypeError, AttributeError):
      return None
    return None if measured is None else (*measured, strength)

  def _compute(self, md, v_ego, settings):
    """(violation, ahead, (left, right), (lo, hi)): how far the plan at `ahead` is past the bounds (signed, 0 inside
    them; None when no bound is seen at all), what each side's bound is ('line', 'edge' or None) and where (model y,
    None: none on that side), or None when a boundary it relies on is broken."""
    lines, edges = md.laneLines, md.roadEdges
    if len(md.position.x) < 2 or len(md.position.y) < 2:
      return None
    ahead = float(np.clip(v_ego * LOOKAHEAD_TIME, LOOKAHEAD_MIN, LOOKAHEAD_MAX))
    path_y = float(np.interp(ahead, md.position.x, md.position.y))
    if not math.isfinite(path_y):
      return None

    def at(line):
      return float(np.interp(ahead, line.x, line.y))

    def line_state(i):
      """'ok', 'missing' (no line in the message) or 'broken' (its arrays do not fit together)."""
      try:
        if len(lines) <= i or len(md.laneLineProbs) <= i:
          return 'missing'
      except TypeError:
        return 'broken'
      return array_state(lines[i])
    # each side on its own: one side's broken line never makes the other side's good line stop counting
    left_state, right_state = line_state(1), line_state(2)
    left_ok, right_ok = left_state == 'ok', right_state == 'ok'
    # a line it was using that breaks is a broken boundary for as long as it stays broken (no quiet switch to the road
    # edge on that side); only the line coming back, or no line at all in the message, ends that
    left_lost = left_state == 'broken' and (self.lines.left or self._left_lost)
    right_lost = right_state == 'broken' and (self.lines.right or self._right_lost)
    self._left_lost, self._right_lost = left_lost, right_lost
    left_on, right_on = self.lines.update(float(md.laneLineProbs[1]) if left_ok else None,
                                          float(md.laneLineProbs[2]) if right_ok else None)

    def sure_edge(i):
      """This side's road edge is in the message and the model is sure of it (each side on its own)."""
      return len(edges) > i and len(md.roadEdgeStds) > i and float(md.roadEdgeStds[i]) < EDGE_STD_MAX

    def side_bound(line_on, line, edge_idx, sign, min_lane, min_edge):
      """One side's bound, on its own: a seen line first, else a sure road edge, else none. Returns (bound or None,
      broken, 'line' / 'edge' / None): broken when the boundary it chose could not be worked out (bad numbers), not
      when there is none."""
      try:
        if line_on:
          b, source = at(line) - sign * min_lane, 'line'
        elif sure_edge(edge_idx):
          state = array_state(edges[edge_idx])
          if state != 'ok':                  # no edge points at all is no edge; arrays that do not fit are broken
            return None, state == 'broken', None
          std = float(md.roadEdgeStds[edge_idx])
          b, source = at(edges[edge_idx]) - sign * std * EDGE_STD_MARGIN - sign * min_edge, 'edge'
        else:
          return None, False, None
      except (IndexError, ValueError, TypeError, AttributeError):
        return None, True, None
      return (b, False, source) if math.isfinite(b) else (None, True, None)

    lo, lo_broken, lo_source = (None, True, None) if left_lost else side_bound(
      left_on, lines[1] if left_ok else None, 0, -1, settings.min_lane, settings.min_edge)
    hi, hi_broken, hi_source = (None, True, None) if right_lost else side_bound(
      right_on, lines[2] if right_ok else None, 1, 1, settings.min_lane, settings.min_edge)
    lo_broken = lo_broken or (lo is None and left_state == 'broken')
    hi_broken = hi_broken or (hi is None and right_state == 'broken')
    if lo is None and hi is None:
      # nothing left to measure against: a broken boundary is a protective stop (at once), no boundary seen eases out
      return None if (lo_broken or hi_broken) else (None, ahead, (None, None), (None, None))
    target_y = float(clamp_target(path_y, -np.inf if lo is None else lo, np.inf if hi is None else hi))
    return target_y - path_y, ahead, (lo_source, hi_source), (lo, hi)

  def _update_alert(self, settings, now) -> None:
    if not settings.alert:
      self.alert_active = False
      return
    size = abs(self.correction)
    if self.alert_active:
      if size < ALERT_OFF:
        self.alert_active = False
        self._alert_quiet_until = now + ALERT_COOLDOWN_S
    elif size >= ALERT_ON and now >= self._alert_quiet_until:
      self.alert_active = True
