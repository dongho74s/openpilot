"""Laneless centering (LanelessCenterGain, default 0 = off): a weak pull of the model's plan toward the lane centre.

Laneless steering follows the model's own curvature, which may keep the car off centre. Trailblazer lane-line logs of
2026-12-27 (hands off, both lines seen, 87 min above 30 km/h, car against the middle of its lane): straights +7 cm
(right) in the median, but 17 % of the 20 s windows averaged more than 25 cm off; curves above 0.5 m/s^2 cut the inside,
left ones 48 cm and right ones 31 cm (medians, 2.4 min in all). The logs hold neither the plan nor the request, so whether
the model asks for it or the torque control overshoots is not known. The minimum-distance clamp (min_distance_clamp.py)
does nothing there: it acts only near a line.

update() returns a curvature (1/m, + right, as the model's) for controlsd to add. It is a pure-pursuit nudge for the
distance from the plan one second ahead to the lane centre there, beyond DEADZONE. It is small (MAX_LAT_ACCEL) and slow
(FILTER_TAU, SLEW), and only while both lines are sure and the lane has a normal, steady width. A plan far off centre is
taken as meant (passing a parked car, a fork) and left alone. It stops at once in a lane change, with a turn signal,
while the driver steers and on unusable model input; when the lines fade it eases out.
"""
from __future__ import annotations

import math

import numpy as np

PARAM = "LanelessCenterGain"
# Setting, x0.01. Closed-loop toy (this class, a stand-in for the model and the car, noisy lines, 90 km/h): 20 left 8-28 cm
# of a 35-44 cm offset without swaying; 30 began to sway with a slow car (std 9 cm) and 40 swayed (std 18+ cm). Hence the
# cap. Not driven yet.
GAIN_MAX = 30
LOOKAHEAD_MIN, LOOKAHEAD_MAX = 8.0, 40.0   # m, around speed x 1 s
DEADZONE = 0.05                    # m
MAX_LAT_ACCEL = 0.2                # m/s^2 the correction itself may add
SLEW = 0.3                         # m/s^3
FILTER_TAU = 0.1                   # s, low-pass on the distance (the plan and the lines jitter frame to frame)
FADE_IN_KPH = (30.0, 40.0)
PROB_BP = (0.6, 0.8)               # the less sure line of the two: no correction .. all of it
STD_BP = (0.2, 0.35)               # and its std (m): all of it .. none
WIDTH_RANGE = (2.6, 4.1)           # m
WIDTH_CHANGE_MAX = 0.4             # m between the car and the lookahead: a fork, a merge or a wrong line
INTENDED_BP = (0.8, 1.1)           # m from the plan to the centre: all of the correction .. none
HOLDOFF_S = 2.0                    # after a lane change, a turn signal or the driver's steering
GAP_RESET_S = 0.5


def read_gain(params) -> float:
  """The setting as a gain (0.0 - 0.3). Missing, unregistered or corrupt: off."""
  try:
    value = params.get(PARAM, return_default=True)
  except Exception:
    return 0.0
  if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= GAIN_MAX:
    return 0.0
  return value / 100.0


def center_error(md, v_ego: float) -> tuple[float, float, float]:
  """(distance from the plan to the lane centre at the lookahead in m, + = the centre is to the right; how much it
  counts, 0 - 1; the lookahead in m). Weight 0 whenever the lane is not sure or the message is broken."""
  ahead = float(np.clip(v_ego, LOOKAHEAD_MIN, LOOKAHEAD_MAX))
  nothing = (0.0, 0.0, ahead)
  try:
    left, right = md.laneLines[1], md.laneLines[2]
    prob = min(float(md.laneLineProbs[1]), float(md.laneLineProbs[2]))
    std = max(float(md.laneLineStds[1]), float(md.laneLineStds[2]))
    if min(len(left.x), len(right.x), len(md.position.x)) < 2:
      return nothing
    left_y, right_y = (np.interp([0.0, ahead], line.x, line.y) for line in (left, right))
    error = float((left_y[1] + right_y[1]) / 2.0 - np.interp(ahead, md.position.x, md.position.y))
  except (IndexError, ValueError, TypeError, AttributeError):
    return nothing
  width_here, width_ahead = float(right_y[0] - left_y[0]), float(right_y[1] - left_y[1])
  if not all(math.isfinite(x) for x in (error, width_here, width_ahead, prob, std)):
    return nothing
  if not (WIDTH_RANGE[0] <= width_here <= WIDTH_RANGE[1] and WIDTH_RANGE[0] <= width_ahead <= WIDTH_RANGE[1] and
          abs(width_ahead - width_here) <= WIDTH_CHANGE_MAX):
    return nothing
  weight = float(np.interp(prob, PROB_BP, [0.0, 1.0]) * np.interp(std, STD_BP, [1.0, 0.0]) *
                 np.interp(abs(error), INTENDED_BP, [1.0, 0.0]))
  return error, weight, ahead


def combine(clamp: float, center: float) -> float:
  """The clamp has priority: while it pushes, centering never adds to it nor works against it."""
  if clamp == 0.0:
    return center
  return math.copysign(max(abs(clamp), abs(center)), clamp) if clamp * center > 0.0 else clamp


class LanelessCenter:
  """update() runs every control cycle, also when laneless is not steering (usable=False), so the hold-off is kept."""

  def __init__(self):
    self.correction = 0.0        # 1/m, the last output
    self._accel = 0.0            # the same as a lateral acceleration: limits and slew are in m/s^2
    self._error = 0.0
    self._last_t: float | None = None
    self._holdoff_until = 0.0

  def _stop(self) -> float:
    self.correction = self._accel = self._error = 0.0
    return 0.0

  def update(self, md, v_ego: float, gain: float, paused: bool, now: float, usable: bool = True) -> float:
    """paused: a lane change, a turn signal or the driver steering."""
    dt = GAP_RESET_S if self._last_t is None else now - self._last_t
    self._last_t = now
    if paused:
      self._holdoff_until = now + HOLDOFF_S
    if now < self._holdoff_until or not usable or gain <= 0.0 or not math.isfinite(v_ego) or not 0.0 <= dt < GAP_RESET_S:
      return self._stop()
    error, weight, ahead = center_error(md, v_ego)
    weight *= float(np.interp(v_ego * 3.6, FADE_IN_KPH, [0.0, 1.0]))
    self._error += (error * weight - self._error) * dt / (FILTER_TAU + dt)
    excess = math.copysign(max(abs(self._error) - DEADZONE, 0.0), self._error)
    v2 = max(v_ego, 1.0) ** 2
    goal = float(np.clip(2.0 * gain * excess / ahead ** 2 * v2, -MAX_LAT_ACCEL, MAX_LAT_ACCEL))
    self._accel += float(np.clip(goal - self._accel, -SLEW * dt, SLEW * dt))
    self.correction = self._accel / v2
    return self.correction
