"""Hold back a passing drop of the model's curvature in the middle of a curve (laneless steering).

Traverse 2026-12-16 18:27:50 and 18:28:06 (route 0000030f, rainy night, interchange ramp of about 100 m radius at
40-45 km/h, stock CD210 model): while the car was turning steadily, the model's curvature fell by 40-60 % within
0.3-0.4 s (5.5 -> 2.1 /km and 9.5 -> 5.9 /km) as gore hatching and a splitting road passed, then came back. The car
followed the drop (the wheel unwound by itself, -19 -> -5 deg at 56 deg/s), drifted outward, and the model's recovery
request (14-15 /km) swung the wheel to -55 deg and back.

Fast drops in a curve are not rare in themselves: in 1.2 h of engaged Traverse driving (12/14-12/17) the model's
lateral-accel demand fell by 0.25 m/s^2 or more within 0.4 s 43 times, and 38 of them were real curve ends or
corrections that stayed down, as fast as the two dips (0.6-2.0 m/s^3). What told the two apart there was the model's
own plan further out: at a real end the plan 1.5-2.5 s ahead already curved much less than the car (18:31:19: 2 /km
ahead at 18 /km), while during the first dip it still curved at least as much as the car did before the drop.

So the guard acts only when all of these hold: steering laneless and active, no lane change or blinker, at least
MIN_SPEED, the desired lateral accel has been at least CURVE_LAT_ACCEL in one direction for CURVE_SECONDS, the model now
asks for less turning, and the plan 1.5-2.5 s ahead curves at least FAR_RATIO (1.0: as much as) the current desired
curvature in the same direction. Replayed open loop on 1 h of those drives (2026-12-17): with 1.0 it acted 27 times
(5 s in all), kept 14 cm of the 18:27:50 outward drift within 2 s, and moved no real curve end by more than 3 cm; 0.8
also caught nothing more at 18:28:06 (the plan ahead dropped with the request there) but moved real ends by up to
26 cm, and 0.6 caught 18:28:06 at the cost of up to 26 cm on 14 real ends. So the second dip is not covered. Then the desired curvature (after controlsd's 0.1 s filter) may fall only at UNWIND_JERK, for at
most HOLD_MAX seconds per drop; after that (or as soon as any condition fails) the filtered request is used again,
through controlsd's usual lateral-jerk clip. It never adds turning: it only slows a decrease of the desired curvature
it already had.
"""
from __future__ import annotations

import math

from openpilot.common.realtime import DT_CTRL

CURVE_LAT_ACCEL = 0.5   # m/s^2: desired lateral accel that counts as being in a curve
CURVE_SECONDS = 1.0     # s in one direction before the guard may act
FAR_RATIO = 1.0         # plan 1.5-2.5 s ahead must curve at least as much as the current desired curvature
UNWIND_JERK = 0.5       # m/s^3: how fast the lateral accel demand may fall while held
HOLD_MAX = 0.6          # s per drop; the request is followed again after this
MIN_SPEED = 5.0         # m/s
FAR_TIMES = (1.5, 2.0, 2.5)


def plan_far_curvature(model_v2, t_idxs) -> float:
  """Mean curvature (yaw rate / speed) of the model's plan at FAR_TIMES; nan when the plan is missing."""
  try:
    vx = list(model_v2.velocity.x)
    yr = list(model_v2.orientationRate.z)
  except AttributeError:
    return math.nan
  if len(vx) != len(t_idxs) or len(yr) != len(t_idxs):
    return math.nan
  total = 0.0
  for t in FAR_TIMES:
    total += _interp(t, t_idxs, yr) / max(_interp(t, t_idxs, vx), 1.0)
  return total / len(FAR_TIMES)


def _interp(x, xs, ys):
  if x <= xs[0]:
    return ys[0]
  for i in range(1, len(xs)):
    if x <= xs[i]:
      w = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
      return ys[i - 1] + w * (ys[i] - ys[i - 1])
  return ys[-1]


class CurveDipGuard:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.curve_sign = 0
    self.curve_frames = 0
    self.hold_frames = 0
    self.spent = False      # HOLD_MAX used up for the current drop
    self.active = False     # the last update changed the request

  def update(self, new_curvature: float, desired_curvature: float, v_ego: float, far_curvature: float,
             enabled: bool) -> float:
    """new_curvature: controlsd's filtered request this cycle; desired_curvature: controlsd's last output."""
    self.active = False
    if not enabled or not math.isfinite(new_curvature) or not math.isfinite(desired_curvature) or v_ego < MIN_SPEED:
      self.reset()
      return new_curvature

    sign = 1 if desired_curvature > 0 else -1
    if abs(desired_curvature) * v_ego ** 2 >= CURVE_LAT_ACCEL and sign == self.curve_sign:
      self.curve_frames += 1
    elif abs(desired_curvature) * v_ego ** 2 >= CURVE_LAT_ACCEL:
      self.curve_sign, self.curve_frames = sign, 1
    else:
      self.curve_sign, self.curve_frames = 0, 0

    unwinding = sign * new_curvature < sign * desired_curvature
    if not unwinding:
      self.hold_frames, self.spent = 0, False
      return new_curvature
    in_curve = self.curve_sign != 0 and self.curve_frames >= round(CURVE_SECONDS / DT_CTRL)
    plan_still_curves = math.isfinite(far_curvature) and sign * far_curvature >= FAR_RATIO * abs(desired_curvature)
    if not in_curve or not plan_still_curves or self.spent:
      return new_curvature

    floor = abs(desired_curvature) - UNWIND_JERK * DT_CTRL / v_ego ** 2
    if sign * new_curvature >= floor:
      return new_curvature
    self.hold_frames += 1
    if self.hold_frames > round(HOLD_MAX / DT_CTRL):
      self.spent = True
      return new_curvature
    self.active = True
    return sign * floor
