"""Hold the steering request in a curve while the car's own camera still sees the curve (Traverse, laneless).

Traverse 2026-12-16 18:27:50 and 18:28:06 (route 0000030f, rainy night, interchange ramp of about 100 m radius at
40-45 km/h, stock CD210 model): while the car was turning steadily, the model's curvature fell by 40-60 % within
0.3-0.4 s (5.5 -> 2.1 /km and 9.5 -> 5.9 /km) as gore hatching and a splitting road passed, then came back. The car
followed the drop (the wheel unwound by itself), drifted outward, and the model's recovery request (14-15 /km) swung the
wheel to -55 deg and back. Through both drops the GM front camera's lane curvature (bus 1, 0x351/0x352, carState
stockLaneMarkings) stayed at 7-9 and 10-12 /km.

The model's plan further ahead could not tell those drops from real curve ends (CurveDipGuard, dropped 2026-12-17).
The camera's lane fit mostly can, but it is not a clean truth either: at real curve ends it follows the road up to about
1 s later than the model, and near junctions one line can jump (12/17 01:50 route 00000312: 7 -> 9.3 /km for 0.3 s).

So while all of these hold
  - steering laneless and active with a current carState, no lane change or blinker, at least MIN_SPEED,
  - the desired lateral accel has been at least CURVE_LAT_ACCEL in one direction for CURVE_SECONDS,
  - the model's own request, and the model's plus the min-distance clamp's, still turn that way, and the clamp neither
    pushes nor (in its latest frame) asks to push against it (the clamp keeps its priority; pushing the same way, the
    hold may act on top of it),
  - the model sees its own two lines with less than MAX_LANE_PROB (both 12/16 drops: 0.5-0.6),
  - every camera frame of the last CAMERA_WINDOW had a valid line curving the same way (two valid lines must agree), no
    older than 0.25 s when used, with no gap over MAX_GAP between the carState messages read here,
the desired curvature may not fall below FLOOR_RATIO of the lowest camera curvature of that window (and never above
what it already had), for at most HOLD_MAX seconds per drop from its first hold; a later drop gets its own time only
after the model itself asked for as much as the car had again. Afterwards, or as soon as any condition fails, the
model's request is followed again through controlsd's usual lateral-jerk clip. Times are the carState messages'.

Replay (2026-12-17, not yet driven; model requests as logged, so its reaction to a smaller drift is not simulated):
  - 12/16 ramp from the original log with that drive's clamp (135/40 cm, gain 0.2), lateral accel 4.0, jerk 6.0 and a
    torque 20/25 plant fitted to the drive, off -> on (the clamp's correction unchanged): 18:27:49.6 held 0.54 s, lowest
    desired 2.3 -> 5.2 /km, wheel swing 40.1 -> 31.7 deg, outward drift within 2 s 60 -> 35 cm; 18:28:06.0 (clamp
    correcting inward throughout) held 0.44 s, 6.3 -> 7.9 /km, 28.1 -> 24.5 deg, 44 -> 29 cm, but the wheel's largest
    angle grew 44.7 -> 46.1 deg.
  - 15 Traverse drives of 12/16-17 (4.8 h, no clamp): 6 holds, 1.5 s; three were real curve ends, let go of 6, 3 and
    1 cm later. A 0.8 share delayed real ends by up to 17 cm; without the window a jumping line held one 26 cm.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.stock_lane_markings import STOCK_LANE_MAX_AGE_NS

CURVE_LAT_ACCEL = 0.5     # m/s^2: desired lateral accel that counts as being in a curve
CURVE_SECONDS = 1.0       # s in one direction before the hold may act
FLOOR_RATIO = 0.75        # the request may not fall below this share of the camera's curvature
LINE_AGREE_ABS = 0.002    # 1/m: the two camera lines may differ by this much ...
LINE_AGREE_REL = 0.3      # ... or by this share of the less-curved line, whichever is larger
HOLD_MAX = 1.0            # s per drop from its first hold; the request is followed again after this
MIN_SPEED = 5.0           # m/s
MAX_LANE_PROB = 0.7       # hold only while the model sees its own two lines below this probability
CAMERA_WINDOW = 0.5       # s: the camera's floor is the lowest it gave over this long (a line jumping up is not trusted)
MAX_GAP = 0.035           # s between two carState messages read here; longer, a camera frame (40 ms) may have been
                          # missed, so the camera's history starts again


@dataclass
class CameraCurve:
  left: float = math.nan    # 1/m, controlsd's curvature sign; nan when that line is not valid or not fresh
  right: float = math.nan


def camera_curve(car_state, now_ns: int) -> CameraCurve:
  """The camera's two lane line curvatures from carState: nan for a line it does not vouch for, or whose frame is
  older than 0.25 s at now_ns (the publisher's boot clock, stock_lane_markings.lane_boottime_ns)."""
  try:
    m = car_state.stockLaneMarkings
    if not m.supported:
      return CameraCurve()

    def line(valid, k, sample_ns):
      fresh = valid and sample_ns > 0 and 0 <= now_ns - sample_ns <= STOCK_LANE_MAX_AGE_NS
      return float(k) if fresh else math.nan
    return CameraCurve(left=line(m.leftCurvatureValid, m.leftCurvature, m.leftCurvatureMonoTime),
                       right=line(m.rightCurvatureValid, m.rightCurvature, m.rightCurvatureMonoTime))
  except (AttributeError, TypeError, ValueError):   # a carState without these fields: no camera
    return CameraCurve()


def model_lane_prob(model_v2) -> float:
  """The lower probability of the model's two lines beside the car; nan when missing or not a probability."""
  try:
    probs = model_v2.laneLineProbs
    left, right = float(probs[1]), float(probs[2])
  except (AttributeError, IndexError, TypeError, ValueError):
    return math.nan
  if not (0.0 <= left <= 1.0 and 0.0 <= right <= 1.0):   # nan fails both
    return math.nan
  return min(left, right)


def camera_floor(cam: CameraCurve, sign: int) -> float:
  """Curvature magnitude the camera vouches for in direction sign (0 when it does not)."""
  lines = [sign * k for k in (cam.left, cam.right) if math.isfinite(k)]
  if not lines:
    return 0.0
  low = min(lines)
  if low <= 0.0:
    return 0.0
  if len(lines) == 2 and abs(lines[0] - lines[1]) > max(LINE_AGREE_ABS, LINE_AGREE_REL * low):
    return 0.0
  return FLOOR_RATIO * low


class GmCurveHold:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.camera_floors: deque[tuple[float, float, float]] = deque()   # (time, floor to the +side, floor to the -side)
    self.window_start: float | None = None   # since when the camera's history has run without a gap
    self.last_t: float | None = None
    self.curve_sign = 0
    self.curve_frames = 0
    self.hold_start: float | None = None     # when the current drop was first held
    self.spent = False      # HOLD_MAX used up for the current drop
    self.active = False     # the last update changed the request

  def update(self, new_curvature: float, model_curvature: float, clamp_curvature: float, clamp_demand: float,
             desired_curvature: float, v_ego: float, cam: CameraCurve, lane_prob: float, now: float,
             enabled: bool) -> float:
    """new_curvature: controlsd's filtered request this cycle (model plus clamp, 0.1 s filter); model_curvature and
    clamp_curvature: the two parts of what it was filtered from; clamp_demand: what the clamp's latest frame on its own
    asked for; desired_curvature: controlsd's last output; now: the carState message's time (s)."""
    self.active = False
    inputs = (new_curvature, model_curvature, clamp_curvature, clamp_demand, desired_curvature, now)
    if not enabled or not all(math.isfinite(x) for x in inputs) or v_ego < MIN_SPEED:
      self.reset()
      return new_curvature

    if self.last_t is None or not 0.0 <= now - self.last_t <= MAX_GAP:
      self.camera_floors.clear()
      self.window_start = now
    self.last_t = now
    self.camera_floors.append((now, camera_floor(cam, 1), camera_floor(cam, -1)))
    while now - self.camera_floors[0][0] > CAMERA_WINDOW:
      self.camera_floors.popleft()

    sign = 1 if desired_curvature > 0 else -1
    in_curve_now = abs(desired_curvature) * v_ego ** 2 >= CURVE_LAT_ACCEL
    if in_curve_now and sign == self.curve_sign:
      self.curve_frames += 1
    elif in_curve_now:
      self.curve_sign, self.curve_frames = sign, 1
    else:
      self.curve_sign, self.curve_frames = 0, 0

    held = abs(desired_curvature)
    if sign * model_curvature >= held:
      # the model itself asks for what the car has again: a later drop is a new one (the clamp's part does not count)
      self.hold_start, self.spent = None, False
    if self.hold_start is not None and now - self.hold_start >= HOLD_MAX - 1e-6:
      self.spent = True
    if sign * new_curvature >= held:
      return new_curvature
    if self.spent or self.curve_sign == 0 or self.curve_frames < round(CURVE_SECONDS / DT_CTRL):
      return new_curvature
    if sign * model_curvature <= 0.0 or sign * (model_curvature + clamp_curvature) <= 0.0:
      return new_curvature   # the model (or the whole request) turns the other way or straight: follow it
    if sign * clamp_curvature < 0.0 or sign * clamp_demand < 0.0:
      return new_curvature   # the clamp pushes, or this frame asks it to push, against the curve: it has priority
    if not (lane_prob < MAX_LANE_PROB):   # nan: unknown, no hold
      return new_curvature
    if self.window_start is None or now - self.window_start < CAMERA_WINDOW - 1e-6:
      return new_curvature

    side = 1 if sign > 0 else 2
    floor = min(held, min(f[side] for f in self.camera_floors))
    if floor <= 0.0 or sign * new_curvature >= floor:
      return new_curvature
    if self.hold_start is None:
      self.hold_start = now
    self.active = True
    return sign * floor
