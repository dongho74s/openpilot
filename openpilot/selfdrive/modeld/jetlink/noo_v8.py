"""Springbok NOO v8 on the comma: the route corrections of the model's outputs, and the steering in a right turn.

The file is Springbok with a route branch: its outputs are Springbok's, followed by those of the lateral plan and action as
the route has them. Without a route those are Springbok's own. It takes the map and the 47 guidance values of N16, so the
Jetson runs it as another N16 model. RightTurn is noo_readout.py of ssikssik/ssikssik-pilot a928fd0e (MIT, Copyright (c) 2018,
Comma.ai, Inc.) without its Parallax half, with the weights of that commit's weights7.json and weights8.json.
"""
from collections import deque
import math
import time

import numpy as np

SPRINGBOK_NOO = '0e42a00ec008efcce119cbafecf3f4924102316671b2625ca919a4bf8f5ba030'
# The lateral columns of the 33 x 15 plan (position, velocity and acceleration y, yaw and yaw rate), then the curvature action
LATERAL = np.array([917 + 15 * i + j for j in (1, 4, 7, 11, 14) for i in range(33)] + [2062])
CORRECTED = slice(22040, 22206)
MAX_DISTANCE = 30.  # hundreds of m. ssikssik gives the model no maneuver farther away; at 50 km it steers for one.
RIGHT, LEFT = 10, 15  # Valhalla commands
FRESH = .15  # s

TEMPORAL = np.array([0.48050146064319915, 0.5469436517943339, -0.06951101132545222])
RECOVERY = np.array([0.9493300703876095, 1.4046784858802928, 0.022967464797489144, 0.8572981610407735, -1.5345514021347118])
LOSS = np.array([0.062048486725761985, 0.04445369596024397, 0.017594790765371803, -0.01873768150277667])


class RightTurn:
  """The curvature to ask for in a right turn, or None outside of one. Called with every frame."""

  def __init__(self):
    self.reset()

  def reset(self):
    self.last = None
    self.grace = 0
    self.base = deque(maxlen=6)
    self.history = deque(maxlen=35)
    self.delay = 0.29
    self.peak = 0.0
    self.phase = 0
    self.yaw = 0.0
    self.travel = 0.0
    self.tail = 0.0
    self.mix = 0.0
    self.smooth = 0.11
    self.prev = None
    self.loss = 0.0

  def _estimate(self, k):
    if len(self.history) < 22:
      return
    pairs = np.array(self.history)
    commands = pairs[:, 0]
    obs = np.r_[pairs[:, 1], k]
    # Fit the time delay to past outputs alone, excluding current output.
    lags = np.arange(0.17, 0.421, 0.005)
    ii = np.arange(max(11, len(commands) - 9), len(commands))
    sampled = np.interp(ii[None, :] + 0.5 - (lags[:, None] - 0.08) / 0.05, np.arange(len(commands)), commands)
    r = np.exp(-0.05 / 0.08)
    residual = obs[ii + 1] - r * obs[ii] - (1 - r) * sampled
    if np.ptp(obs[ii + 1]) > 0.002 and max(obs[ii + 1]) > 0.002:
      best = lags[(residual**2).mean(1).argmin()]
      self.delay += 0.47 * (best - self.delay)

  def select(self, frame, timestamp, v, k, row, command):
    """timestamp: ns. v: m/s. k: curvature driven, 1/m, right is positive. row: the corrected outputs. command: of an active route."""
    if self.last is not None and (frame != self.last[0] + 1 or not 35e6 <= timestamp - self.last[1] <= 65e6):
      self.reset()
    self.last = (frame, timestamp)
    self.smooth = 0.11 + np.interp(np.exp(float(row[1563])), [0.15, 0.25], [0, 0.22])
    raw = float(row[2062]) / max(2.5, v) ** 2
    self.prev = raw if self.prev is None else self.prev + (1 - np.exp(-0.05 / self.smooth)) * (raw - self.prev)
    right = command == RIGHT
    if command is not None and not right or v <= 2.5 or k < -0.015 or self.travel > 88:
      self.phase = 0
      self.peak = self.yaw = self.travel = self.tail = self.mix = 0.0
    if right and not self.phase and v > 2.5 and k >= -0.015:
      self.phase = 1
    # A turn can be under way before the distance cue expires.
    self.grace = 0 if right else self.grace + 1
    continuing = self.peak >= 0.028 or (self.grace <= 24 and self.peak >= 0.014 and k >= 0.010 and self.yaw >= 0.028)
    if self.phase and not right and not continuing:
      self.phase = 0
      self.peak = self.yaw = self.travel = 0.0
    request = self.prev
    if self.phase:
      self._estimate(k)
      self.peak = max(self.peak, k)
      self.yaw += max(k, 0) * v * 0.05
      if self.peak > 0.028:
        self.travel += v * 0.05
      if self.phase == 1 and self.peak > 0.035 and self.yaw > 0.75 and k < self.peak * 0.68:
        self.phase = 2
      self.mix = min(1.0, self.mix + 0.08)
      if self.travel > 76:
        self.mix = min(self.mix, max(0, (88 - self.travel) / 12))
      base = self.prev
      # Only after a right turn has physically started. No reuse of a
      # cancelled route, map or turn instruction. Fade with observed yaw.
      if not right and self.peak >= 0.014 and self.yaw >= 0.028:
        self.loss = min(1.0, self.loss + 0.125)
      else:
        self.loss *= 0.81
      if self.loss > 0.001 and self.phase == 1 and self.prev > 0.0:
        gate = np.clip((0.99 - self.yaw) / 0.37, 0.0, 1.0) * np.clip((k - 0.010) / 0.010, 0.0, 1.0)
        x = np.array([self.prev * v * v, k * v * v, (self.prev - k) * v * v, self.prev * 30])
        base += float(np.clip(x @ LOSS, 0.0, min(0.25, 0.12 * self.prev * v * v)) * self.loss * gate / v**2)
      self.base.append(base)
      timed = base
      if len(self.base) == 6 and max(self.base) > 0.0005:
        slope = np.array([(base - self.base[-1 - j]) / (j * 0.05) for j in (1, 3, 5)])
        change = (self.delay - 0.29) * float(TEMPORAL @ slope)
        # A falling request with the lane still curving right is not a
        # straight-line recovery. Do not advance the unwind in this phase.
        if self.peak > 0.035 and self.yaw > 0.75 and k > 0.012 and slope[1] < 0:
          change = max(0.0, change)
        timed += np.clip(change, -0.40 / v**2, 0.40 / v**2)
      if self.phase == 2:
        timed += self._recover(v, k, row, timed)
      request = self.prev + self.mix * (timed - self.prev)
    else:
      self.loss = 0.0
      self.base.clear()
      self.delay = 0.29
    self.history.append([request, k])
    return float(request) if self.phase else None

  def _recover(self, v, k, row, timed):
    """At the end of the turn, by the lane that it ends in."""
    left, right_line = float(row[66]), float(row[132])
    e = 0.5 * (left + right_line)
    ahead = 0.5 * float(row[82] + row[148])
    heading = (ahead - e) / 12
    ok = 2.35 <= right_line - left <= 4.5 and abs(e) < 1.7 and abs(heading) < 0.18 and max(row[531], row[533]) > -2.2
    target = np.clip((0.047 - k) / 0.032, 0.0, 1.0) if ok else 0.0
    self.tail += np.clip(target - self.tail, -0.12, 0.055)
    candidate = float(RECOVERY @ [e, heading * v, k * v * v, self.delay * heading * v, self.delay * k * v * v]) / v**2
    delta = np.clip(candidate - timed, -1.05 / v**2, 1.05 / v**2)
    # Keep the steering for the bend until it has nearly straightened.
    if delta < 0 and ahead > 0.25:
      delta *= np.clip((0.020 - k) / 0.010, 0.0, 1.0)
    # Favor a positive forward lane offset at the end of a right turn.
    preview = np.clip((ahead - 0.40) / 0.7, 0.0, 1.0) if ok else 0.0
    lift = np.clip((k - 0.004) / 0.012, 0.0, 1.0)
    return self.tail * (0.90 * delta + 0.17 * preview * lift / v**2)


class Navigation:
  """One per connection to a Jetson that runs this model."""

  def __init__(self):
    self.turn = RightTurn()
    self.command = None
    self.turning = False

  def prepare(self, views):
    """The route inputs of this frame, as filled for the model."""
    navigation, image = views['navigation'], views['nav_map']
    if navigation[0, -1] > MAX_DISTANCE:
      navigation.fill(0)
      image.fill(0)
    command = navigation[0]
    near = 0 <= command[-1] <= 1 and max(command[RIGHT], command[LEFT]) == 1 and np.count_nonzero(command[:-1]) == 1
    self.command = int(np.argmax(command[:-1])) if near and image.any() else None

  def correct(self, outputs):
    """The model's raw outputs with its route corrections in place."""
    corrected = outputs[CORRECTED]
    if not np.isfinite(corrected).all():
      raise ValueError('Invalid NOO v8 outputs')
    outputs[LATERAL] = corrected
    return outputs

  def steer(self, motion, outputs):
    """The curvature for a right turn, or None to leave the model's. motion: see motion()."""
    curvature = None
    if motion is None:
      self.turn.reset()
    else:
      curvature = self.turn.select(*motion, outputs, self.command)
    if curvature is not None and not math.isfinite(curvature):
      raise ValueError('Invalid NOO v8 steering')
    if (curvature is not None) != self.turning:
      from openpilot.common.swaglog import cloudlog
      self.turning = curvature is not None
      cloudlog.warning('NOO v8 right turn: %s', self.turning)
    return curvature


def motion(sm, camera):
  """How the car moves with this frame, or None where a right turn cannot be followed."""
  now, cs = time.monotonic(), sm['carState']
  if (str(cs.gearShifter) != 'drive' or not 0 <= now - camera.timestamp_eof * 1e-9 < FRESH or
      not (sm.valid['liveCalibration'] and sm.alive['liveCalibration'] and str(sm['liveCalibration'].calStatus) == 'calibrated') or
      not all(sm.valid[k] and sm.alive[k] and 0 <= now - sm.recv_time[k] < FRESH for k in ('carState', 'carControl'))):
    return None
  v, k = cs.vEgo, sm['carControl'].currentCurvature
  if not (math.isfinite(v) and math.isfinite(k)) or v < 0:
    return None
  return camera.frame_id, camera.timestamp_eof, v, k
