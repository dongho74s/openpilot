"""One clock for all that the FFSD cluster (ClusterHudDisplayMode 5) draws on the road: where our car is at the moment that is
shown, and what the comma's messages say, each with the time it is about. No raylib here.

The picture shows the road DELAY_S ago. Speed and turning come a few times a second; a little later they are known on both
sides of the moment shown and need no guess, so that lines, marks, junctions and cars all go by as the car really moved.
Whatever a message puts elsewhere than it was drawn goes over with settle(): neither its place nor its speed jumps.
"""
from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass, field

import numpy as np

try:
  from hlv.cluster_roadmarks import Pose
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_roadmarks import Pose

DELAY_S = 0.12
RESET_S = 1.0                # not drawn for this long: afresh
KEEP_S = 1.4                 # how far back a message may be placed
HOLD_S = 0.3                 # after its last message a speed goes on changing for this long
QUIET_S = (1.0, 1.5)         # and then nobody knows it any more: what we see comes to a stand
AHEAD_S = 1.0                # nothing is told of what comes later than this after the moment shown
SPEED_MAX_MPS, TURN_MAX_RPS = 100.0, 3.0      # faster than any car: a broken word
LAG_ODD_S, LAG_WORDS = 0.1, 8       # a clock that is said to be so much earlier is believed after as many words that agree
NONE_LATE = math.inf, 0, 0.0
LATE_S = 0.6                 # and one that is so much later when for so long no word has come sooner, if it was seen to go back,
LOST_LAG_S, LOST_S = 0.6, 2.5         # or if they are all later than this for so long: too late for a road to be drawn. Less is a link that is held up
RATE_FADE = 25.0             # 1/s: the way over of the speeds themselves
SHIFT_LEAK, SHIFT_SLEW = 0.001, 0.02      # s a second
SHIFT_CATCH, SHIFT_MOST = 2.0, 0.9        # and faster by this much a second of what is more than LAG_ODD_S away, but time never stands still for it
POSE_LAG_S = 0.023           # a livePose is about this long before its stamp (2026-12-28, against the gyroscope)
STANDING_MPS = (0.05, 0.4)   # the car does not turn while it stands
BACK_MPS = 0.5


def settle(off, speed, rate, dt: float):
  """What is left, dt later, of a way over and of its speed: critically damped, so that it never swings past its end. Numbers or
  arrays; the same whatever the time between two frames is."""
  push = speed + rate * off
  fade = np.exp(-rate * dt) if isinstance(rate, np.ndarray) else math.exp(-rate * dt)
  return (off + push * dt) * fade, (speed - rate * push * dt) * fade


@dataclass(slots=True)
class ModelTold:
  """One modelV2, in its own metres: ahead of the camera and to the right."""
  t: float                                       # when its picture was taken
  path: np.ndarray                               # n x 2
  lanes: tuple[np.ndarray, ...] = ()             # from left to right; the middle two are ours
  probs: tuple[float, ...] = ()
  edges: tuple[np.ndarray, ...] = ()             # left, right
  sure: tuple[float, ...] = ()                   # of the edges, 0..1
  changes: int = 0                               # we go into the next lane: -1 left, 1 right


@dataclass(slots=True)
class Told:
  """What the messages say now. Every time is by the comma's clock, s."""
  car: tuple[float, float, float] | None = None  # when, m/s (less than 0: back), m/s2
  turn: tuple[float, float] | None = None        # when, rad/s to the left
  model: ModelTold | None = None
  radar_t: float = 0.0
  lead_t: float = 0.0
  objects: tuple = ()                            # (slot, when, CameraObject | None), the oldest first; each only once
  lag: float | None = None                       # this computer's clock was so far ahead of the comma's when the last carState came, at most
  back: bool = False                             # which the comma sent before the one that was heard before it, by its own clock


class Rate:
  """A speed that is told now and then: straight from one to the next, and after the last on as it went."""
  __slots__ = ("off", "told")

  def __init__(self) -> None:
    self.told: list[tuple[float, float, float]] = []       # when, how much, how it changes after that
    self.off = 0.0

  def at(self, t: float) -> float:
    told = self.told
    if not told:
      return 0.0
    if t >= told[-1][0]:
      when, value, slope = told[-1]
      after = t - when
      return (value + slope * min(after, HOLD_S)) * (1.0 if after < QUIET_S[0] else 1.0 - _rise(after, *QUIET_S))
    for (t0, v0, _s), (t1, v1, _s1) in zip(reversed(told[:-1]), reversed(told), strict=False):
      if t >= t0:
        return v0 + (v1 - v0) * (t - t0) / (t1 - t0)
    return told[0][1]

  def hear(self, now: float, t: float, value: float, slope: float | None = None) -> None:
    """now: the moment that is shown. What is no number, or of another time, is as if it had not been said."""
    if not (math.isfinite(value) and t <= now + AHEAD_S) or self.told and t <= self.told[-1][0]:
      return
    before = self.at(now) if self.told else value
    if self.told and t - self.told[-1][0] > RESET_S:
      self.told.clear()
    if slope is None:
      slope = 0.8 * (value - self.told[-1][1]) / max(0.02, t - self.told[-1][0]) if self.told else 0.0
    self.told.append((t, value, slope))
    while len(self.told) > 3 and self.told[1][0] < now:
      del self.told[0]
    self.off += before - self.at(now)

  def step(self, t: float, dt: float) -> float:
    self.off *= math.exp(-RATE_FADE * dt)
    return self.at(t) + self.off


class Motion:
  """Our car's way on the ground, and the moment that is shown."""

  def __init__(self) -> None:
    self.last: float | None = None       # this computer's clock
    self._start()

  def _start(self) -> None:
    self.t = 0.0                         # the moment shown, by the comma's clock
    self.lag: float | None = None        # as it is, and as it is used
    self.odd = (0.0, 0)                  # another one that was said last, and how many times
    self.late = NONE_LATE                # the least of those that were all later than it, how many, and since when
    self.back = False                    # whether the comma's clock went back since then
    self.shift = 0.0
    self.speeds, self.turns = Rate(), Rate()
    self.ways = False, False             # whether it was told lately to go back, and ahead
    self.speed = self.turn = 0.0         # m/s and rad/s to the left, now
    self.pose = Pose()
    self.times: list[float] = []
    self.poses: list[Pose] = []

  def step(self, now: float, told: Told) -> float:
    """One frame; how long it is after the one before, s. 0 when all begins anew."""
    dt = 0.0 if self.last is None else now - self.last
    self.last = now
    fresh = not self.times or not 0.0 <= dt <= RESET_S
    if fresh:
      self._start()
      dt = 0.0
    if told.lag is not None:
      self._clock(told.lag, told.back, dt)
    lag = self.lag or 0.0
    away = lag - self.shift
    slew = min(SHIFT_MOST, SHIFT_SLEW + SHIFT_CATCH * max(0.0, abs(away) - LAG_ODD_S)) * dt
    self.shift = lag if fresh or abs(away) > RESET_S else self.shift + max(-slew, min(slew, away))
    t = now - self.shift - DELAY_S
    if self.times and not -0.5 < t - self.t < 1.5:          # another comma, or it began anew
      self._start()
      self.lag, self.shift, dt = lag, lag, 0.0
      t = now - lag - DELAY_S
    way = max(0.0, t - self.t) if self.times else 0.0
    if told.car is not None:
      self.speeds.hear(t, *told.car)
    if told.turn is not None:
      self.turns.hear(t, *told.turn)
    said = [v for _t, v, _slope in self.speeds.told]
    self.ways = bool(said) and min(said) < 0.0, bool(said) and max(said) > 0.0
    before = self.speed, self.turn
    self.speed = self._forward(self.speeds.step(t, dt))
    self.turn = self.turns.step(t, dt) * _rise(abs(self.speed), *STANDING_MPS)
    if self.times:
      self.pose = self.pose.moved((before[0] + self.speed) * 0.5, (before[1] + self.turn) * 0.5, way)
    if self.times and t <= self.t:                          # the same moment again
      self.poses[-1] = self.pose
    else:
      self.t = t
      self.times.append(t)
      self.poses.append(self.pose)
    if self.times[0] < self.t - KEEP_S - 0.5:
      cut = bisect_right(self.times, self.t - KEEP_S)
      del self.times[:cut], self.poses[:cut]
    return dt

  def _clock(self, lag: float, back: bool, dt: float) -> None:
    """A message can come late, but none before it was sent. One word of quite another time is a broken one, or came very late; many
    that agree are another comma, or one that began anew. When none is on time any more its clock was set back, if it was seen to go
    back; else they are held up on their way, and the ground goes by as before."""
    if self.lag is None:
      self.lag = lag
    elif -LAG_ODD_S < lag - self.lag < RESET_S:
      late = lag - self.lag > LAG_ODD_S
      least, words, since = self.late
      self.late = (min(least, lag), words + 1, since if words else self.last) if late else NONE_LATE
      self.back = late and (self.back or back)
      self.lag, self.odd = min(lag, self.lag + SHIFT_LEAK * dt), (0.0, 0)
      wait = LATE_S if self.back else LOST_S if self.late[0] - self.lag > LOST_LAG_S else math.inf
      if self.late[1] >= LAG_WORDS and self.last - self.late[2] >= wait:
        self.lag, self.late, self.back = self.late[0], NONE_LATE, False
    else:
      self.odd = lag, self.odd[1] + 1 if abs(lag - self.odd[0]) < LAG_ODD_S else 1
      if self.odd[1] >= LAG_WORDS:
        self.lag, self.odd = lag, (0.0, 0)

  def _forward(self, speed: float) -> float:
    """It stops, and goes on the other way only if it was told to."""
    back, ahead = self.ways
    return max(0.0, speed) if not back else speed if ahead else min(0.0, speed)

  def at(self, t: float) -> Pose:
    """Where the car was then; after the moment shown, where it will be as it goes now."""
    if t >= self.t:
      after = min(t - self.t, 1.0)
      middle = self.t + after * 0.5
      return self.pose.moved(self._forward(self.speeds.at(middle)), self.turns.at(middle) if abs(self.speed) > STANDING_MPS[1] else 0.0, after)
    i = bisect_right(self.times, t)
    if i == 0:
      return self.poses[0]
    a, b, k = self.poses[i - 1], self.poses[i], (t - self.times[i - 1]) / max(1e-6, self.times[i] - self.times[i - 1])
    return Pose(a.x + (b.x - a.x) * k, a.y + (b.y - a.y) * k, a.heading + (b.heading - a.heading) * k, a.travel + (b.travel - a.travel) * k)


def _rise(v: float, lo: float, hi: float) -> float:
  t = min(1.0, max(0.0, (v - lo) / (hi - lo)))
  return t * t * (3.0 - 2.0 * t)


# --- from the messages -----------------------------------------------------------------------------------------------
def _line(line) -> np.ndarray:
  """n x 2; without any points when there is not an x for every y."""
  x, y = np.asarray(line.x, float), np.asarray(line.y, float)
  return np.stack([x, y], axis=1) if x.shape == y.shape else np.zeros((0, 2))


def _sound(line: np.ndarray) -> bool:
  """Whether it can be a line on the road: numbers, none of them absurd. (A way that turns off may come back a little.)"""
  return len(line) >= 5 and bool(np.isfinite(line).all()) and float(np.abs(line).max()) < 1000.0


def _part(v: float) -> float:
  """A share, 0..1. What is no number is no share of anything."""
  return max(0.0, min(1.0, v)) if math.isfinite(v) else 0.0


def read_model(model) -> ModelTold | None:
  path = _line(model.position)
  if not _sound(path):
    return None
  lanes, probs = tuple(_line(line) for line in model.laneLines), tuple(_part(float(p)) for p in model.laneLineProbs)
  edges, sure = tuple(_line(line) for line in model.roadEdges), tuple(_part(1.0 - float(std) * 0.5) for std in model.roadEdgeStds)
  if len(lanes) != 4 or len(probs) != 4 or not all(_sound(line) for line in lanes):
    lanes, probs = (), ()
  if len(edges) != 2 or len(sure) != 2 or not all(_sound(line) for line in edges):
    edges, sure = (), ()
  meta = getattr(model, "meta", None)
  on = meta is not None and str(meta.laneChangeState) in ("laneChangeStarting", "laneChangeFinishing")
  changes = {"left": -1, "right": 1}.get(str(meta.laneChangeDirection), 0) if on else 0
  return ModelTold(int(model.timestampEof) * 1e-9, path, lanes, probs, edges, sure, changes)


@dataclass
class Reader:
  """Reads what is new in the messages, for each frame."""
  model: ModelTold | None = None
  stamps: dict[str, int] = field(default_factory=dict)
  turn: tuple[float, float] | None = None
  car: tuple[float, float, float] | None = None
  back: bool = False                                          # so says the lever
  sure: tuple[float, float] | None = None                     # the last valid word of the car's: when, and m/s
  backward: bool = False                                      # and whether it goes back by that
  wheels: bool = False                                        # they tell which way they turn, as a GM's do: we saw them turn back
  posed: bool = False                                         # the pose's last word had the turning
  heard: dict[int, float] = field(default_factory=dict)      # the camera's objects: which, and when last
  unread: Exception | None = None                             # why a model could not be read

  def read(self, get, stamp, now: float, objects: tuple = (), valid: bool = True) -> Told:
    """get: the service's data, None when it is not alive or not valid; stamp: when the comma sent it, ns by its clock; now: by
    this computer's; objects: the camera's, (slot, when, what): the same ones may come again and again; valid: whether the comma
    vouches for its carState. If not, it says how fast the car is all the same, but not which way it goes."""
    fresh = []
    for one in sorted(objects, key=lambda one: one[1]):
      if one[1] > self.heard.get(one[0], 0.0) or one[1] < self.heard[one[0]] - RESET_S:      # or another comma's clock
        self.heard[one[0]] = one[1]
        fresh.append(one)
    told = Told(objects=tuple(fresh), radar_t=stamp("liveTracks") * 1e-9, lead_t=stamp("radarState") * 1e-9)
    before = self.stamps.get("carState", 0)
    if self._new("carState", stamp):
      data = get("carState")
      if data is not None:
        t = stamp("carState") * 1e-9
        speed, more = float(data.vEgo), float(data.aEgo)
        if abs(speed) <= SPEED_MAX_MPS:
          if valid:
            self._which_way(t, speed, str(getattr(data, "gearShifter", "")) == "reverse")
          if speed < 0.0 and not self.backward or speed >= 0.0 and self.backward:
            speed, more = -speed, -more
          least, most = (-4.0, 6.0) if speed < 0.0 else (-6.0, 4.0)
          self.car = t, speed, max(least, min(most, more)) if math.isfinite(more) else 0.0
        told.lag, told.back = now - t, stamp("carState") < before
    told.car = self.car
    # the gyroscope's word when the pose has it, else what the pictures say
    pose = get("livePose")
    if pose is None:
      self.posed = False
    elif self._new("livePose", stamp):
      way = pose.angularVelocityDevice
      self.posed = bool(way.valid) and self._turns(stamp("livePose") * 1e-9 - POSE_LAG_S, way.z)
    if not self.posed:
      data = get("cameraOdometry")
      if data is not None and self._new("cameraOdometry", stamp) and len(data.rot) > 2:
        self._turns(int(data.timestampEof) * 1e-9, data.rot[2])
    told.turn = self.turn
    if self._new("modelV2", stamp):
      data = get("modelV2")
      try:
        self.model = read_model(data) if data is not None else None
      except Exception as exc:                                # of another version: what the last one told gets older
        self.model, self.unread = None, exc
    told.model = self.model
    return told

  def _which_way(self, t: float, speed: float, lever: bool) -> None:
    """Most cars' wheels do not say which way they turn, and the lever only when they stood, or when nothing was heard for a while."""
    self.wheels = self.wheels or speed < -BACK_MPS
    if self.sure is None or min(abs(speed), abs(self.sure[1])) < BACK_MPS or not 0.0 <= t - self.sure[0] <= RESET_S:
      self.back = lever
    self.sure, self.backward = (t, speed), speed < 0.0 or self.back and not self.wheels

  def _turns(self, t: float, right: float) -> bool:
    """right: how fast, rad/s. Whether that can be."""
    if not abs(float(right)) <= TURN_MAX_RPS:
      return False
    self.turn = t, -float(right)
    return True

  def _new(self, name: str, stamp) -> bool:
    now = stamp(name)
    if not now or now == self.stamps.get(name):
      return False
    self.stamps[name] = now
    return True


def _points(points) -> np.ndarray:
  return np.array([(p.forward_m, p.lateral_m) for p in points], float).reshape(-1, 2)


def told_of(state, now: float, before: ModelTold | None = None) -> Told:
  """The same from a state without them (a recording, the demo): as if all of it came this very moment."""
  lanes = [_points(lane.model_points) for lane in state.lanes if lane.visible]
  lanes = sorted((line for line in lanes if len(line) > 4), key=lambda line: float(np.interp(10.0, line[:, 0], line[:, 1])))
  left = [line for line in lanes if float(np.interp(10.0, line[:, 0], line[:, 1])) < 0.0][-2:]
  right = [line for line in lanes if float(np.interp(10.0, line[:, 0], line[:, 1])) >= 0.0][:2]
  blank = np.array([(x, 0.0) for x in range(5)], float)
  four = ([blank] * (2 - len(left)) + left, right + [blank] * (2 - len(right)))
  probs = ([0.0] * (2 - len(left)) + [1.0] * len(left), [1.0] * len(right) + [0.0] * (2 - len(right)))
  edges = [_points(points) for points in (state.left_road_edge_points, state.right_road_edge_points)]
  path = _points(state.model_path)
  model = None
  if len(path) > 1 or lanes:
    model = ModelTold(now, path if len(path) > 1 else blank, tuple(four[0] + four[1]), tuple(probs[0] + probs[1]),
                      tuple(line if len(line) > 4 else blank for line in edges), tuple(float(len(line) > 4) for line in edges))
  speed = max(0.0, float(state.speed_kph or 0.0)) / 3.6 * (-1.0 if getattr(state, "gear_text", None) == "R" else 1.0)
  objects = tuple((i, now, obj) for i, obj in enumerate(getattr(state, "camera_objects", ()) or ()))
  marks = getattr(state, "road_marks", None)
  return Told((now, speed, 0.0), (now, marks.yaw_rate if marks is not None else 0.0), model, now, now, objects, 0.0)
