"""What is painted on the road (cereal RoadMarks, made in selfdrive/carrot/road_marks) for the custom cluster's drawn road.

Only for ClusterHudDisplayMode 3. No raylib here: this reads the message, moves what it says along with the car between two
messages, and says where the drawn traffic light stands and which lamp is lit. cluster_road_draw.py draws it.
Positions are modelV2's: metres, x forward, y to the right. The message has the road tidied up: all its lines run beside one
curve, the middle of our lane, a lane's width apart; a line is named by its place, 0 left of us and 1 right of us.
"""
from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

try:
  import cluster_layout2 as L2
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2

STALE_S = 0.5            # without a message for this long only the model's own lines are drawn
FADE_S = 0.3             # what comes, goes or gets another style
LAG_MAX_S = 0.5          # from the camera's picture to the message; more than this is not believed
RESET_S = 1.0            # two messages further apart than this have nothing to do with each other
MAX_MARKS, MAX_POINTS = 200, 6000
MAX_LINES, MAX_PLACE, MAX_CENTER_POINTS, MAX_OPEN = 24, 12, 200, 8
MAX_LANE_COUNT, MAX_POSTS = 9, 120
LANE_MIN_M, LANE_MAX_M = 2.0, 6.0
KINDS = ("crosswalk", "stopLine", "arrow", "symbol")
COLORS = ("white", "yellow", "blue")
# a style's strands from left to right: how far from the line's middle, as part of the space between two of them; dashed
STRANDS = {"solid": ((0.0, False),), "dashed": ((0.0, True),), "doubleSolid": ((-0.5, False), (0.5, False)),
           "solidDashed": ((-0.5, False), (0.5, True)), "dashedSolid": ((-0.5, True), (0.5, False))}

MARK_FADE_S = 0.12       # time constant; the message fades them itself, ten times a second
GLIDE_S = 0.15           # time constant: what a new message puts a little elsewhere gets there
GLIDE_MAX_M = 1.0        # further away it is another one
NEAR_M = -7.5            # the panel's lower edge
FAN_LENGTH_M, FAN_WIDTH_M = 6.0, 1.5  # larger marks are cut up, so that the scene's fades run across them
CUT_LENGTH_M, CUT_WIDTH_M = 1.6, 1.2

CENTER_STEP_M = 2.5
LANE_CHANGE_AT_M = 10.0  # where a new message's lane is compared with the one before
OPEN_SAME_M = 4.0
RUN_MIN_M = 0.15
LANE_CHANGE_S = 0.3      # the strip of lanes going over to other numbers

SIGNAL_FADE_S = 0.3
SIGNAL_GREEN_S = 2.0     # after red; the C4's screen shows green as long (ui/mici/onroad/traffic_light.py)
SIGNAL_RED_GAP_S = 2.0   # trafficState is 0 for a moment between red and green
SIGNAL_M = 30.0          # where the light stands when neither a stop line nor the plan says it
SIGNAL_NEAR_M, SIGNAL_FAR_M = 7.0, 60.0
SIGNAL_PASSED_M = -2.0
SIGNAL_EASE_S = 0.35
BUMPER_M = 2.0           # the car's front ahead of the camera (cluster_ar)
RED, YELLOW, GREEN = 0, 1, 2          # left to right on a Korean light


@dataclass(frozen=True, slots=True)
class Mark:
  id: int
  kind: str
  color: str
  alpha: float
  xy: np.ndarray   # n x 2
  cx: float = 0.0  # its middle
  cy: float = 0.0


@dataclass(frozen=True, slots=True)
class LineTold:
  place: int            # it runs (place - 0.5) lanes to the right of the middle of ours
  style: str
  color: str
  alpha: float
  edge: bool            # the road ends here


@dataclass(frozen=True, slots=True)
class Post:
  id: int
  x: float
  y: float
  height: float
  alpha: float
  striped: bool


@dataclass(frozen=True, slots=True)
class RoadMarksInput:
  """One message. eof is by the comma's clock, at and received by this computer's (they differ on a Jetson)."""
  eof: float
  at: float
  received: float
  speed: float = 0.0
  yaw_rate: float = 0.0
  marks: tuple[Mark, ...] = ()
  lines: tuple[LineTold, ...] = ()      # none: the road is not known, only what lies on it
  lane_width: float = 0.0
  center: np.ndarray | None = None      # n x 2, the middle of our lane
  open: tuple[tuple[float, float], ...] = ()       # from, to: no line there
  lane_count: int = 0                   # lanes our way, and ours of them from the left; 0: not known
  lane_index: int = 0
  posts: tuple[Post, ...] = ()


def _get(obj, name: str):
  return obj[name] if isinstance(obj, dict) else getattr(obj, name)


def _added(obj, name: str, default):
  """A field that a recording or a comma of before does not have."""
  return obj.get(name, default) if isinstance(obj, dict) else getattr(obj, name, default)


def _marks(told) -> list[Mark]:
  """All their points in one array: a message brings hundreds, ten times a second."""
  heads, flat = [], []
  for m in told:
    if len(heads) >= MAX_MARKS or len(flat) > 2 * MAX_POINTS:
      break
    kind, alpha, xy = str(_get(m, "kind")), float(_get(m, "alpha")), list(_get(m, "xy"))
    if kind in KINDS and alpha > 0.0 and len(xy) >= 6 and len(xy) % 2 == 0:
      heads.append((int(_get(m, "id")), kind, str(_get(m, "color")), min(1.0, alpha), len(xy) // 2))
      flat += xy
  if not heads:
    return []
  points = np.array(flat, float).reshape(-1, 2)
  count = np.array([head[-1] for head in heads])
  first = np.cumsum(count) - count
  middle = np.add.reduceat(points, first, axis=0) / count[:, None]
  sound = np.logical_and.reduceat((np.abs(points) < 300.0).all(axis=1), first)        # a nan is not
  return [Mark(name, kind, color, alpha, points[at:at + n], float(cx), float(cy))
          for (name, kind, color, alpha, n), at, (cx, cy), good in zip(heads, first, middle, sound, strict=True) if good]


def _posts(told) -> Iterable[Post]:
  for i, post in enumerate(told):
    if i >= MAX_POSTS:
      break
    x, y, height, alpha = (float(_get(post, name)) for name in ("x", "y", "height", "alpha"))
    if math.isfinite(x + y + height) and abs(x) < 300.0 and abs(y) < 100.0 and height > 0.05 and alpha > 0.0:
      yield Post(int(_get(post, "id")), x, y, min(height, 3.0), min(1.0, alpha), bool(_get(post, "striped")))


def _center(flat) -> np.ndarray | None:
  """x0, y0, x1, y1 .. as a smooth curve with a point every CENTER_STEP_M, or None."""
  xy = np.array(list(flat), float)
  if not 4 <= len(xy) <= 2 * MAX_CENTER_POINTS or len(xy) % 2 or not np.abs(xy).max() < 300.0:
    return None
  xy = xy.reshape(-1, 2)
  xy = xy[np.concatenate([[True], np.diff(np.maximum.accumulate(xy[:, 0])) > 0.05])]       # only ever ahead
  if xy[-1, 0] - xy[0, 0] < 10.0:
    return None
  x, y = xy[:, 0], xy[:, 1]
  slope = np.gradient(y, x)
  at = np.linspace(x[0], x[-1], max(2, round((x[-1] - x[0]) / CENTER_STEP_M) + 1))
  k = np.clip(np.searchsorted(x, at, side="right") - 1, 0, len(x) - 2)
  h = x[k + 1] - x[k]
  t = (at - x[k]) / h
  u = 1.0 - t
  return np.stack([at, (1.0 + 2.0 * t) * u * u * y[k] + t * u * u * h * slope[k] + t * t * (3.0 - 2.0 * t) * y[k + 1] - t * t * u * h * slope[k + 1]], axis=1)


def stations(p: np.ndarray) -> np.ndarray:
  """How far along a curve its points are, from where the car is (x = 0)."""
  way = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(p[:, 0]), np.diff(p[:, 1])))])
  return way - np.interp(0.0, p[:, 0], way)


def _lines(told) -> Iterable[LineTold]:
  places = set()
  for i, line in enumerate(told):
    if i >= MAX_LINES:
      break
    place, alpha, style, color = int(_get(line, "place")), float(_get(line, "alpha")), str(_get(line, "style")), str(_get(line, "color"))
    if alpha > 0.0 and abs(place) <= MAX_PLACE and place not in places and style in STRANDS and color in COLORS:
      places.add(place)
      yield LineTold(place, style, color, min(1.0, alpha), bool(_get(line, "edge")))


def read_message(data, received: float, lag_s: float | None = None, at: float | None = None) -> RoadMarksInput | None:
  """data: RoadMarks, or the same as a dict. lag_s: from the picture to the message, by the comma's clock; at: when the
  message was made, by this computer's. None when it says that it is not valid."""
  if not bool(_get(data, "valid")):
    return None
  speed, yaw_rate = float(_get(data, "speed")), float(_get(data, "yawRate"))
  if not (math.isfinite(speed) and math.isfinite(yaw_rate) and abs(speed) < 90.0 and abs(yaw_rate) < 3.0):
    return None
  marks = _marks(_get(data, "marks"))
  center, width = _center(_added(data, "center", ())), float(_added(data, "laneWidth", 0.0))
  lines = tuple(_lines(_added(data, "lines", ()))) if center is not None and LANE_MIN_M <= width <= LANE_MAX_M else ()
  ends = [float(v) for v in _added(data, "open", ())][:2 * MAX_OPEN]
  gaps = tuple(sorted((a, b) for a, b in zip(ends[::2], ends[1::2], strict=False) if abs(a) < 300.0 and abs(b) < 300.0 and b - a > RUN_MIN_M))
  count, index = int(_added(data, "laneCount", 0)), int(_added(data, "laneIndex", 0))
  if not 1 <= index <= count <= MAX_LANE_COUNT:
    count = index = 0
  made = received if at is None else at
  lag = lag_s if lag_s is not None and 0.0 <= lag_s <= LAG_MAX_S else 0.1
  return RoadMarksInput(int(_get(data, "timestampEof")) * 1e-9, made - lag, received, speed, yaw_rate, tuple(marks), lines,
                        width, center, gaps, count, index, tuple(_posts(_added(data, "posts", ()))))


# --- the car's way ---------------------------------------------------------------------------------------------------
@dataclass(slots=True)
class Pose:
  """Where the car is and points to since the first message; travel: how far it has driven."""
  x: float = 0.0
  y: float = 0.0
  heading: float = 0.0   # positive to the left, as yawRate
  travel: float = 0.0

  def moved(self, speed: float, yaw_rate: float, dt: float) -> Pose:
    way, middle = speed * dt, self.heading + yaw_rate * dt * 0.5
    return Pose(self.x + way * math.cos(middle), self.y - way * math.sin(middle), self.heading + yaw_rate * dt, self.travel + way)

  def world(self, p: np.ndarray) -> np.ndarray:
    c, s = math.cos(self.heading), math.sin(self.heading)
    return np.stack([self.x + p[:, 0] * c + p[:, 1] * s, self.y - p[:, 0] * s + p[:, 1] * c], axis=1)

  def place(self, x: float, y: float) -> tuple[float, float]:
    c, s = math.cos(self.heading), math.sin(self.heading)
    return self.x + x * c + y * s, self.y - x * s + y * c

  def seen(self, w: np.ndarray) -> np.ndarray:
    c, s = math.cos(self.heading), math.sin(self.heading)
    x, y = w[:, 0] - self.x, w[:, 1] - self.y
    return np.stack([x * c - y * s, x * s + y * c], axis=1)


# --- outlines to triangles -------------------------------------------------------------------------------------------
@lru_cache(maxsize=64)
def fan(n: int) -> np.ndarray:
  i = np.arange(1, n - 1)
  return np.stack([np.zeros_like(i), i, i + 1], axis=1).reshape(-1)


@lru_cache(maxsize=64)
def _quads(n: int) -> np.ndarray:
  return (np.arange(n)[:, None] * 4 + np.array([0, 1, 2, 0, 2, 3])).reshape(-1)


def turning(rings: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Which of m x n x 2 outlines are convex, and their areas (the sign says which way round they run)."""
  after = np.roll(rings, -1, axis=1)
  d = after - rings
  e = np.roll(d, -1, axis=1)
  cross = d[..., 0] * e[..., 1] - d[..., 1] * e[..., 0]
  area = 0.5 * np.sum(rings[..., 0] * after[..., 1] - rings[..., 1] * after[..., 0], axis=1)
  small = 1e-6 * np.maximum(1.0, np.abs(area))[:, None]
  return (cross >= -small).all(axis=1) | (cross <= small).all(axis=1), area


def finer(ring: np.ndarray) -> np.ndarray:
  """The outline with points between those that are far apart."""
  d = np.roll(ring, -1, axis=0) - ring
  n = np.maximum(1, np.ceil(np.maximum(np.abs(d[:, 0]) / CUT_LENGTH_M, np.abs(d[:, 1]) / CUT_WIDTH_M))).astype(int)
  if n.max() == 1:
    return ring
  of = np.repeat(np.arange(len(ring)), n)
  t = (np.arange(len(of)) - np.repeat(np.cumsum(n) - n, n)) / n[of]
  return ring[of] + d[of] * t[:, None]


def cut(ring: np.ndarray) -> np.ndarray:
  """q x 4 x 2: any outline as pieces between two distances ahead, none wider than CUT_WIDTH_M. A concave one is right too."""
  a, b = ring, np.roll(ring, -1, axis=0)
  swap = a[:, 0] > b[:, 0]
  lo, hi = np.where(swap[:, None], b, a), np.where(swap[:, None], a, b)
  first, last = float(ring[:, 0].min()), float(ring[:, 0].max())
  levels = np.unique(np.concatenate([np.round(ring[:, 0], 3), np.arange(first, last, CUT_LENGTH_M)]))
  x0, x1 = levels[:-1], levels[1:]
  middle = (x0 + x1) * 0.5
  over = (lo[None, :, 0] < middle[:, None]) & (hi[None, :, 0] > middle[:, None])
  slope = (hi[:, 1] - lo[:, 1]) / np.maximum(hi[:, 0] - lo[:, 0], 1e-9)

  def across(x):
    return lo[None, :, 1] + (x[:, None] - lo[None, :, 0]) * slope[None, :]
  order = np.argsort(np.where(over, across(middle), np.inf), axis=1)
  count = over.sum(axis=1) // 2
  row = np.repeat(np.arange(len(middle)), count)
  if not len(row):
    return np.zeros((0, 4, 2))
  k = np.arange(len(row)) - np.repeat(np.cumsum(count) - count, count)
  left, right = order[row, 2 * k], order[row, 2 * k + 1]
  near, far = across(x0), across(x1)
  l0, r0, l1, r1 = near[row, left], near[row, right], far[row, left], far[row, right]
  n = np.maximum(1, np.ceil(np.maximum(r0 - l0, r1 - l1) / CUT_WIDTH_M)).astype(int)
  of = np.repeat(np.arange(len(row)), n)
  j = np.arange(len(of)) - np.repeat(np.cumsum(n) - n, n)
  t0, t1 = j / n[of], (j + 1) / n[of]
  out = np.empty((len(of), 4, 2))
  out[:, 0, 0] = out[:, 1, 0] = x0[row[of]]
  out[:, 2, 0] = out[:, 3, 0] = x1[row[of]]
  w0, w1 = (r0 - l0)[of], (r1 - l1)[of]
  out[:, 0, 1], out[:, 1, 1] = l0[of] + w0 * t0, l0[of] + w0 * t1
  out[:, 3, 1], out[:, 2, 1] = l1[of] + w1 * t0, l1[of] + w1 * t1
  return out


class Shapes:
  """Several marks as one set of arrays. points[:edge] are the outlines, whose soft edge lies outside them; the rest is
  only for the surface. Everything that a frame needs is worked out here, when a message comes."""

  def __init__(self, rings: list[np.ndarray]) -> None:
    outline, inner, surface, around, owner, inner_owner, sides = [], [], [], [], [], [], []
    at, parts = 0, []
    alike: dict[int, list[int]] = {}
    for i, ring in enumerate(rings):
      alike.setdefault(len(ring), []).append(i)

    def add(group: np.ndarray, names: np.ndarray, area: np.ndarray, whole: bool) -> None:
      nonlocal at
      m, n = group.shape[:2]
      base = at + np.arange(m)[:, None] * n
      if whole:
        surface.append((base + fan(n)).reshape(-1))
      k = np.arange(n)
      around.append((base[..., None] + np.stack([np.roll(k, 1), k, np.roll(k, -1)], axis=1)).reshape(-1, 3))
      outline.append(group.reshape(-1, 2))
      owner.append(np.repeat(names, n))
      sides.append(np.repeat(np.where(area > 0.0, 1.0, -1.0), n))
      at += m * n

    for names in alike.values():        # most are bars of four corners: all of them at once
      group, names = np.stack([rings[i] for i in names]), np.array(names)
      size = group.max(axis=1) - group.min(axis=1)
      convex, area = turning(group)
      whole = convex & (size[:, 0] <= FAN_LENGTH_M) & (size[:, 1] <= FAN_WIDTH_M)
      if whole.any():
        add(group[whole], names[whole], area[whole], True)
      for ring, i, a in zip(group[~whole], names[~whole], area[~whole], strict=True):
        parts.append((i, cut(ring)))
        add(finer(ring)[None], np.array([i]), np.array([a]), False)
    self.edge = at
    for i, quads in parts:
      surface.append(_quads(len(quads)) + at)
      inner.append(quads.reshape(-1, 2))
      inner_owner.append(np.full(4 * len(quads), i))
      at += 4 * len(quads)
    self.points = np.concatenate(outline + inner) if at else np.zeros((0, 2))
    self.owner = np.concatenate(owner + inner_owner) if at else np.zeros(0, int)
    self.side = np.concatenate(sides) if sides else np.zeros(0)
    ring = np.concatenate(around) if around else np.zeros((0, 3), int)
    self.before, here, self.after = ring[:, 0], ring[:, 1], ring[:, 2]
    # the soft edge: from the outline (here, after) to the same points pushed out, which a frame puts behind all points
    out = here + at
    rim = np.stack([here, self.after, self.after + at, here, self.after + at, out], axis=1).reshape(-1)
    self.index = np.concatenate([*surface, rim]) if at else np.zeros(0, int)


# --- the lines -------------------------------------------------------------------------------------------------------
def without(runs: list[tuple[float, float, float]], gaps: list[tuple[float, float, float]]) -> list[tuple[float, float, float]]:
  """Runs of paint (from, to, how much of it is seen) with gaps (from, to, how far they have opened)."""
  for lo, hi, opened in gaps:
    if opened <= 0.0:
      continue
    out = []
    for a, b, seen in runs:
      if b <= lo or a >= hi:
        out.append((a, b, seen))
        continue
      if lo - a >= RUN_MIN_M:
        out.append((a, lo, seen))
      if opened < 1.0:
        out.append((max(a, lo), min(b, hi), seen * (1.0 - opened)))
      if b - hi >= RUN_MIN_M:
        out.append((hi, b, seen))
    runs = out
  return runs


class Line:
  """One line of the road. seen: how much of it has come; styles and colors: how much of it is drawn in which."""
  __slots__ = ("alpha", "colors", "edge", "seen", "styles", "told")

  def __init__(self, told: LineTold, seen: float) -> None:
    self.told: LineTold | None = told
    self.seen, self.alpha, self.edge = seen, told.alpha, float(told.edge)
    self.styles, self.colors = {told.style: 1.0}, {told.color: 1.0}

  def step(self, dt: float) -> bool:
    """False: it has gone."""
    told = self.told
    self.seen = L2.approach(self.seen, 0.0 if told is None else 1.0, dt, FADE_S)
    if told is not None:
      self.alpha += (told.alpha - self.alpha) * L2.ease(dt, MARK_FADE_S)
      self.edge = L2.approach(self.edge, float(told.edge), dt, FADE_S)
      _over(self.styles, told.style, dt)
      _over(self.colors, told.color, dt)
    return self.seen > 0.0


def _over(shares: dict[str, float], to: str, dt: float) -> None:
  """One of several ways to draw it takes over from the others."""
  if shares.get(to) == 1.0 and len(shares) == 1:
    return
  shares.setdefault(to, 0.0)
  for name in list(shares):
    shares[name] = L2.approach(shares[name], float(name == to), dt, FADE_S)
    if shares[name] <= 0.0 and name != to:
      del shares[name]


@dataclass(slots=True)
class Gap:
  """Where no line is drawn, by the way driven. opened: 0..1."""
  a: float
  b: float
  told: tuple[float, float] | None
  opened: float = 0.0


# --- which lane -------------------------------------------------------------------------------------------------------
class LaneStrip:
  """The strip of lanes under our car: how much of it, of each of its fields and of its words is seen."""

  def __init__(self) -> None:
    self.alpha = 0.0
    self.place = 0.0                    # of the filled field, 0 the leftmost
    self.fields = [0.0] * MAX_LANE_COUNT
    self.words = ("", "")               # before, now
    self.turn = 1.0

  def update(self, count: int, index: int, dt: float) -> bool:
    shown = count > 0 and index > 0
    if shown:
      word = f"{index}차로 / {count}"
      if self.alpha <= 0.0:
        self.place, self.words, self.turn = float(index - 1), ("", word), 1.0
        self.fields = [float(i < count) for i in range(MAX_LANE_COUNT)]
      elif word != self.words[1]:
        self.words, self.turn = (self.words[1], word), 0.0
      step = max(1.0, abs(index - 1 - self.place))
      self.place = L2.approach(self.place / step, (index - 1) / step, dt, LANE_CHANGE_S) * step
      self.fields = [L2.approach(v, float(i < count), dt, LANE_CHANGE_S) for i, v in enumerate(self.fields)]
      self.turn = L2.approach(self.turn, 1.0, dt, LANE_CHANGE_S)
    self.alpha = L2.approach(self.alpha, float(shown), dt, LANE_CHANGE_S)
    return self.alpha > 0.0


# --- the traffic light -----------------------------------------------------------------------------------------------
class SignalRule:
  """Which lamp to show. trafficState 1 is a red light. 2 is not a green one: it only says that the model means to drive on,
  which it does on every open road, so green has to come right after red, be seen by the camera or be told by the navigation."""

  def __init__(self) -> None:
    self.red_at = self.green_at = -math.inf
    self.state = 0

  def lamp(self, traffic: int, seen: int, navigation: str | None, now: float) -> int | None:
    if traffic == 1:
      self.red_at, self.green_at = now, -math.inf
    elif traffic == 2 and self.state != 2:
      self.green_at = now if now - self.red_at <= SIGNAL_RED_GAP_S else -math.inf
    elif traffic != 2:
      self.green_at = -math.inf
    self.state = traffic
    if traffic == 1:
      return RED
    if seen == 2 or navigation == "green" or 0.0 <= now - self.green_at < SIGNAL_GREEN_S:
      return GREEN
    return None


@dataclass(frozen=True, slots=True)
class SignalView:
  forward: float
  lateral: float
  alpha: float
  lamps: tuple[float, float, float]
  seconds: int


class Signal:
  """Where the light stands and how bright each lamp is."""

  def __init__(self) -> None:
    self.rule = SignalRule()
    self.lamps = [0.0, 0.0, 0.0]
    self.alpha = 0.0
    self.forward = self.lateral = 0.0
    self.fixed = False
    self.passed: int | None = None

  def update(self, now: float, dt: float, speed: float, plan: tuple[int, int], navigation: tuple[str, int] | None,
             line: tuple[float, float] | None, stop: float | None, told_m: float | None, side) -> SignalView | None:
    """plan: longitudinalPlan's trafficState and signalObservationColor; navigation: its lamp and seconds; line: the stop
    line of our lane; stop: where the model stops; told_m: how far the navigation says it is; side: the road's middle at x."""
    word = navigation[0] if navigation else None
    lamp = self.rule.lamp(plan[0], plan[1], word, now)
    if lamp is None or lamp != self.passed:
      self.passed = None
    place = line[0] if line else stop if lamp == RED and stop is not None else told_m
    if place is None:
      place = SIGNAL_M
    if self.alpha <= 0.0:
      self.forward, self.fixed = place, line is not None
    elif lamp is not None:
      # what stands on the road comes nearer by itself; the 30 m do not
      moved = speed * dt if line or self.fixed else 0.0
      self.fixed = self.fixed or line is not None
      self.forward -= moved
      if line or not self.fixed:
        self.forward += (place - self.forward) * L2.ease(dt, SIGNAL_EASE_S)
    elif self.fixed:
      self.forward -= speed * dt
    if self.fixed and self.forward < SIGNAL_PASSED_M and lamp is not None:
      self.passed = lamp
    if self.passed is not None:
      lamp = None
    self.alpha = L2.approach(self.alpha, 0.0 if lamp is None else 1.0, dt, SIGNAL_FADE_S)
    if lamp is not None:         # a light that goes keeps its lamp
      for i in range(3):
        self.lamps[i] = L2.approach(self.lamps[i], float(i == lamp), dt, SIGNAL_FADE_S)
    if self.alpha <= 0.0:
      self.lamps, self.fixed = [0.0, 0.0, 0.0], False
      return None
    at = max(SIGNAL_NEAR_M, min(SIGNAL_FAR_M, self.forward))
    want = line[1] if line else side(at)
    self.lateral = want if self.alpha < 0.1 else self.lateral + (want - self.lateral) * L2.ease(dt, SIGNAL_EASE_S)
    agrees = (lamp, word) in ((RED, "red"), (GREEN, "green"))
    return SignalView(at, self.lateral, self.alpha, (self.lamps[0], self.lamps[1], self.lamps[2]), navigation[1] if agrees else 0)


# --- all of it, frame by frame ---------------------------------------------------------------------------------------
class Held:
  """A mark that is shown: as the message had it, from where the car was then."""
  __slots__ = ("alpha", "color", "cx", "cy", "kind", "ox", "oy", "pose", "told", "wx", "wy", "xy")

  def __init__(self, mark: Mark, pose: Pose) -> None:
    self.kind, self.color, self.told, self.xy = mark.kind, mark.color, mark.alpha, mark.xy
    self.cx, self.cy, self.pose = mark.cx, mark.cy, pose
    self.wx, self.wy = pose.place(mark.cx, mark.cy)       # its middle in the world
    self.alpha = self.ox = self.oy = 0.0                  # how much of it is seen; its way over from another place, m


@dataclass(slots=True)
class Posts:
  """The posts beside the lanes, one row each."""
  ids: list[int]
  world: np.ndarray      # n x 2
  height: np.ndarray
  striped: np.ndarray
  told: np.ndarray       # how much of it the message shows
  shown: np.ndarray
  off: np.ndarray        # n x 2, m


@dataclass(slots=True)
class Layer:
  shapes: Shapes
  marks: list[Held]
  shown: np.ndarray      # per mark
  told: np.ndarray
  off: np.ndarray        # per mark, m


class RoadMarksView:
  def __init__(self) -> None:
    self.signal = Signal()
    self.strip = LaneStrip()
    self.last: float | None = None
    self.amount = 0.0
    self._forget()

  def _forget(self) -> None:
    self.message: RoadMarksInput | None = None
    self.marks: dict[int, Held] = {}
    self.pose = Pose()           # at the last message
    self.now = Pose()            # at this frame
    self.road = 0.0              # how much of the message's road is drawn, the rest is the model's own lines
    self.lines: dict[int, Line] = {}         # by their place
    self.width = 0.0
    self.center = self.slide = np.zeros(0)   # the middle of our lane in the world, and its way over from where it was, m to the right
    self.sides = [0.0, 0.0]      # the places of the outermost lines
    self.gaps: list[Gap] = []
    self.paint: Layer | None = None
    self.posts: Posts | None = None
    self.shift: float | None = None

  def update(self, state, now: float) -> bool:
    """One frame. False: nothing of this is on the screen."""
    message = getattr(state, "road_marks", None)
    dt = 0.0 if self.last is None else now - self.last
    self.last = now
    if not 0.0 <= dt <= RESET_S:
      self._forget()
      self.signal, self.strip, self.amount, dt = Signal(), LaneStrip(), 0.0, 0.0
    fresh = message is not None and now - message.received <= STALE_S
    if not fresh and self.amount <= 0.0:
      if self.message is not None:
        self._forget()
        self.strip = LaneStrip()
      return False
    if fresh and (self.message is None or message.eof != self.message.eof):
      self._take(message)
    self.amount = L2.approach(self.amount, 1.0 if fresh else 0.0, dt, FADE_S)
    known = self.message
    # The way since then. Not much further than the messages go: without them the last speed is only a guess.
    since = min(max(0.0, now - (self.shift or 0.0) - known.eof), STALE_S + LAG_MAX_S)
    self.now = self.pose.moved(known.speed if known.speed > 0.1 else 0.0, known.yaw_rate, since)
    for layer in (self.paint, self.posts):
      if layer is not None:
        layer.shown += (layer.told - layer.shown) * L2.ease(dt, MARK_FADE_S)
        layer.off *= math.exp(-dt / GLIDE_S)
    self.road = L2.approach(self.road, float(fresh and bool(known.lines)), dt, FADE_S)
    if self.lines:
      self.slide *= math.exp(-dt / GLIDE_S)
      self.lines = {place: line for place, line in self.lines.items() if line.step(dt)}
      self.width += (known.lane_width - self.width) * L2.ease(dt, GLIDE_S) if known.lines else 0.0
      ends = [place for place, line in self.lines.items() if line.told is not None]
      for i, to in enumerate((min(ends), max(ends)) if ends else ()):
        self.sides[i] += (to - self.sides[i]) * L2.ease(dt, GLIDE_S)
    for gap in self.gaps:
      gap.opened = L2.approach(gap.opened, float(gap.told is not None), dt, FADE_S)
      if gap.told is not None:
        gap.a, gap.b = (v + (to - v) * L2.ease(dt, GLIDE_S) for v, to in zip((gap.a, gap.b), gap.told, strict=True))
    self.gaps = [gap for gap in self.gaps if gap.told is not None or gap.opened > 0.0]
    self.strip.update(known.lane_count if fresh else 0, known.lane_index if fresh else 0, dt)
    return True

  def _take(self, message: RoadMarksInput) -> None:
    before = self.message
    if before is None or not 0.0 < message.eof - before.eof <= RESET_S:
      amount = self.amount
      self._forget()
      self.amount = amount
    else:
      # this frame's places of what is shown, by the old message
      if self.paint is not None:
        for held, alpha, off in zip(self.paint.marks, self.paint.shown, self.paint.off, strict=True):
          held.alpha, held.ox, held.oy = float(alpha), float(off[0]), float(off[1])
      old = self.pose.moved(before.speed, before.yaw_rate, message.eof - before.eof)
      self.pose = self.pose.moved((before.speed + message.speed) * 0.5, (before.yaw_rate + message.yaw_rate) * 0.5, message.eof - before.eof)
      dx, dy = self.pose.x - old.x, self.pose.y - old.y        # the same place looked this much nearer until now
      for held in self.marks.values():
        held.ox += dx
        held.oy += dy
      if self.posts is not None:
        self.posts.off += (dx, dy)
    shift = message.at - message.eof
    self.shift = shift if self.shift is None or abs(shift - self.shift) > 0.1 else self.shift + (shift - self.shift) * 0.1
    self.message = message
    gone, self.marks = self.marks, {}
    for mark in message.marks:
      held, last = Held(mark, self.pose), gone.pop(mark.id, None)
      if last is not None and last.kind == held.kind:
        held.alpha = last.alpha
        ox, oy = last.wx + last.ox - held.wx, last.wy + last.oy - held.wy
        if math.hypot(ox, oy) <= GLIDE_MAX_M:
          held.ox, held.oy = ox, oy
      self.marks[mark.id] = held
    for name, held in gone.items():
      held.told = 0.0
      if held.alpha > 0.02 and name not in self.marks:
        self.marks[name] = held
    self.paint = self._layer()
    self._posts(message)
    self._open(message)
    if message.lines:
      self._lines(message)

  def _posts(self, message: RoadMarksInput) -> None:
    old, new = self.posts, message.posts
    if old is None and not new:
      return
    row = {name: i for i, name in enumerate(old.ids)} if old is not None else {}
    now = {post.id: post for post in new}
    gone = [i for name, i in row.items() if name not in now and old.shown[i] > 0.02]
    ids = [*now, *(old.ids[i] for i in gone)]
    if not ids:
      self.posts = None
      return
    n = len(now)
    out = Posts(ids, np.zeros((len(ids), 2)), np.ones(len(ids)), np.zeros(len(ids), bool), np.zeros(len(ids)), np.zeros(len(ids)), np.zeros((len(ids), 2)))
    if now:
      out.world[:n] = self.pose.world(np.array([(post.x, post.y) for post in now.values()]))
    for i, post in enumerate(now.values()):
      out.height[i], out.striped[i], out.told[i] = post.height, post.striped, post.alpha
      before = row.get(post.id)
      if before is not None:
        out.shown[i], out.height[i] = old.shown[before], old.height[before] + 0.3 * (post.height - old.height[before])
        off = old.world[before] + old.off[before] - out.world[i]
        out.off[i] = off if math.hypot(*off) <= GLIDE_MAX_M else 0.0
    for i, before in enumerate(gone, n):
      out.world[i], out.off[i], out.height[i] = old.world[before], old.off[before], old.height[before]
      out.striped[i], out.shown[i] = old.striped[before], old.shown[before]
    self.posts = out

  def _layer(self) -> Layer | None:
    marks = list(self.marks.values())
    if not marks:
      return None
    pose = self.pose
    shapes = Shapes([m.xy if m.pose is pose else pose.seen(m.pose.world(m.xy)) for m in marks])      # cut up as we see it now
    shapes.points = pose.world(shapes.points)
    return Layer(shapes, marks, np.array([m.alpha for m in marks]), np.array([m.told for m in marks]), np.array([(m.ox, m.oy) for m in marks]))

  def _open(self, message: RoadMarksInput) -> None:
    old, self.gaps = self.gaps, []
    ends = np.array(message.open, float).reshape(-1)
    if message.center is not None and len(ends):
      x = message.center[:, 0]
      ends = np.interp(ends, x, stations(message.center)) + np.minimum(0.0, ends - x[0]) + np.maximum(0.0, ends - x[-1])
    for a, b in (ends + self.pose.travel).reshape(-1, 2).tolist():
      gap = min(old, key=lambda gap, a=a, b=b: abs(gap.a + gap.b - a - b), default=None)
      if gap is not None and abs(gap.a + gap.b - a - b) < 2.0 * OPEN_SAME_M:
        old.remove(gap)
        gap.told = a, b
      else:
        gap = Gap(a, b, (a, b))
      self.gaps.append(gap)
    for gap in old:
      gap.told = None
      self.gaps.append(gap)

  def _lines(self, message: RoadMarksInput) -> None:
    """The message's lines and the curve that they run beside. Over a line the car gets into another lane: the message then
    counts the places from there, and its curve is that lane's. On the screen the lines stay where they are."""
    new = message.center
    slide = np.zeros(len(new))
    if self.road > 0.0 and self.lines:
      old = self.pose.seen(self.center)
      old[:, 1] += self.slide
      at = np.clip(new[:, 0], old[0, 0], old[-1, 0])            # past the end of the old one as there
      slide = np.interp(at, old[:, 0], old[:, 1]) - np.interp(at, new[:, 0], new[:, 1])
      lanes = round(-float(np.interp(LANE_CHANGE_AT_M, new[:, 0], slide)) / message.lane_width)
      if lanes:
        slide += lanes * message.lane_width * np.hypot(1.0, np.gradient(new[:, 1], new[:, 0]))
        self.lines = {place - lanes: line for place, line in self.lines.items()}
        self.sides = [side - lanes for side in self.sides]
    else:
      self.lines, self.width = {}, message.lane_width
      self.sides = [float(min(line.place for line in message.lines)), float(max(line.place for line in message.lines))]
    self.center, self.slide = self.pose.world(new), slide
    first = not self.lines                 # then all of the road comes at once
    told = {line.place: line for line in message.lines}
    for place, line in self.lines.items():
      line.told = told.pop(place, None)
    for place, line in told.items():
      self.lines[place] = Line(line, float(first))

  def middle(self) -> np.ndarray:
    """n x 2: where the middle of our lane is seen now."""
    p = self.now.seen(self.center)
    p[:, 1] += self.slide
    return p

  def open_now(self) -> list[tuple[float, float, float]]:
    """[(from, to, how far it has opened)] along the road ahead."""
    way = self.now.travel
    return [(gap.a - way, gap.b - way, gap.opened * self.amount) for gap in self.gaps]

  def stop_line(self, center) -> tuple[float, float] | None:
    """(x, y) of the nearest stop line across our way. center: the way's lateral at a distance ahead."""
    best = None
    for held in self.paint.marks if self.paint is not None else ():
      if held.kind != "stopLine" or held.told <= 0.0:
        continue
      p = self.now.seen(held.pose.world(held.xy))
      x = float(p[:, 0].mean())
      middle = center(max(0.0, x))
      if SIGNAL_PASSED_M - 1.0 < x < SIGNAL_FAR_M and p[:, 1].min() < middle + 0.8 and p[:, 1].max() > middle - 0.8 and (best is None or x < best[0]):
        best = x, min(max(middle, float(p[:, 1].min())), float(p[:, 1].max()))
    return best

  def light(self, state, path, now: float, dt: float) -> SignalView | None:
    """The traffic light, with a message or without: the planner and the navigation tell of it. path: the way as it is drawn."""
    def center(x):
      return L2.lateral_at(path, x) or 0.0
    signal = getattr(state, "nav_signal", None)
    seconds = signal.remaining(now) if signal is not None else 0
    navigation = (signal.lamp, seconds) if seconds else None
    told = getattr(getattr(state, "navi_live", None), "traffic_light", None) if navigation else None
    metres = getattr(told, "distance_m", None)
    way = state.model_path
    speed = self.message.speed if self.message is not None else max(0.0, state.speed_kph) / 3.6
    return self.signal.update(now, dt, speed, state.road_signal, navigation, self.stop_line(center), way[-1].forward_m + BUMPER_M if way else None,
                              float(metres) if metres is not None and 0 < metres <= 150 else None, center)
