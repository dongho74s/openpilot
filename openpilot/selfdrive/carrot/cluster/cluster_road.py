"""The custom cluster's drawn road (ClusterHudDisplayMode 3): where everything stands and in which colours. No raylib here;
cluster_road_draw.py draws it.

Seen from high behind the car, in true perspective: the horizon a quarter down the panel, the car small near the bottom,
several lanes beside it, and next to nothing but the lines on a black road: the rest of this cluster is always dark. Places
are modelV2's, metres ahead of the camera in the car and to its right; the screen is the 1920 x 480 panel's.
"""
from __future__ import annotations

import math
from functools import lru_cache

import numpy as np

try:
  import cluster_layout2 as L2
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2

CENTER_X, HORIZON_Y = 960.0, 112.0
EYE_M = 7.0                    # the eye over the road
EGO_BEHIND_M = 13.2            # and behind our rear bumper: our picture is one from 28 degrees above
EGO_Y = 370.0                  # where our rear bumper stands on the panel
FOCAL = (EGO_Y - HORIZON_Y) * EGO_BEHIND_M / EYE_M
LANES_Y = 385.5                # the strip of lanes, between our car and the arrival pill (from 399)
REAR_M, FRONT_M = -3.2, 2.0    # our bumpers from the camera in the car
EYE_X = REAR_M - EGO_BEHIND_M
NEAR_M, FAR_M = -7.4, 130.0    # the road from under the panel's lower edge to where it is gone
LEFT, RIGHT = 604.0, 1316.0    # the middle of the panel, as ever
SIDE_FADE = 118.0
FADE_FROM_M = 26.0
FADE_STEPS = np.array((0.0, 0.2, 0.4, 0.6, 0.8, 1.0))
ROWS = 48

LINE_M = 0.11
LINE_MIN_PX = 1.15             # a far line does not get thinner, only fainter
DOUBLE_M = 0.30                # between the middles of a double line
DASH_M, DASH_PERIOD_M = 3.0, 8.0
PATH_HALF_M = 0.86
PATH_FROM_M = 1.2              # under our bonnet
PATH_MIN_M, PATH_MAX_M = 9.0, 95.0
FALLBACK_HALF_M = 5.4
EDGE_OUT_M = 0.42              # the road goes on a little past its last line
OPEN_SIDE_M = 3.0              # where its end is not known it is gone after this much more
CAR_SCALE, EGO_SCALE = 0.95, 0.92


ROAD, ROAD_ALPHA = (16, 17, 20), 0.55
EDGE, EDGE_ALPHA = (128, 114, 98), 0.42            # the road's edge: a blurred band
PAINT = {"white": (238, 232, 222), "yellow": (238, 172, 40), "blue": (70, 140, 255)}
LINE_ALPHA, MARK_ALPHA = 0.95, 0.944
MARK_UNDER = 0.32              # as much of a mark shows through the way that we are going to drive
EDGE_ACROSS, EDGE_LIGHT = np.array([-0.35, 0.05, 0.45, 0.8, 1.5]), np.array([0.0, 0.62, 1.0, 0.55, 0.0])
CAR, LEAD = (190, 179, 164), (232, 222, 208)       # matt clay
PATH, PATH_FAR, PATH_ALPHA = (20, 112, 255), (26, 104, 236), 0.96
SHADOW = 0.75
POST, POST_WHITE, POST_PLAIN = (226, 72, 36), (255, 252, 244), (142, 138, 132)


def project(x, y, up=0.0) -> np.ndarray:
  """Metres ahead, right and up -> ... x 2 on the panel."""
  z = np.maximum(np.asarray(x, float) - EYE_X, 1.0)
  out = np.empty((*np.broadcast_shapes(z.shape, np.shape(y), np.shape(up)), 2))
  out[..., 0] = CENTER_X + FOCAL * np.asarray(y, float) / z
  out[..., 1] = HORIZON_Y + FOCAL * (EYE_M - np.asarray(up, float)) / z
  return out


def metre(x):
  """How many pixels a metre is there."""
  return FOCAL / np.maximum(np.asarray(x, float) - EYE_X, 1.0)


def smooth(v, lo: float, hi: float):
  t = np.clip((np.asarray(v, float) - lo) / (hi - lo), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def side_fade(px):
  return smooth(np.minimum(np.asarray(px, float) - LEFT, RIGHT - np.asarray(px, float)), 0.0, SIDE_FADE)


def far_fade(x):
  """Bright near the car, softly gone towards the horizon."""
  t = np.clip((np.asarray(x, float) - FADE_FROM_M) / (FAR_M - FADE_FROM_M), 0.0, 1.0)
  return (1.0 - t) ** 1.7


def spaced(a: float, b: float, n: int) -> np.ndarray:
  """n distances, closer together where the panel shows more of the road, further apart where it shows less."""
  t = np.linspace(0.0, 1.0, n)
  za, zb = (a - EYE_X) ** -0.7, (b - EYE_X) ** -0.7
  return (za + (zb - za) * t) ** (-1.0 / 0.7) + EYE_X


GRID = spaced(NEAR_M, FAR_M, ROWS)
GRID_FADE = far_fade(GRID)


class Way:
  """A line along the road: its lateral at any distance, straight on after its end."""
  __slots__ = ("slope", "x", "y")

  def __init__(self, points) -> None:
    """points: the model's, or an n x 2 array"""
    if isinstance(points, np.ndarray):
      self.x, self.y = points[:, 0], points[:, 1]
    else:
      self.x = np.fromiter((p.forward_m for p in points), float, len(points))
      self.y = np.fromiter((p.lateral_m for p in points), float, len(points))
    near = max(0, len(points) - 5)
    span = self.x[-1] - self.x[near]
    self.slope = (self.y[-1] - self.y[near]) / span if span > 1.0 else 0.0

  def at(self, x) -> np.ndarray:
    x = np.asarray(x, float)
    return np.interp(x, self.x, self.y) + np.maximum(0.0, x - self.x[-1]) * self.slope

  def direction(self, x: float) -> float:
    return float(self.at(x + 4.0) - self.at(max(0.0, x - 4.0))) / (x + 4.0 - max(0.0, x - 4.0))


class Middle:
  """The middle of our lane as it is seen now, a point for every metre of the way (0 beside the camera), and the road's lines
  beside it: truly parallel, so that they keep their distance and what is level with something stays so in a bend."""
  __slots__ = ("bend", "head", "s", "x", "y")

  def __init__(self, p: np.ndarray) -> None:
    n = min(10, len(p) - 1)
    first, last = p[0] - p[1], p[-1] - p[-1 - n]
    p = np.concatenate([p[:1] + first / np.hypot(*first) * 25.0, p, p[-1:] + last / np.hypot(*last) * 90.0])     # straight on
    d = p[1:] - p[:-1]
    size = np.hypot(d[:, 0], d[:, 1])
    way = np.concatenate([[0.0], np.cumsum(size)])
    head = np.arctan2(d[:, 1], d[:, 0])
    self.s, self.x, self.y = way - np.interp(0.0, p[:, 0], way), p[:, 0], p[:, 1]
    self.head = np.concatenate([head[:1], (head[1:] + head[:-1]) * 0.5, head[-1:]])       # to the right
    self.bend = np.gradient(self.head, self.s)

  def beside(self, s: np.ndarray, off: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """x, y and how much is seen of the places off metres to the right of the way at s. Inside a bend that is tighter than
    that there is nothing."""
    head = np.interp(s, self.s, self.head)
    return (np.interp(s, self.s, self.x) - np.sin(head) * off, np.interp(s, self.s, self.y) + np.cos(head) * off,
            smooth(1.0 - np.interp(s, self.s, self.bend) * off, 0.05, 0.3))

  def side(self, off: float) -> np.ndarray:
    """The same as a lateral on GRID."""
    x, y, _seen = self.beside(GRID, np.float64(off))
    return np.interp(GRID, np.maximum.accumulate(x), y)


def road_sides(view, state) -> tuple[np.ndarray, np.ndarray, bool]:
  """The road's edges on GRID as the model has them, and whether they are seen (else it is a band around our way)."""
  if view.left_edge and view.right_edge:
    left, right = Way(view.left_edge).at(GRID), Way(view.right_edge).at(GRID)
    if (right - left).min() > 2.0:
      return left, right, True
  middle = view.path or state.model_path
  at = Way(middle).at(GRID) if len(middle) >= 2 else np.zeros(ROWS)
  return at - FALLBACK_HALF_M, at + FALLBACK_HALF_M, False


def rgba(color, alpha) -> np.ndarray:
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color
  out[..., 3] = np.clip(alpha, 0.0, 1.0) * 255.0
  return out


def band(ys: np.ndarray, color, alpha: np.ndarray, xs: np.ndarray = GRID) -> tuple[np.ndarray, np.ndarray]:
  """R x C places across the road (ys) and their alpha: points and colours, faded at the panel's sides."""
  points = project(xs[:, None], ys)
  return points, rgba(color, alpha * side_fade(points[..., 0]))


def surface(left: np.ndarray, right: np.ndarray, color, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """The ground between two lines, with a corner wherever the fade at the panel's sides bends: near the car the road is
  wider than what is shown of it."""
  a, b = project(GRID, left), project(GRID, right)
  steps = SIDE_FADE * FADE_STEPS
  cols = np.concatenate([LEFT + steps, RIGHT - steps[::-1]])[None]
  px = np.concatenate([a[:, :1], np.clip(cols, a[:, :1], b[:, :1]), b[:, :1]], axis=1)
  points = np.stack([px, np.broadcast_to(a[:, 1:], px.shape)], axis=-1)
  return points, rgba(color, alpha[:, None] * side_fade(px))


def along(a: np.ndarray, b: np.ndarray, n: int) -> np.ndarray:
  """len(a) x (n + 2): from a to b, evenly on the panel, with a soft end at either side."""
  a, b = a[:, None], b[:, None]
  t = np.linspace(0.0, 1.0, n)[None]
  za, zb = (a - EYE_X) ** -0.7, (b - EYE_X) ** -0.7
  k = 0.8 / (FOCAL * EYE_M)                                  # 0.8 px along the road
  return np.concatenate([a - k * (a - EYE_X) ** 2, (za + (zb - za) * t) ** (-1.0 / 0.7) + EYE_X, b + k * (b - EYE_X) ** 2], axis=1)


SOFT = np.array([0.0, 1.0, 1.0, 0.0])


def ribbon(x: np.ndarray, y: np.ndarray, color: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """Lines of paint through L x R places, each with its colour (L x 3) and alpha (L x R): L x R x 4 points and colours."""
  p, wide = project(x, y), metre(x)
  d = np.empty_like(p)
  d[:, 1:-1], d[:, 0], d[:, -1] = p[:, 2:] - p[:, :-2], p[:, 1] - p[:, 0], p[:, -1] - p[:, -2]
  lean = np.sqrt(1.0 + (d[..., 0] / np.where(np.abs(d[..., 1]) < 1e-3, 1e-3, d[..., 1])) ** 2)
  lean = np.minimum(lean, 8.0)
  # as wide as it is on the road, seen from its side; never thinner than a pixel or so
  half = np.maximum(LINE_M * wide, (LINE_MIN_PX + np.minimum(0.6, wide / 60.0)) * lean) * 0.5
  inner, outer = np.maximum(half - 0.25 * lean, 0.1), half + 0.75 * lean
  half_field = (RIGHT - LEFT) * 0.5
  gone = np.abs(p[..., 0] - CENTER_X) > half_field
  for step in (1, -1) if gone.any() else ():                 # a run that leaves the field ends right at its side
    i, k = np.nonzero(gone & ~np.roll(gone, -step, axis=1))
    i, k = i[(k + step >= 0) & (k + step < x.shape[1])], k[(k + step >= 0) & (k + step < x.shape[1])]
    last, way = p[i, k + step], p[i, k] - p[i, k + step]
    p[i, k] = last + way * ((CENTER_X + np.sign(p[i, k, 0] - CENTER_X) * half_field - last[:, 0]) / way[:, 0])[:, None]
  points = np.empty((*x.shape, 4, 2))
  points[..., 0] = p[..., 0, None] + np.stack([-outer, -inner, inner, outer], axis=-1)
  points[..., 1] = p[..., 1, None]
  colors = np.empty((*x.shape, 4, 4))
  colors[..., :3] = color[:, None, None]
  seen = alpha * far_fade(x) * 255.0
  seen[:, 0] = seen[:, -1] = 0.0
  colors[..., 3] = seen[..., None] * SOFT * side_fade(points[..., 0])
  return points, colors


def cut_up(runs: list[tuple[float, float, float]]) -> list[tuple[np.ndarray, np.ndarray]]:
  """Runs of paint (from, to, how much of it is seen) -> [(L x R distances, L)], the long ones and the short ones apart."""
  runs = np.array([(max(a, NEAR_M), min(b, FAR_M), seen) for a, b, seen in runs], float).reshape(-1, 3)
  length = runs[:, 1] - runs[:, 0]
  out = []
  for wanted, n in ((length > 24.0, 34), ((length <= 24.0) & (length > 4.0), 10), ((length <= 4.0) & (length > 0.15), 4)):
    if wanted.any():
      a, b, seen = runs[wanted].T
      out.append((along(a, b, n), seen))
  return out


def road_lines(middle: Middle, strands: list[tuple[float, bool, tuple, float]], solid: list, dashed: list) -> list[tuple[np.ndarray, np.ndarray]]:
  """All lines beside our lane's middle. strands: metres to its right, whether dashed, colour, alpha; solid and dashed: where
  there is paint on the ones and on the others (cut_up)."""
  out = []
  for dashes, runs in ((False, solid), (True, dashed)):
    mine = [strand for strand in strands if strand[1] == dashes and strand[3] > 0.004]
    if not mine:
      continue
    off, alpha = np.array([strand[0] for strand in mine])[:, None, None], np.array([strand[3] for strand in mine])[:, None, None]
    color = np.array([strand[2] for strand in mine], float)
    for s, seen in runs:
      x, y, there = middle.beside(s, off)
      size = (-1, s.shape[1])
      out.append(ribbon(x.reshape(size), y.reshape(size), np.repeat(color, len(s), axis=0), (there * alpha * seen[:, None]).reshape(size)))
  return out


def road_edges(middle: Middle, edges: list[tuple[float, float, float]]) -> tuple[np.ndarray, np.ndarray]:
  """The blurred bands just outside of the road's last lines: metres to the right of our middle, which side of it, alpha."""
  off, out, alpha = (np.array(v)[:, None, None] for v in zip(*edges, strict=True))
  x, y, seen = middle.beside(GRID[:, None], off + out * (EDGE_OUT_M + EDGE_ACROSS))
  points = project(x, y)
  return points, rgba(EDGE, alpha * EDGE_ALPHA * far_fade(x) * seen * EDGE_LIGHT * side_fade(points[..., 0]))


def dash_runs(travel: float) -> list[tuple[float, float]]:
  """The dashes of every dashed line, side by side: they only follow the way driven, wherever the real ones are."""
  first = math.floor((NEAR_M + travel - DASH_M) / DASH_PERIOD_M)
  last = math.ceil((FAR_M + travel) / DASH_PERIOD_M)
  return [(k * DASH_PERIOD_M - travel, k * DASH_PERIOD_M - travel + DASH_M, 1.0) for k in range(first, last)]


def path_strip(way: Way, end: float, opacity: float) -> tuple[np.ndarray, np.ndarray]:
  """The way we are going to drive: a band half a lane wide that dissolves at its end."""
  xs = spaced(PATH_FROM_M, end, 26)
  k = metre(xs)
  half = np.maximum(PATH_HALF_M, 2.2 / k)
  soft = 0.9 / k
  ys = way.at(xs)[:, None] + np.stack([-half - soft, -half, half, half + soft], axis=1)
  along = (xs - PATH_FROM_M) / (end - PATH_FROM_M)
  alpha = opacity * PATH_ALPHA * (1.0 - smooth(along, 0.62, 1.0)) * smooth(xs, PATH_FROM_M - 0.1, PATH_FROM_M + 1.0)
  points = project(xs[:, None], ys)
  colors = rgba(PATH, alpha[:, None] * np.array([0.0, 1.0, 1.0, 0.0]) * side_fade(points[..., 0]))
  colors[..., :3] += (np.array(PATH_FAR, float) - np.array(PATH, float)) * smooth(along, 0.1, 0.9)[:, None, None]
  return points, colors


# --- road users ------------------------------------------------------------------------------------------------------
def car_place(forward: float, lateral: float) -> float:
  """How far ahead of the camera a road user's near end is drawn. forward is measured from our front bumper by the radar; in
  the next lane, where layout 2 draws a car of the blind spots beside us at about 0, it goes on to beside our rear end."""
  straight = forward + FRONT_M
  beside = np.interp(forward, [-4.5, 0.5, 7.0], [REAR_M - 5.2, REAR_M, 7.0 + FRONT_M]) if forward < 7.0 else straight
  k = float(smooth(abs(lateral), 1.7, 2.6))
  return straight + (float(beside) - straight) * k


def car_direction(car, lines: list[Way]) -> tuple[float, float]:
  """(right, ahead) of where it drives, of length 1. cluster_layout2 gives its angle for its own squeezed scene, up to 30
  degrees; past that the road's line next to it says it."""
  if abs(car.heading_deg) < L2.HEADING_MAX_DEG - 0.1:
    right = -math.tan(math.radians(car.heading_deg)) * L2.Z_SCALE
    if car.oncoming:
      right = -right
  elif lines:
    near = min(lines, key=lambda way: abs(float(way.at(car.forward_m)) - car.lateral_m))
    right = near.direction(car.forward_m) * (-1.0 if car.oncoming else 1.0)
  else:
    right = 0.0
  ahead = -1.0 if car.oncoming else 1.0
  size = math.hypot(right, ahead)
  return right / size, ahead / size


def model_matrix(x: float, y: float, right: float, ahead: float, scale: float, back: float = 0.0) -> tuple[float, ...]:
  """Row by row, a clay model's (right, up, ahead) to the panel, as a projection: what comes out is divided by its distance.
  back: the model's origin is this far ahead of where it is put (a car that comes towards us is put by its front)."""
  # its place: across = y + mz * right + mx * ahead, along = x + mz * ahead - mx * right
  s = scale
  z = (-right * s, 0.0, ahead * s, x - EYE_X - back * s * ahead)
  across = (ahead * s, 0.0, right * s, y - back * s * right)
  up = (0.0, s, 0.0, 0.0)
  px = tuple(CENTER_X * z[i] + FOCAL * across[i] for i in range(4))
  py = tuple(HORIZON_Y * z[i] + FOCAL * ((EYE_M if i == 3 else 0.0) - up[i]) for i in range(4))
  return (*px, *py, *(-0.5 * v for v in z), *z)


def shadow_rings(cars: list, strength: float, color=(0, 0, 0), grow: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
  """Soft shadows (or light) on the road under road users, each (x and y of its middle, right, ahead, half its width, half its
  length, alpha)."""
  a = np.linspace(0.0, 2.0 * math.pi, 25)
  c, s = np.cos(a), np.sin(a)
  unit = np.stack([np.sign(c) * np.abs(c) ** 0.55, np.sign(s) * np.abs(s) ** 0.55], axis=1)     # a rounded box
  ring = np.array([0.0, 0.72, 0.9, 1.08, 1.3])
  level = np.array([1.0, 1.0, 0.62, 0.22, 0.0]) if grow <= 1.0 else np.array([1.0, 0.72, 0.42, 0.16, 0.0])
  v = np.array(cars, float)
  across = v[:, None, None, 4] * unit[None, None, :, 0] * ring[None, :, None] * grow
  along = v[:, None, None, 5] * unit[None, None, :, 1] * ring[None, :, None] * (1.0 + (grow - 1.0) * 0.5)
  right, ahead = v[:, None, None, 2], v[:, None, None, 3]
  y = v[:, None, None, 1] + along * right + across * ahead
  x = v[:, None, None, 0] + along * ahead - across * right
  points = project(np.maximum(x, EYE_X + 4.0), y)
  alpha = strength * v[:, None, None, 6] * level[None, :, None] * np.ones(points.shape[:-1])
  return points, rgba(color, alpha * side_fade(points[..., 0]))


@lru_cache(maxsize=4)
def foot_blob() -> tuple[np.ndarray, np.ndarray]:
  """A post's shadow around its foot: triangles in metres (ahead, right) and how dark each corner is."""
  a = np.linspace(0.0, 2.0 * math.pi, 9)
  rim = np.stack([np.sin(a), np.cos(a)], axis=1)
  tri = np.stack([np.zeros((8, 2)), rim[:-1] * (0.42, 0.24), rim[1:] * (0.42, 0.24)], axis=1).reshape(-1, 2)
  return tri + (0.0, 0.05), np.tile([1.0, 0.0, 0.0], 8)


def post_shadows(place: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  tri, dark = foot_blob()
  at = place[:, None] + tri
  return project(at[..., 0], at[..., 1]).reshape(-1, 2), rgba((0, 0, 0), alpha[:, None] * dark * SHADOW).reshape(-1, 4)


@lru_cache(maxsize=4)
def beams(lamps: int) -> tuple[np.ndarray, np.ndarray]:
  """The light in front of our headlamps."""
  reach, strength = (22.0, 0.60) if lamps < 3 else (36.0, 0.72)
  t = np.linspace(0.0, 1.0, 9) ** 1.4
  r = 0.15 + reach * t
  angle = np.radians(np.array([-16.0, -9.0, -2.0, 6.0, 13.0, 20.0]))
  level = np.array([0.0, 0.42, 0.85, 1.0, 0.5, 0.0])
  side = np.array([-1.0, 1.0])[:, None, None]
  x = FRONT_M - 0.7 + r[None, :, None] * np.cos(angle)
  y = side * (0.66 + r[None, :, None] * np.sin(angle) + 0.12 * level)
  points = project(x + np.zeros_like(y), y)
  alpha = strength * ((1.0 - t) ** 2.6)[None, :, None] * level
  return points, rgba((255, 247, 232), alpha * np.ones(points.shape[:-1]))


# --- posts -----------------------------------------------------------------------------------------------------------
POST_M = 0.10
# up a post, 0 its foot, 1 its top: the bands' edges lie on two rows of the same place, one of each colour
POST_ROWS = np.array([0.0, 0.40, 0.40, 0.55, 0.55, 0.68, 0.68, 0.83, 0.83, 0.97, 1.0])
POST_BANDS = np.array([0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 0], bool)
POST_ACROSS = np.array([-1.0, -1.0, -0.1, 1.0, 1.0])     # the outer two are its soft sides
POST_LIGHT = np.array([0.78, 0.78, 1.12, 0.60, 0.60])


def post_order(marks) -> tuple[np.ndarray, np.ndarray]:
  """(n x 2 places ahead and to the right, how much of each is seen)"""
  posts = marks.posts
  place = marks.now.seen(posts.world + posts.off)
  px = project(place[:, 0], place[:, 1])[:, 0]
  alpha = marks.amount * posts.shown * side_fade(px) * far_fade(place[:, 0]) ** 0.6 * (place[:, 0] > NEAR_M)
  return place, alpha


def post_shapes(place: np.ndarray, height: np.ndarray, striped: np.ndarray, alpha: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
  """n x R x C: round posts, lit from the left, with soft sides."""
  k = metre(place[:, 0])
  half = np.maximum(POST_M * k, 2.0) * 0.5
  foot = project(place[:, 0], place[:, 1])
  top = project(place[:, 0], place[:, 1], height)
  n = len(place)
  points = np.empty((n, len(POST_ROWS), len(POST_ACROSS), 2))
  off = half[:, None] * POST_ACROSS
  off[:, 0] -= 0.7
  off[:, -1] += 0.7
  narrow = np.where(POST_ROWS == 1.0, 0.55, 1.0)                 # a rounded top
  points[..., 0] = foot[:, None, None, 0] + off[:, None, :] * narrow[None, :, None]
  points[..., 1] = foot[:, None, None, 1] + ((top - foot)[:, 1, None] * POST_ROWS)[..., None]
  body = np.where(striped[:, None], np.array([POST]), np.array([POST_PLAIN])).astype(float)
  white = np.array(POST_WHITE, float)
  rows = np.where((POST_BANDS[None] & striped[:, None])[..., None], white, body[:, None])
  colors = np.empty((*points.shape[:-1], 4))
  colors[..., :3] = np.minimum(255.0, rows[:, :, None] * POST_LIGHT[:, None])
  colors[..., 3] = alpha[:, None, None] * 255.0
  colors[:, :, [0, -1], 3] = 0.0
  return points, colors


# --- small boxes -----------------------------------------------------------------------------------------------------
@lru_cache(maxsize=128)
def rounded(w: float, h: float, r: float) -> tuple[np.ndarray, np.ndarray]:
  """The triangles of a box with round corners around 0, 0, and the alpha of their corners: its edge is soft."""
  r = min(r, w * 0.5, h * 0.5)
  a = np.radians(np.arange(0.0, 90.1, 22.5))
  turn = np.concatenate([a + k * math.pi / 2.0 for k in range(4)])
  way = np.stack([np.cos(turn), np.sin(turn)], axis=1)
  corner = np.repeat(np.array([[1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0], [1.0, -1.0]]), len(a), axis=0) * (w * 0.5 - r, h * 0.5 - r)
  n = len(turn)
  inside, outside = corner + way * max(0.0, r - 0.5), corner + way * (r + 0.5)
  points = np.concatenate([np.zeros((1, 2)), inside, outside])
  k, after = np.arange(n), (np.arange(n) + 1) % n
  tri = np.concatenate([np.stack([np.zeros(n, int), 1 + k, 1 + after], axis=1).reshape(-1),
                        np.stack([1 + k, 1 + after, 1 + n + after, 1 + k, 1 + n + after, 1 + n + k], axis=1).reshape(-1)])
  return points[tri], (tri <= n).astype(float)


def box(cx: float, cy: float, w: float, h: float, r: float, color, alpha: float) -> tuple[np.ndarray, np.ndarray]:
  points, soft = rounded(round(w, 1), round(h, 1), round(r, 1))
  return points + (cx, cy), rgba(color, soft * alpha)


# --- the traffic light -----------------------------------------------------------------------------------------------
SIGNAL_UP_M = 5.2
SIGNAL_W_M, SIGNAL_MIN_PX, SIGNAL_MAX_PX = 2.9, 54.0, 80.0
LAMPS = ((255, 58, 48), (255, 190, 40), (44, 226, 118))


def signal_box(x: float, y: float, top: float, aside: float) -> tuple[float, float, float]:
  """(middle x, middle y, width) of the light on the panel. top: what the turn pill leaves; aside: half the width of what
  hangs under the pill, which the light stands clear of."""
  width = float(np.clip(SIGNAL_W_M * float(metre(x)), SIGNAL_MIN_PX, SIGNAL_MAX_PX))
  px, py = project(x, y, SIGNAL_UP_M)
  if aside > 0.0:
    px = max(float(px), CENTER_X + aside + width * 0.5 + 12.0)
  return float(np.clip(px, LEFT + 70.0, RIGHT - 70.0)), max(float(py), top + width * 0.2), width
