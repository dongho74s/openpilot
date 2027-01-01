"""The small leaning road map of layout 3 (ClusterHudDisplayMode 10): its feed on the comma and its drawing.

From Hyuk's cluster_ar_draw / hud_map (carrotpilot b843d3c64..7c88b4027), where the comma sends the tiles to a Jetson that
draws them over the camera's picture. Here one process does both: RoadFeed reads the tiles around the car from the local
road file (navigation/local_roads.py), the position and the phone's route, in a thread; the renderer draws what it holds.
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np
import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_map as MAP
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_map as MAP

MAX_VERTICES = 30000
ROUTE_STALE_S = 7.0      # the way on comes every 2 s (cluster_map_feed.py)
FADE_S = 0.5
REDRAW_S = 0.09          # the roads are laid out anew so often, not at every frame: it is the comma's processor that does it
MAP_CX, MAP_CY = 1650.0, 340.0     # the car on the map
MAP_EYE_M = 170.0                  # the map is seen from this far behind the car
MAP_ROAD = (206, 216, 232)
# On this panel in daylight cluster_map's roads were too faint and thin (seen in the car 2026-12-27): times, plus
ROAD_LIGHT, ROAD_WIDTH = (1.1, 0.19), (1.25, 0.7)
MAP_ROUTE = MAP.ROUTE_COLOR
NO_ROUTE = np.empty((0, 2))


def smoothstep(x):
  x = np.clip(x, 0.0, 1.0)
  return x * x * (3.0 - 2.0 * x)


def rgba(color, alpha) -> np.ndarray:
  """alpha of any shape -> ... x 4, 0-255."""
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color[:3]
  out[..., 3] = np.clip(alpha, 0.0, 1.0) * 255.0
  return out


class Canvas:
  """Collects coloured surfaces and hands them to the GPU at once: thousands of single rlgl calls from Python would take
  longer than the frame."""

  def __init__(self) -> None:
    self.points: list[np.ndarray] = []
    self.colors: list[np.ndarray] = []
    self.mesh = None
    self.material = None
    self.held_points = 0

  def grid(self, points: np.ndarray, colors: np.ndarray) -> None:
    """R x C points and their colours, a surface between neighbours."""
    r, c = points.shape[:2]
    if r < 2 or c < 2 or colors[..., 3].max() < 0.5:
      return
    p00, p01, p10, p11 = points[:-1, :-1], points[:-1, 1:], points[1:, :-1], points[1:, 1:]
    c00, c01, c10, c11 = colors[:-1, :-1], colors[:-1, 1:], colors[1:, :-1], colors[1:, 1:]
    seen = np.maximum(np.maximum(c00[..., 3], c01[..., 3]), np.maximum(c10[..., 3], c11[..., 3])) >= 0.5
    self.points.append(np.stack([p00, p01, p11, p00, p11, p10], axis=2)[seen].reshape(-1, 2))
    self.colors.append(np.stack([c00, c01, c11, c00, c11, c10], axis=2)[seen].reshape(-1, 4))

  def strips(self, points: np.ndarray, colors: np.ndarray, first: np.ndarray) -> None:
    """Many lines at once: R x C points as in grid, with a surface only from the rows in first to the next one."""
    a, b = points[first], points[first + 1]
    p, q = colors[first], colors[first + 1]
    seen = np.maximum(np.maximum(p[:, :-1, 3], p[:, 1:, 3]), np.maximum(q[:, :-1, 3], q[:, 1:, 3])) >= 0.5
    self.points.append(np.stack([a[:, :-1], a[:, 1:], b[:, 1:], a[:, :-1], b[:, 1:], b[:, :-1]], axis=2)[seen].reshape(-1, 2))
    self.colors.append(np.stack([p[:, :-1], p[:, 1:], q[:, 1:], p[:, :-1], q[:, 1:], q[:, :-1]], axis=2)[seen].reshape(-1, 4))

  def stroke(self, points: np.ndarray, width, colors: np.ndarray, glow=0.0, glow_alpha: float = 0.38, feather: float = 1.0) -> None:
    """A line of its own width at each point, with soft edges and, if asked, light around it."""
    n = len(points)
    if n < 2:
      return
    d = np.gradient(points, axis=0)
    size = np.hypot(d[:, 0], d[:, 1])
    normal = np.stack([-d[:, 1], d[:, 0]], axis=1) / np.maximum(size, 1e-6)[:, None]
    half, glow = np.broadcast_to(np.asarray(width, float) * 0.5, n), np.broadcast_to(np.asarray(glow, float), n)
    steps = [(-half - feather - glow, 0.0), (-half - feather, glow_alpha if glow.any() else 0.0), (-half, 1.0),
             (half, 1.0), (half + feather, glow_alpha if glow.any() else 0.0), (half + feather + glow, 0.0)]
    if not glow.any():
      steps = steps[1:-1]
    p = np.stack([points + normal * off[:, None] for off, _ in steps], axis=1)
    c = np.repeat(colors[:, None, :], len(steps), axis=1).astype(float)
    c[..., 3] *= np.array([a for _, a in steps])
    self.grid(p, c)

  def draw(self, alpha: float = 1.0) -> None:
    if not self.points:
      return
    points, colors = np.concatenate(self.points), np.concatenate(self.colors)
    self.points, self.colors = [], []
    self.held_points = len(points)
    colors[:, 3] *= alpha
    if self.mesh is None:
      self._make()
    rl.rl_draw_render_batch_active()      # what was drawn before stays below
    for first in range(0, len(points), MAX_VERTICES):
      self._draw(points[first:first + MAX_VERTICES], colors[first:first + MAX_VERTICES].astype(np.uint8))

  def again(self) -> bool:
    """What draw() handed over last, once more. False: that was nothing, or more than the mesh holds at once."""
    if self.mesh is None or not 0 < self.held_points <= MAX_VERTICES:
      return False
    rl.rl_draw_render_batch_active()
    self._show()
    return True

  def _draw(self, points: np.ndarray, paint: np.ndarray) -> None:
    n = len(points)
    xyz = np.zeros((n, 3), np.float32)
    xyz[:, :2] = points
    ffi = rl.ffi
    rl.update_mesh_buffer(self.mesh, 0, ffi.cast("void *", xyz.ctypes.data), xyz.nbytes, 0)
    rl.update_mesh_buffer(self.mesh, 3, ffi.cast("void *", paint.ctypes.data), paint.nbytes, 0)
    self.mesh.vertexCount, self.mesh.triangleCount = n, n // 3
    self._show()

  def _show(self) -> None:
    rl.rl_disable_backface_culling()
    try:
      rl.draw_mesh(self.mesh, self.material, rl.matrix_identity())
    finally:
      rl.rl_enable_backface_culling()

  def _make(self) -> None:
    mesh = rl.Mesh()
    mesh.vertexCount, mesh.triangleCount = MAX_VERTICES, MAX_VERTICES // 3
    ffi = rl.ffi
    mesh.vertices = ffi.cast("float *", rl.mem_alloc(MAX_VERTICES * 12))
    mesh.colors = ffi.cast("unsigned char *", rl.mem_alloc(MAX_VERTICES * 4))
    held = ffi.new("Mesh *", mesh)
    rl.upload_mesh(held, True)
    self.mesh, self.material = held[0], rl.load_material_default()
    self._held = held

  def close(self) -> None:
    if self.mesh is not None:
      rl.unload_mesh(self.mesh)
      rl.unload_material(self.material)
      self.mesh = self.material = None


def on_map(ahead: np.ndarray, right: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Panel points of places on the leaning map, how large things are there (1 at the car) and how much of them is seen."""
  size = MAP_EYE_M / np.maximum(MAP_EYE_M + ahead, 20.0)
  x, y = MAP_CX + right * size * 1.35, MAP_CY - (1.0 - size) * 345.0
  seen = ((1.0 - smoothstep((ahead - 230.0) / 260.0)) * smoothstep((y - 78.0) / 40.0) * smoothstep((ahead + 34.0) / 30.0)
          * (1.0 - smoothstep((np.abs(x - MAP_CX) - 130.0) / 115.0)))
  return np.stack([x, y], axis=1), size, seen


def map_roads(c: Canvas, car: MAP.CarOnMap, roads: MAP.Roads) -> None:
  if not len(roads.first):
    return
  ahead, right = car.flat(roads.places)
  near = (ahead > -40.0) & (ahead < 495.0) & (np.abs(right) < 640.0)
  first = roads.first[near[roads.first] | near[roads.first + 1]]
  if not len(first):
    return
  used = np.union1d(first, first + 1)
  place = np.zeros(len(near), int)
  place[used] = np.arange(len(used))
  first = place[first]
  ahead, right = ahead[used], right[used]
  points, size, seen = on_map(ahead, right)
  # the road's own right-hand side as it looks there, a metre of it
  s, k = math.sin(car.heading), math.cos(car.heading)
  nx, ny = roads.normals[used].T
  side = on_map(ahead + nx * s - ny * k, right + nx * k + ny * s)[0] - points
  side /= np.maximum(np.hypot(side[:, 0], side[:, 1]), 1e-6)[:, None]
  half = (roads.widths[used] * ROAD_WIDTH[0] + ROAD_WIDTH[1]) * np.clip(size * 1.25, 0.35, 2.0) * 0.5
  across = np.stack([-half - 1.0, -half, half, half + 1.0], axis=1)
  grid = points[:, None, :] + side[:, None, :] * across[:, :, None]
  light = np.minimum(roads.lights[used] * ROAD_LIGHT[0] + ROAD_LIGHT[1], 1.0)[:, None]
  color = np.asarray(L3.BG[:3], float) + (np.asarray(MAP_ROAD, float) - L3.BG[:3]) * light   # mixed here, not by the GPU: no knots at the crossings
  paint = np.empty((len(used), 4, 4))
  paint[:, :, :3], paint[:, :, 3] = color[:, None, :], 255.0 * seen[:, None] * np.array([0.0, 1.0, 1.0, 0.0])
  c.strips(grid, paint, first)


def map_route(c: Canvas, line: np.ndarray | None) -> None:
  if line is None:
    return
  points, size, seen = on_map(line[:, 0], line[:, 1])
  if (last := int(np.count_nonzero(np.cumsum(seen <= 0.0) == 0))) >= 2:
    size = np.clip(size, 0.3, 2.0)[:last]
    c.stroke(points[:last], 13.0 * size, rgba(MAP_ROUTE, seen[:last]), glow=9.0 * size, glow_alpha=0.28)


def map_car(c: Canvas) -> None:
  tip, right, notch, left = np.array([[0.0, -15.0], [11.0, 12.0], [0.0, 6.0], [-11.0, 12.0]]) * 1.35 * (1.0, 0.72) + (MAP_CX, MAP_CY)
  c.grid(np.array([[tip, right], [left, notch]]), np.full((2, 2, 4), 255.0))
  for a, b in ((tip, right), (right, notch), (notch, left), (left, tip)):     # its soft edge
    way = (b - a) / np.hypot(*(b - a))
    out = np.array([way[1], -way[0]]) * 1.2
    c.grid(np.array([[a, b], [a + out, b + out]]), np.array([[[255.0] * 4] * 2, [[255.0, 255.0, 255.0, 0.0]] * 2]))


class RoadFeed:
  """The map's data, read in a thread of its own: the panel's frames must not wait for the file or a long route."""

  def __init__(self, start: bool = True) -> None:
    self.map = MAP.RoadMap()
    self.speed = self.yaw_rate = 0.0     # m/s; rad/s to the right
    self.no_file = False
    self.stopped = threading.Event()
    self.thread = threading.Thread(target=self._run, name="cluster-road-map", daemon=True)
    if start:
      self.thread.start()

  def _run(self) -> None:
    said = None
    try:
      from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS
      self.no_file = not KOREA_ROADS.is_file()
      from openpilot.cereal import messaging
      from openpilot.selfdrive.carrot.cluster.cluster_map_feed import SERVICES, MapSource
      sm = messaging.SubMaster([*SERVICES, "carState", "cameraOdometry"])
      source = MapSource(start=False)
    except Exception as exc:
      print(f"Road map unavailable: {exc!r}", flush=True)
      return
    try:
      while not self.stopped.wait(0.1):
        try:
          sm.update(0)
          self.step(sm, source, time.monotonic())
        except Exception as exc:   # the map is an extra: the cluster goes on without it
          if str(exc) != said:
            said = str(exc)
            print(f"Road map: {exc!r}", flush=True)
    finally:
      source._shut()

  def step(self, sm, source, now: float) -> None:
    from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS
    from openpilot.selfdrive.carrot.cluster.cluster_map_feed import read
    self.no_file = not KOREA_ROADS.is_file()
    self.speed = float(sm["carState"].vEgo) if sm.valid["carState"] else 0.0
    turning = sm["cameraOdometry"].rot
    self.yaw_rate = float(turning[2]) if sm.valid["cameraOdometry"] and len(turning) == 3 else 0.0
    source.step(sm, now)
    while (raw := source.take()) is not None:
      read(raw, self.map, now)

  def close(self) -> None:
    self.stopped.set()
    if self.thread.is_alive():
      self.thread.join(timeout=0.3)


class RoadMapView:
  """What the renderer keeps between frames."""

  def __init__(self, feed) -> None:
    self.feed, self.canvas, self.mark, self.car = feed, Canvas(), Canvas(), MAP.CarOnMap()
    self.route = MAP.SteadyRoute()
    self.shown, self.last = 0.0, None
    self.laid = (-1.0, 0.0)     # when the roads were laid out, and how much of them showed

  def update(self, now: float) -> float:
    """How much of the map shows, 0-1. It does whenever the car's place on it is known, guiding or not."""
    dt = min(0.5, max(0.0, now - self.last)) if self.last is not None else 0.0
    self.last = now
    feed = self.feed
    there = self.car.update(feed.map.at, now, now, feed.speed, feed.yaw_rate) and feed.map.known(self.car.place)
    self.shown = min(1.0, self.shown + dt / FADE_S) if there else max(0.0, self.shown - dt / FADE_S)
    return float(smoothstep(self.shown))

  def draw(self, radial, now: float, alpha: float) -> None:
    """radial: the renderer's _l3_radial."""
    if self.car.place is None:
      return
    if now - self.laid[0] >= REDRAW_S or alpha != self.laid[1] or not self.canvas.again():
      map_roads(self.canvas, self.car, self.feed.map.roads)
      if now - self.feed.map.route_at < ROUTE_STALE_S:
        map_route(self.canvas, self.route(self.car, self.feed.map.route, now))
      self.canvas.draw(alpha)
      self.laid = (now, alpha)
    radial(MAP_CX, MAP_CY, 40.0, 29.0, [(0.0, (*MAP_ROUTE, 120)), (1.0, (*MAP_ROUTE, 0))], 0.0, 360.0, alpha)
    map_car(self.mark)
    self.mark.draw(alpha)

  def close(self) -> None:
    self.feed.close()
    self.canvas.close()
    self.mark.close()
