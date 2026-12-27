"""ClusterHudDisplayMode 10 with ClusterHudCameraViewMode 2-4: layout 3 over the comma's camera picture, with cluster_ar's road drawn in it.

A mixin of the renderer beside cluster_layout3_draw. The picture and all that is drawn on the road take the place of
layout 3's scene, its side lights for the blind spots and its lane-change curtain; the rest stays as it is there. From Hyuk's mode 4 (carrotpilot 582158848), which runs on a Jetson;
here the comma draws its own camera's picture, and the map is cluster_map_draw's.
"""
from __future__ import annotations

from dataclasses import replace
from functools import lru_cache
import math
import re
import time

import numpy as np
import pyray as rl

try:
  import cluster_ar as AR
  import cluster_layout2 as L2
  import cluster_layout3 as L3
  from cluster_config import cluster_camera_view_is_road_camera
  from cluster_ar import S, X, ArRoad, smoothstep
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_ar as AR
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster.cluster_config import cluster_camera_view_is_road_camera
  from openpilot.selfdrive.carrot.cluster.cluster_ar import S, X, ArRoad, smoothstep

W, H = L3.DESIGN_W, L3.PANEL_H
GREEN, ICE = (48, 209, 140), (190, 215, 240)
AMBER, ORANGE, RED, WHITE = (255, 166, 38), (255, 150, 30), (255, 64, 58), (255, 255, 255)
HORIZON_Y = 176.0        # where the road's vanishing point stands on the panel
MAX_VERTICES = 30000
FADE_S = 0.5             # the picture coming over the drawn scene, and going
FADE_STALE_S = 0.2       # and going because it stands still
GROUND = 1650.0, 290.0   # the dark ground of the map and the music
TURN_FROM_M = 120.0      # the arrows at a turn

PICTURE_VERTEX = """
attribute vec3 vertexPosition;
attribute vec2 vertexTexCoord;
attribute vec4 vertexColor;
varying vec2 fragTexCoord;
varying vec4 fragColor;
uniform mat4 mvp;
void main() {
    fragTexCoord = vertexTexCoord;
    fragColor = vertexColor;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
"""
# BT.601, limited range, as the comma's encoder writes it. At night the dark parts are raised.
PICTURE_FRAGMENT = """
#ifdef GL_ES
precision mediump float;
#endif
varying vec2 fragTexCoord;
varying vec4 fragColor;
uniform sampler2D texture0;
uniform sampler2D texture1;
uniform sampler2D texture2;
uniform vec2 night;
void main() {
    float y = 1.164383 * (texture2D(texture0, fragTexCoord).r - 0.062745);
    float u = texture2D(texture1, fragTexCoord).r - 0.501961;
    float v = texture2D(texture2, fragTexCoord).r - 0.501961;
    vec3 rgb = clamp(vec3(y + 1.596027 * v, y - 0.391762 * u - 0.812968 * v, y + 2.017232 * u), 0.0, 1.0);
    rgb = clamp((pow(rgb, vec3(night.x)) - 0.02) * night.y, 0.0, 1.0);
    gl_FragColor = vec4(rgb * 0.94, fragColor.a);
}
"""


def desktop_core_glsl(source: str, *, vertex: bool) -> str:
  """A GLSL ES 1.00 shader rewritten for a desktop core profile, which has no attribute/varying/gl_FragColor."""
  source = re.sub(r"\battribute\b", "in", source)
  source = re.sub(r"\bvarying\b", "out" if vertex else "in", source)
  source = re.sub(r"\btexture2D\b", "texture", source)
  source = re.sub(r"\bgl_FragColor\b", "finalColor", source)
  return "#version 330\n" + ("" if vertex else "out vec4 finalColor;\n") + source


def mix(a, b, t: float) -> tuple[int, int, int]:
  t = max(0.0, min(1.0, t))
  return tuple(int(p + (q - p) * t) for p, q in zip(a[:3], b[:3], strict=True))


def rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
  cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
  return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                   [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                   [-sp, sr * cp, cr * cp]])


class View:
  """From the road to the panel through the camera, which fills the panel's whole width."""

  def __init__(self, rpy, focal: float, width: int, height: int, lift: float = 0.0) -> None:
    view = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]])
    self.m = np.array([[focal, 0.0, width / 2], [0.0, focal, height / 2], [0.0, 0.0, 1.0]]) @ view @ rotation(*rpy)
    self.rows = self.m.tolist()
    ahead = self.m @ np.array([1.0, 0.0, 0.0])
    self.u0, self.v0 = float(ahead[0] / ahead[2]), float(ahead[1] / ahead[2])
    slack = height * 0.05          # for Steady
    self.k = max(W * 0.5 / max(1.0, min(self.u0, width - self.u0)), HORIZON_Y / max(1.0, self.v0 - slack),
                 (H - HORIZON_Y) / max(1.0, height - self.v0 - slack)) * 1.003
    self.focal, self.size, self.lift = focal, (width, height), lift

  def picture(self) -> tuple[float, float, float, float]:
    """Where the whole picture lies on the panel. lift takes the car's nodding out of it."""
    return (W * 0.5 - self.u0 * self.k, HORIZON_Y - (self.v0 + self.lift) * self.k, self.size[0] * self.k, self.size[1] * self.k)

  def points(self, x, y, z) -> np.ndarray:
    """... x 2 panel coordinates; x is at least a few metres ahead."""
    x, y, z = np.asarray(x, float), np.asarray(y, float), np.asarray(z, float)
    across, down, deep = (a * x + b * y + c * z for a, b, c in self.rows)
    deep = np.maximum(deep, 0.5)
    out = np.empty((*deep.shape, 2))
    out[..., 0], out[..., 1] = W * 0.5 + (across / deep - self.u0) * self.k, HORIZON_Y + (down / deep - self.v0) * self.k
    return out

  def metre(self, x):
    """How many panel pixels a metre is, x metres ahead."""
    return self.focal * self.k / np.maximum(np.asarray(x, float), 1.0)


def rgba(color, alpha) -> np.ndarray:
  """alpha of any shape -> ... x 4, 0-255."""
  alpha = np.asarray(alpha, float)
  out = np.empty((*alpha.shape, 4))
  out[..., :3] = color[:3]
  out[..., 3] = np.clip(alpha, 0.0, 1.0) * 255.0
  return out


@lru_cache(maxsize=256)
def corners(rows: int, cols: int, count: int = 1) -> np.ndarray:
  """The two triangles of every field of a grid of points, or of several grids one after the other."""
  at = np.arange(count * rows * cols).reshape(count, rows, cols)
  p00, p01, p10, p11 = at[:, :-1, :-1], at[:, :-1, 1:], at[:, 1:, :-1], at[:, 1:, 1:]
  return np.stack([p00, p01, p11, p00, p11, p10], axis=-1).reshape(-1)


class Canvas:
  """Collects coloured surfaces and hands them to the GPU at once: thousands of single rlgl calls from Python would take
  longer than the frame."""

  def __init__(self) -> None:
    self.points: list[np.ndarray] = []
    self.colors: list[np.ndarray] = []
    self.alpha = 1.0
    self.mesh = None
    self.material = None

  def at(self, alpha: float) -> None:
    """How much is seen of what comes from now on."""
    if alpha != self.alpha:
      self.draw()
      self.alpha = alpha

  def add(self, triangles: tuple[np.ndarray, np.ndarray]) -> None:
    self.points.append(triangles[0])
    self.colors.append(triangles[1])

  def grid(self, points: np.ndarray, colors: np.ndarray) -> None:
    """(L x) R x C points and their colours, a surface between neighbours."""
    *count, r, c = points.shape[:-1]
    if r < 2 or c < 2 or colors[..., 3].max() < 0.5:
      return
    index = corners(r, c, math.prod(count))
    self.points.append(points.reshape(-1, 2)[index])
    self.colors.append(colors.reshape(-1, 4)[index])

  def strips(self, points: np.ndarray, colors: np.ndarray, first: np.ndarray) -> None:
    """Many lines at once: R x C points as in grid, with a surface only from the rows in first to the next one."""
    seen = colors[..., 3].max(axis=1) >= 0.5
    first = first[seen[first] | seen[first + 1]]
    c = points.shape[1]
    index = (first[:, None] * c + corners(2, c)).reshape(-1)
    self.points.append(points.reshape(-1, 2)[index])
    self.colors.append(colors.reshape(-1, 4)[index])

  def stroke(self, points: np.ndarray, width, colors: np.ndarray, glow=0.0, glow_alpha=0.38, feather: float = 1.0) -> None:
    """A line (or L x n x 2: several) of its own width at each point, with soft edges and, if asked, light around it.
    glow_alpha: one, or L of them."""
    n = points.shape[-2]
    if n < 2:
      return
    d = np.empty_like(points)
    d[..., 1:-1, :] = points[..., 2:, :] - points[..., :-2, :]
    d[..., 0, :], d[..., -1, :] = points[..., 1, :] - points[..., 0, :], points[..., -1, :] - points[..., -2, :]
    size = np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-6)
    half, glow = np.asarray(width, float) * 0.5, np.asarray(glow, float)
    lit = bool(glow.any())
    off = np.empty((*points.shape[:-1], 6 if lit else 4))
    off[..., -2 if lit else -1], off[..., -3 if lit else -2] = half + feather, half
    if lit:
      off[..., -1] = half + feather + glow
    k = off.shape[-1] // 2
    off[..., :k] = -off[..., :k - 1:-1]
    ramp = np.zeros((*np.shape(glow_alpha), 2 * k))
    ramp[..., k - 1:k + 1] = 1.0
    if lit:
      ramp[..., 1] = ramp[..., 4] = glow_alpha
    p = np.empty((*off.shape, 2))
    p[..., 0] = points[..., 0, None] - (d[..., 1] / size)[..., None] * off
    p[..., 1] = points[..., 1, None] + (d[..., 0] / size)[..., None] * off
    c = np.empty((*off.shape, 4))
    c[...] = colors[..., None, :]
    c[..., 3] *= ramp[..., None, :] if ramp.ndim > 1 else ramp
    self.grid(p, c)

  def glow(self, cx: float, cy: float, rx: float, ry: float, stops, alpha: float = 1.0, a0: float = 0.0, a1: float = 360.0,
           segments: int = 40) -> None:
    """_l3_radial of the custom cluster."""
    fracs = tuple(sorted({0.0, 1.0, *(f for f, _ in stops)}))
    points, ring = ellipse(fracs, a0, a1, segments)
    paint = np.array([L3.with_alpha(L3.stop_color(stops, f), alpha) for f in fracs], float)
    if paint[:, 3].max() > 0.0:
      self.points.append(points * (rx, ry) + (cx, cy))
      self.colors.append(paint[ring])

  def draw(self) -> None:
    if not self.points:
      return
    points, colors = np.concatenate(self.points), np.concatenate(self.colors)
    self.points, self.colors = [], []
    if self.alpha < 1.0:
      colors[:, 3] *= self.alpha
    if self.mesh is None:
      self._make()
    rl.rl_draw_render_batch_active()      # what was drawn before stays below
    for first in range(0, len(points), MAX_VERTICES):
      self._draw(points[first:first + MAX_VERTICES], colors[first:first + MAX_VERTICES].astype(np.uint8))

  def _draw(self, points: np.ndarray, paint: np.ndarray) -> None:
    n = len(points)
    xyz = np.zeros((n, 3), np.float32)
    xyz[:, :2] = points
    ffi = rl.ffi
    rl.update_mesh_buffer(self.mesh, 0, ffi.cast("void *", xyz.ctypes.data), xyz.nbytes, 0)
    rl.update_mesh_buffer(self.mesh, 3, ffi.cast("void *", paint.ctypes.data), paint.nbytes, 0)
    self.mesh.vertexCount, self.mesh.triangleCount = n, n // 3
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


@lru_cache(maxsize=32)
def ellipse(fracs: tuple, a0: float, a1: float, segments: int) -> tuple[np.ndarray, np.ndarray]:
  """The triangles of rings around 0, 0 with the radii fracs, and the ring that each corner lies on."""
  a = np.radians(np.linspace(a0, a1, segments + 1))
  points = np.asarray(fracs)[:, None, None] * np.stack([np.cos(a), np.sin(a)], axis=1)
  index = corners(len(fracs), segments + 1)
  return points.reshape(-1, 2)[index], np.repeat(np.arange(len(fracs)), segments + 1)[index]


def behind(road: ArRoad, x, y):
  """0 where the car ahead covers the road: beyond it, and seen past neither of its sides."""
  if road.lead is None:
    return 1.0
  d, side = road.lead
  beside = np.abs(y / x - side / d) * d
  return 1.0 - road.lead_alpha * smoothstep((x - d + 0.3) / 0.8) * smoothstep((1.35 - beside) / 0.35)


OWN = np.array([False, True, True, False])           # of the model's four lines, those of the car's lane
LINES_FAR = 1.0 - smoothstep((X - 28.0) / 45.0)


def lane_lines(c: Canvas, view: View, road: ArRoad, tint=None, dim=(1.0, 1.0, 1.0, 1.0)) -> None:
  p = smoothstep((np.asarray(road.probs) - 0.18) / 0.35) * dim
  shown = np.flatnonzero(p > 0.02)
  if not len(shown):
    return
  own, y, metre = OWN[shown][:, None], road.lanes[shown], view.metre(X)
  alpha = p[shown][:, None] * np.where(own, 0.92, 0.42) * LINES_FAR * behind(road, X, y)
  width = np.minimum(np.maximum(metre * np.where(own, 0.10, 0.06), 1.1), np.where(own, 5.0, 3.0))
  c.stroke(view.points(X, y, road.z), width, rgba(tint or WHITE, alpha), glow=np.minimum(width * 2.2, 11.0) * own, glow_alpha=0.20 * own[:, 0])


PATH_CROSS, PATH_ALPHA = np.array([-0.95, -0.55, -0.2, 0.2, 0.55, 0.95]), np.array([0.40, 0.17, 0.09, 0.09, 0.17, 0.40])


def path_band(c: Canvas, view: View, road: ArRoad, near, far, k: float = 1.0, end: float | None = None) -> None:
  """Where the car is about to go: the model's path, as far as the model says, with the shape it has in a turn."""
  stop = float(min(60.0, end if end is not None else road.length))
  if road.lead is not None and end is None:
    away, at = AR.nearest(road.way, *road.lead)
    stop += (min(stop, at - 0.5) - stop) * road.lead_alpha * float(smoothstep((1.9 - away) / 0.6))
  if stop < 7.0:
    return
  s = np.linspace(2.2, math.sqrt(stop), 34) ** 2
  x, y = np.interp(s, S, road.way[:, 0]), np.interp(s, S, road.way[:, 1])
  z = np.interp(x, X, road.z)
  f = k * smoothstep((s - 5.0) / 3.5) * (1.0 - smoothstep((s - stop * 0.4) / (stop * 0.6))) * np.cumprod(x > 3.0)
  forth, right = np.gradient(x), np.gradient(y)
  size = np.maximum(np.hypot(forth, right), 1e-6)
  out_x, out_y = -right / size, forth / size        # a metre to the right of it
  near, far = np.asarray(near, float), np.asarray(far, float)
  mixed = np.floor(near + (far - near) * smoothstep((s - 6.0) / max(1.0, stop - 6.0))[:, None])
  colors = np.empty((len(s), 6, 4))
  colors[..., :3], colors[..., 3] = mixed[:, None], PATH_ALPHA * f[:, None] * 255.0
  points = view.points(x[:, None] + out_x[:, None] * PATH_CROSS, y[:, None] + out_y[:, None] * PATH_CROSS, z[:, None])
  c.grid(points, colors)
  bright = np.concatenate([mixed + (255.0 - mixed) * 0.42, (f * 255.0)[:, None]], axis=1)
  metre = view.metre(x)
  c.stroke(points[:, (0, -1)].swapaxes(0, 1), np.minimum(np.maximum(metre * 0.05, 1.0), 3.4), bright,
           glow=9.0 * np.minimum(np.maximum(metre / 90.0, 0.2), 1.0))


def blind_side(c: Canvas, view: View, road: ArRoad, side: int, color, alpha: float, danger: float, pulse: float) -> None:
  """The lane beside: its floor in colour from the line outwards and, when the car wants there, a wall on the line."""
  line = road.right if side > 0 else road.left
  x = np.linspace(math.sqrt(4.6), math.sqrt(38.0), 34) ** 2
  y, z = np.interp(x, X, line), np.interp(x, X, road.z)
  t, a = np.array([0.0, 0.12, 0.35, 0.7, 1.0]), np.array([1.0, 0.70, 0.40, 0.16, 0.0])
  f = 1.0 - smoothstep((x - 8.0) / 28.0)
  strong = alpha * (0.72 - (0.22 - 0.16 * pulse) * danger)
  across = y[:, None] + side * 3.3 * t[None, :]
  c.grid(view.points(x[:, None], across, z[:, None]), rgba(color, strong * a[None, :] * f[:, None]))
  hidden = behind(road, x, y)
  if danger > 0.0:
    up, w = np.array([0.0, 0.10, 0.35, 0.7, 1.0]), np.array([1.0, 0.55, 0.26, 0.08, 0.0])
    c.grid(view.points(x[:, None], y[:, None], z[:, None] - 0.95 * up[None, :]),
           rgba(color, danger * alpha * (0.42 + 0.22 * pulse) * w[None, :] * (f * hidden)[:, None]))
  c.stroke(view.points(x, y, z), np.clip(view.metre(x) * (0.13 + 0.03 * danger), 1.2, 7.0), rgba(mix(color, WHITE, 0.10), alpha * f * hidden),
           glow=np.clip(view.metre(x) * 0.3, 2.0, 16.0))


def lead_mark(c: Canvas, view: View, road: ArRoad, color, hot: float, pulse: float, alpha: float = 1.0) -> tuple[float, float] | None:
  """A bow under the car ahead. The return is where its distance goes."""
  if road.lead is None:
    return None
  d, side = road.lead
  z = float(np.interp(d, X, road.z))
  (x0, y0), (x1, y1) = view.points([d, d], [side - 0.95, side + 0.95], z)
  w = max(40.0, (x1 - x0)) * (1.0 + 0.10 * hot)
  cx, cy = (x0 + x1) * 0.5, (y0 + y1) * 0.5
  if hot > 0.02:
    cy = min(cy, 436.0)
  t = np.linspace(0.0, 1.0, 29)
  bow, e = min(20.0, w * 0.07), min(8.0, max(3.2, w * 0.027)) * (1.0 + 0.6 * hot)
  points = np.stack([cx - w * 0.5 + w * t, cy + (1.0 - (2.0 * t - 1.0) ** 2) * bow], axis=1)
  a = alpha * road.lead_alpha * smoothstep(np.minimum(t, 1.0 - t) / 0.14)
  if hot > 0.02:   # its light on the car
    up = np.linspace(0.0, 1.0, 5)
    rise = (26.0 + 26.0 * pulse) * hot + w * 0.10 * hot
    c.grid(points[None, :, :] - np.stack([np.zeros_like(up), up * rise], axis=1)[:, None, :],
           rgba(color, 0.42 * hot * a[None, :] * ((1.0 - up) ** 1.6)[:, None]))
  c.stroke(points, e, rgba(color, 0.96 * a), glow=e * 2.6 + 10.0 * hot, glow_alpha=0.30)
  return cx, cy + bow + e * 0.5


def stop_line(c: Canvas, view: View, road: ArRoad, x: float, alpha: float) -> tuple[float, float]:
  """Where the car stops for a red light: a line across the lane with light standing on it. The return is for its distance."""
  left, right, z = (float(np.interp(x, X, v)) for v in (road.left, road.right, road.z))
  t = np.linspace(0.0, 1.0, 20)
  y = left + 0.1 + (right - left - 0.2) * t
  a = alpha * smoothstep(np.minimum(t, 1.0 - t) * 19.0 / 2.5)
  up, w = np.array([0.0, 0.25, 0.95]), np.array([0.75, 0.36, 0.0])
  c.grid(view.points(x, y[:, None], z - up[None, :]), rgba(RED, a[:, None] * w[None, :]))
  dx, w = np.array([-0.32, -0.24, 0.24, 0.32]), np.array([0.0, 1.0, 1.0, 0.0])
  c.grid(view.points(x + dx[None, :], y[:, None], z), rgba(mix(RED, WHITE, 0.18), a[:, None] * w[None, :]))
  at = view.points(x - 0.2, (left + right) * 0.5, z)
  return float(at[0]), float(at[1])


def side_light(c: Canvas, color, alpha: float, width: float = 430.0) -> None:
  """A warning's light from both ends of the panel."""
  t = np.linspace(0.0, 1.0, 14)
  paint = np.stack([rgba(color, alpha * (1.0 - t) ** 2.6)] * 2)
  for x in (t * width, W - t * width):
    c.grid(np.stack(np.meshgrid(x, [0.0, H]), axis=2), paint)


@lru_cache(maxsize=2)
def shade(background) -> tuple[np.ndarray, np.ndarray]:
  """Darkens the picture where the speed, the guidance and the clock stand."""
  c = Canvas()
  t = np.linspace(0.0, 1.0, 14)
  paint = np.stack([rgba(background, 0.80 * (1.0 - t) ** 1.25)] * 2)
  for x in (t * 640.0, W - t * 640.0):
    c.grid(np.stack(np.meshgrid(x, [0.0, H]), axis=2), paint)
  t = np.linspace(0.0, 1.0, 9)
  c.grid(np.stack(np.meshgrid([0.0, W], t * 150.0), axis=2), rgba(background, np.stack([0.56 * (1.0 - t) ** 1.6] * 2, axis=1)))
  c.grid(np.stack(np.meshgrid([0.0, W], H - t * 84.0), axis=2), rgba(background, np.stack([0.5 * (1.0 - t) ** 1.3] * 2, axis=1)))
  return np.concatenate(c.points), np.concatenate(c.colors)


def turn_arrows(c: Canvas, view: View, road: ArRoad, distance: float, right: bool, phase: float, alpha: float) -> None:
  """Three arrow heads over the road where it turns off, running that way."""
  x = max(12.0, distance)
  ahead = view.points(x, np.interp(x, X, road.path), np.interp(x, X, road.z))
  h = max(46.0, min(120.0, float(view.metre(x)) * 2.6))
  q = 1.0 if right else -1.0
  cx, cy = float(ahead[0]), float(ahead[1]) - h * 0.95
  h *= 0.82
  w, gap = h * 0.17, h * 0.40
  cx += q * h * 0.2
  if road.lead is not None and road.lead[0] < x + 4.0:   # beside the car ahead
    d, side = road.lead
    edge = view.points(d, side + q * 1.15, float(np.interp(d, X, road.z)))
    k = road.lead_alpha
    cx += (float(edge[0]) + q * 16.0 - cx) * k
    cy += (float(edge[1]) - float(view.metre(d)) * 0.95 - cy) * k
  across, ramp = np.array([-1.5, 0.0, w, w + 1.5]), np.array([0.0, 1.0, 1.0, 0.0])
  for i in range(3):
    lit = 0.38 + 0.57 * float(smoothstep(1.0 - abs(((phase - i * 0.2) % 1.0) - 0.4) / 0.4))
    x0 = cx + q * gap * i
    tips = np.array([[x0, cy - h * 0.5], [x0 + q * h * 0.34, cy], [x0, cy + h * 0.5]])
    points = tips[:, None, :] + np.stack([across * q, np.zeros(4)], axis=1)[None, :, :]
    c.grid(points, rgba((120, 190, 255), np.stack([ramp * lit * alpha] * 3)))


class CameraPicture:
  """The camera's picture on the GPU: its three planes, put together and brightened by the shader."""

  def __init__(self) -> None:
    self.textures: list = []
    self.shader = None
    self.key = None
    self.frame_id = None
    self.gamma = None

  def prepare(self, picture: AR.Picture) -> None:
    if not picture.planes:     # the comma's own camera: LiveRoadCamera has it on the GPU
      return
    self._upload(picture)
    if self.shader is None:
      self._make_shader()

  def show(self, picture: AR.Picture, view: View, alpha: float) -> None:
    """picture: the one last prepared."""
    want = 1.0 if picture.light > 70.0 else 0.62 + 0.38 * picture.light / 70.0
    self.gamma = want if self.gamma is None else self.gamma + 0.05 * (want - self.gamma)
    x, y, w, h = view.picture()
    width, height = picture.size
    rl.begin_shader_mode(self.shader)
    try:
      for name, texture in zip(("texture1", "texture2"), self.textures[1:], strict=True):
        rl.set_shader_value_texture(self.shader, self.places[name], texture)
      night = rl.ffi.new("float[2]", [self.gamma, 1.0 + 0.12 * min(1.0, (1.0 - self.gamma) / 0.03)])
      rl.set_shader_value(self.shader, self.places["night"], night, rl.ShaderUniformDataType.SHADER_UNIFORM_VEC2)
      rl.draw_texture_pro(self.textures[0], rl.Rectangle(0.0, 0.0, width, height), rl.Rectangle(x, y, w, h), rl.Vector2(0.0, 0.0),
                          0.0, rl.Color(255, 255, 255, int(255 * alpha)))
    finally:
      rl.end_shader_mode()

  def _upload(self, picture: AR.Picture) -> None:
    height = picture.size[1]
    key = picture.size, picture.strides
    if key != self.key:
      self._drop()
      for stride, rows in zip(picture.strides, (height, height // 2, height // 2), strict=True):
        image = rl.Image(None, int(stride), int(rows), 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_GRAYSCALE)
        texture = rl.load_texture_from_image(image)
        self.textures.append(texture)
        if not rl.is_texture_valid(texture):
          self._drop()
          raise RuntimeError("no texture for the camera picture")
        rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
        rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)
      self.key = key
    if picture.frame_id != self.frame_id:
      for texture, plane in zip(self.textures, picture.planes, strict=True):
        rl.update_texture(texture, rl.ffi.cast("void *", rl.ffi.from_buffer("const unsigned char[]", plane)))
      self.frame_id = picture.frame_id

  def _make_shader(self) -> None:
    vertex, fragment = PICTURE_VERTEX, PICTURE_FRAGMENT
    if rl.rl_get_version() in (3, 4):      # OpenGL 3.3, 4.3: a computer, not the comma
      vertex, fragment = desktop_core_glsl(vertex, vertex=True), desktop_core_glsl(fragment, vertex=False)
    shader = rl.load_shader_from_memory(vertex, fragment)
    self.places = {name: rl.get_shader_location(shader, name) for name in ("texture1", "texture2", "night")}
    if not rl.is_shader_valid(shader) or min(self.places.values()) < 0:
      rl.unload_shader(shader)
      raise RuntimeError("no shader for the camera picture")
    self.shader = shader

  def _drop(self) -> None:
    for texture in self.textures:
      rl.unload_texture(texture)
    self.textures, self.key, self.frame_id = [], None, None

  def close(self) -> None:
    self._drop()
    if self.shader is not None:
      rl.unload_shader(self.shader)
      self.shader = None


class ArView:
  """What the mode keeps between frames."""

  def __init__(self) -> None:
    self.video = None
    self.canvas, self.picture = Canvas(), CameraPicture()
    self.roads, self.ease = AR.RoadFilter(), AR.Ease()
    self.frame: AR.Picture | None = None
    self.road: ArRoad | None = None          # as it lies in this picture; None: nothing is drawn on it
    self.rpy = (0.0, 0.0, 0.0)
    self.shown = 0.0                         # the picture's share
    self.over = 0.0                          # that of the driving screen over the reversing and the sport one
    self.last: float | None = None
    self.retry = self.broken = 0.0
    self.turn: tuple[float, float] | None = None   # how far the turn is by now, and as last told

  @property
  def amount(self) -> float:
    return float(smoothstep(self.shown)) * self.over

  @property
  def on_road(self) -> float:
    """How much of what is drawn on the road is there."""
    return self.ease["road"] if self.road is not None else 0.0

  def update(self, state, now: float, wanted: bool) -> None:
    dt = 0.0 if self.last is None else max(0.0, min(0.2, now - self.last))
    self.last, self.over = now, 1.0
    clock = time.monotonic()
    if self.video is not None and getattr(self.video, "failed", False):
      self.video.close()
      self.video, self.retry = None, clock + 10.0
    if wanted and self.video is None and clock >= self.retry:
      try:
        self.video = AR.open_video()
      except OSError as exc:
        self.retry = clock + 5.0
        print(f"No camera picture: {exc!r}", flush=True)
    elif not wanted and self.video is not None and self.shown <= 0.0:
      self.video.close()
      self.video = self.frame = None
    frame = self.video.latest() if self.video is not None else None
    if state.ar is not None and (self.roads.last is None or state.ar.frame_id != self.roads.last.frame_id):
      self.roads.update(state.ar)
    age = clock - frame.taken if frame is not None else math.inf
    if frame is not None and self.roads.last is not None:
      age = max(age, self.roads.last.t - frame.t)      # the model is further already: the pictures come late
    fresh = age < AR.PICTURE_STALE_S and frame.size in AR.FOCAL and self._prepared(frame, clock)
    if fresh:
      self.frame = frame
    if wanted and fresh:
      self.shown = min(1.0, self.shown + dt / FADE_S)
    else:
      self.shown = max(0.0, self.shown - dt / (FADE_S if fresh else FADE_STALE_S))
    road = self.roads.at(self.frame.t) if self.frame is not None and age < AR.PICTURE_PAUSE_S else None
    self.road = road
    if road is not None:
      self.rpy = road.rpy
    self._turn(state, dt)
    light = AR.alert_light(state.alert)
    has = self.road is not None
    self.ease.update(dt, road=road is not None, engaged=state.cruise_display_state == "engaged",
                     left=state.left_blindspot, right=state.right_blindspot,
                     left_danger=state.left_blindspot and state.left_signal, right_danger=state.right_blindspot and state.right_signal,
                     close=has and self.road.close, crash=light == "red", driver=light == "orange")
    if not has:      # at once: a distance must not stand on a picture it is not true of
      self.ease.values["road"] = 0.0

  def _prepared(self, frame, clock: float) -> bool:
    """On the graphics card, ready to be drawn. While that fails the drawn scene stays."""
    if clock < self.broken:
      return False
    try:
      self.picture.prepare(frame)
    except Exception as exc:
      print(f"No camera picture: {exc!r}", flush=True)
      self.picture.close()
      self.frame, self.shown, self.broken = None, 0.0, clock + 30.0
      return False
    return True

  def _turn(self, state, dt: float) -> None:
    """Navigation tells the distance in steps; the arrows stand still on the road in between."""
    guidance = state.route_guidance
    told = float(guidance.turn_distance_m) if guidance is not None else 0.0
    if told <= 0.0:
      self.turn = None
      return
    at = told if self.turn is None or abs(told - self.turn[0]) > 60.0 else self.turn[0] - state.speed_kph / 3.6 * dt
    if self.turn is not None and told != self.turn[1]:
      at += (told - at) * 0.35
    self.turn = max(1.0, at), told

  def close(self) -> None:
    if self.video is not None:
      self.video.close()
      self.video = None
    self.picture.close()
    self.canvas.close()


class ArDrawMixin:
  def _ar_wanted(self, state) -> bool:
    """ClusterHudCameraViewMode asks for the real camera; it runs only while the car is on."""
    return bool(state.onroad) and cluster_camera_view_is_road_camera(state.camera_view_mode)

  def _ar_begin(self, state) -> None:
    wanted = self._ar_wanted(state)
    ar = self.__dict__.get("_ar")
    if ar is None:
      if not wanted:
        return
      ar = self.__dict__["_ar"] = ArView()
    ar.update(state, self._l2_now(), wanted)

  def _ar_close(self) -> None:
    ar = self.__dict__.pop("_ar", None)
    if ar is not None:
      ar.close()

  def _ar_amount(self) -> float:
    """How much of the screen is the camera's: 0 in every other mode."""
    ar = self.__dict__.get("_ar")
    return ar.amount if ar is not None else 0.0

  def _ar_curtain(self, collision: bool) -> bool:
    """Whether the light along the top is drawn: over the picture only for a car we would hit, when the road cannot show it."""
    return self._ar_amount() < 0.5 or (collision and self.__dict__["_ar"].on_road < 0.5)

  def _ar_leave(self, driving: float) -> None:
    """The reversing or the sport screen takes over; driving is what is left of the driving screen."""
    ar = self.__dict__.get("_ar")
    if ar is not None:
      ar.over = max(0.0, min(1.0, driving))

  def _ar_scene(self, state, view, amount: float) -> None:
    ar = self.__dict__["_ar"]
    frame, road, ease, canvas = ar.frame, ar.road, ar.ease, ar.canvas
    now = self._l2_now()
    pulse = 0.5 + 0.5 * math.sin(now * 2.0 * math.pi * 1.5)
    ar.marks = []
    lens = View(ar.rpy, AR.FOCAL[frame.size], *frame.size, frame.lift)
    if frame.planes:
      ar.picture.show(frame, lens, amount)
    else:
      ar.video.draw(rl.Rectangle(*lens.picture()), amount)
    close, crash, driver = ease["close"], ease["crash"], ease["driver"]
    if road is not None and (seen := ease["road"]) > 0.0:
      canvas.at(amount * seen)
      base = mix(ICE, GREEN, ease["engaged"])
      stop, hot = road.stop_alpha, max(close, crash)
      near, far = mix(base, RED, crash), mix(mix(base, RED if stop > close else AMBER, max(close, stop)), RED, crash)
      sides = [(q, ease[name], mix(ORANGE, RED, ease[f"{name}_danger"]), ease[f"{name}_danger"])
               for q, name in ((-1, "left"), (1, "right"))]
      for q, alpha, color, danger in sides:
        if alpha > 0.0:
          blind_side(canvas, lens, road, q, color, alpha, danger, pulse)
      lane_lines(canvas, lens, road, dim=(1.0, 1.0 - sides[0][1], 1.0 - sides[1][1], 1.0))
      gap = 1.0
      if road.lead is not None:        # no room for it behind a car this near
        gap = 1.0 - (1.0 - float(smoothstep((road.lead[0] - 11.0) / 6.0))) * road.lead_alpha
      path_band(canvas, lens, road, near, far, (1.0 + 0.3 * hot) * (1.0 - 0.4 * driver) * gap,
                end=road.stop + AR.BUMPER_M - 0.6 if stop > 0.0 else None)
      if stop > 0.0:
        x = road.stop + AR.BUMPER_M
        alpha = stop * float(smoothstep((x - 3.5) / 1.5))
        if alpha > 0.0:
          at = stop_line(canvas, lens, road, x, alpha)
          ar.marks.append((at[0], at[1] + 7.0, road.stop, 30.0, (255, 110, 100), alpha * seen))
      # a car beyond the line where this one stops is not the one to mind
      beyond = 1.0 - stop if road.lead is not None and road.lead[0] > road.stop + AR.BUMPER_M else 1.0
      tone = mix(mix(WHITE, AMBER, close), RED, crash)
      under = lead_mark(canvas, lens, road, tone, hot, pulse, beyond)
      if under is not None:
        size = (22.0 + 12.0 * float(smoothstep((48.0 - road.lead[0]) / 30.0))) * (1.0 + 0.14 * hot)
        ar.marks.append((under[0], under[1], road.lead_m, size, mix(mix(WHITE, AMBER, close), WHITE, crash), road.lead_alpha * beyond * seen))
      guidance = view.guidance
      if guidance is not None and view.nav > 0.0 and ar.turn is not None and ar.turn[0] <= TURN_FROM_M:
        icon = L2.turn_icon(guidance.turn_info)
        if "right" in icon or "left" in icon:
          near = float(smoothstep((TURN_FROM_M - ar.turn[0]) / 15.0))
          turn_arrows(canvas, lens, road, ar.turn[0], "right" in icon, now * 0.83 % 1.0, near * view.nav * (1.0 - crash))
    canvas.at(amount)
    canvas.add(shade(L3.BG))
    if (lost := 1.0 - ar.on_road) > 0.0:   # no road to show a car beside us on: the lights of the custom cluster do
      canvas.draw()
      self._l3_bsd(state, replace(view, bsd_left=view.bsd_left * lost * amount, bsd_right=view.bsd_right * lost * amount))
    dark = L3.BG[:3]
    canvas.at(amount)
    canvas.glow(*GROUND, 430.0, 340.0, [(0.0, (*dark, 225)), (0.5, (*dark, 190)), (1.0, (*dark, 0))])
    if crash > 0.0:
      side_light(canvas, RED, crash * (0.62 + 0.26 * pulse))
    if driver > 0.0:
      side_light(canvas, ORANGE, driver * (0.44 + 0.20 * pulse))
    canvas.draw()

  def _ar_glow(self, *glow) -> bool:
    """Draws an _l3_radial while the camera's picture is there, which leaves no time to do it a triangle at a time."""
    if self._ar_amount() <= 0.0:
      return False
    canvas = self.__dict__["_ar"].canvas
    canvas.at(1.0)
    canvas.glow(*glow)
    canvas.draw()
    return True

  def _ar_engage(self, state, view, amount: float) -> None:
    """The light along the bottom, in the colour of what is wrong, and the distances written on the road."""
    ar = self.__dict__["_ar"]
    ease, canvas = ar.ease, ar.canvas
    pulse = 0.5 + 0.5 * math.sin(self._l2_now() * 2.0 * math.pi * 1.5)
    crash, driver = ease["crash"], ease["driver"]
    warn = max(crash, driver)
    self._l3_engage_light(replace(view, engage=view.engage * (1.0 - warn * amount)))
    canvas.at(amount)
    if warn > 0.0:
      y = np.linspace(0.0, 1.0, 5)
      paint = rgba(mix(ORANGE, RED, crash), np.stack([warn * (0.38 + 0.2 * pulse) * y ** 1.3] * 2, axis=1))
      canvas.grid(np.stack(np.meshgrid([0.0, W], H - 100.0 + 100.0 * y), axis=2), paint)
    for q, name in ((-1.0, "left"), (1.0, "right")):
      if (alpha := ease[name] * ease["road"]) > 0.0:
        x, y = np.linspace(230.0, 960.0, 16), np.linspace(0.0, 1.0, 8)
        across = 0.6 * smoothstep((x - 230.0) / 260.0) * (1.0 - 0.45 * smoothstep((x - 420.0) / 540.0))
        paint = rgba(mix(ORANGE, RED, ease[f"{name}_danger"]), alpha * across[None, :] * (y ** 1.4)[:, None])
        canvas.grid(np.stack(np.meshgrid(W * 0.5 + q * x, H - 92.0 + 92.0 * y), axis=2), paint)
    canvas.draw()
    for cx, y, metres, size, color, alpha in getattr(ar, "marks", ()):
      self._ar_distance(cx, y, metres, size, color, alpha * amount, H - 22.0 + (L3.ROUTE_Y - 6.0 - H) * view.nav)

  def _ar_distance(self, cx: float, y: float, metres: float, size: float, color, alpha: float, bottom: float) -> None:
    cy = y + size * 0.75
    alpha *= 1.0 - float(smoothstep((cy + size * 0.45 - bottom) / 10.0))
    if alpha <= 0.02:
      return
    value, unit = (f"{metres:.0f}", "m") if self.is_metric else (f"{metres * 3.28084:.0f}", "ft")
    wide = self._l3_measure(value, size, "semibold_num")[0]
    x = cx - (wide + 4.0 + self._l3_measure(unit, size * 0.56, "medium")[0]) * 0.5
    dark = L3.BG[:3]
    self._l3_radial(cx, cy, size * 2.6, size * 1.05, [(0.0, (*dark, int(184 * alpha))), (0.45, (*dark, int(128 * alpha))), (1.0, (*dark, 0))],
                    0.0, 360.0)
    self._l3_text(value, x, cy, size, (*color[:3], int(255 * alpha)), "semibold_num", anchor="left")
    self._l3_text(unit, x + wide + 4.0, cy + size * 0.12, size * 0.56, (*color[:3], int(210 * alpha)), "medium", anchor="left")
