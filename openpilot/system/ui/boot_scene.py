"""Loading screen scenes: the owner's Trailblazer RS lights up as the build progresses.

RoadScene (C3X), from behind: Tail lamps, headlight pool and body come on, lane lines flow by and the path fills to the horizon.
FrontScene (C4), from the front: Daytime lights, headlamps and then the whole body come on.

Layers are baked by tools/boot_scene/bake.py. Only textures and a few triangles are drawn, because the build needs the CPU.
"""
import math

import pyray as rl

from openpilot.system.ui.lib.application import gui_app

GREEN = (38, 214, 122)
LANE = (226, 234, 246)
EASE_SECONDS = 0.35
LANE_SPEED = 2.6        # road units per second
FAR_Z = 20.0
ROAD_TOP = 0.17         # horizon, fraction of the screen height


def ramp(value: float, start: float, end: float) -> float:
  """0 before start, 1 after end, smooth in between."""
  t = min(max((value - start) / (end - start), 0.0), 1.0)
  return t * t * (3.0 - 2.0 * t)


def tint(rgb, alpha: float) -> rl.Color:
  return rl.Color(*rgb, int(255 * min(max(alpha, 0.0), 1.0)))


def grey(level: float) -> rl.Color:
  v = int(255 * min(max(level, 0.0), 1.0))
  return rl.Color(v, v, v, 255)


def quad(a, b, c, d, color: rl.Color) -> None:
  """a-b is the far edge (left, right), c-d the near edge (left, right)."""
  a, b, c, d = (rl.Vector2(*p) for p in (a, b, c, d))
  rl.draw_triangle(a, c, b, color)
  rl.draw_triangle(b, c, d, color)


class BootScene:
  def __init__(self):
    self._shown = 0.0
    self._time = 0.0

  def _texture(self, name: str, width: float, height: float) -> rl.Texture:
    return gui_app.texture(f"boot_scene/{name}.png", round(width), round(height))

  def render(self, rect: rl.Rectangle, progress: int | None) -> None:
    dt = min(rl.get_frame_time(), 0.1)
    self._time += dt
    if progress is None:
      # No percentage to show (waiting, messages): keep the lights breathing so it never looks frozen.
      level = 0.62 + 0.12 * math.sin(self._time * 2.0)
    else:
      self._shown += (progress / 100.0 - self._shown) * (1.0 - math.exp(-dt / EASE_SECONDS))
      level = self._shown
    self._draw(rect, level, progress is not None)

  def _draw(self, rect: rl.Rectangle, level: float, has_progress: bool) -> None:
    raise NotImplementedError


class RoadScene(BootScene):
  def __init__(self, width: float, height: float):
    super().__init__()
    car_h = height * 0.4
    self._car_w = car_h * 450 / 541
    self._car_h = car_h
    self._beam_size = (height * 0.92, height * 0.46)
    self._body, self._rim, self._lamp = (self._texture(f"rear_{n}", self._car_w, car_h) for n in ("body", "rim", "lamp"))
    self._beam = self._texture("beam", *self._beam_size)

  def _draw(self, rect: rl.Rectangle, level: float, has_progress: bool) -> None:
    cx = rect.x + rect.width / 2
    horizon = rect.y + rect.height * ROAD_TOP
    depth = rect.height * (1.0 - ROAD_TOP)
    lane_half = rect.height * 0.72
    car_x = cx - self._car_w / 2
    car_y = rect.y + rect.height * 0.46

    def at(x: float, z: float) -> tuple[float, float]:
      return cx + x * lane_half / z, horizon + depth / z

    lamps = ramp(level, 0.0, 0.14)
    beams = ramp(level, 0.08, 0.34)
    body = ramp(level, 0.18, 0.9)

    rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
    rl.draw_texture_v(self._beam, rl.Vector2(cx - self._beam_size[0] / 2, horizon),
                      tint((255, 255, 255), 0.62 * beams))
    rl.end_blend_mode()
    # Path: even steps on screen from the roof of the car to the horizon.
    near_y, far_y = car_y + self._car_h * 0.12, horizon + depth / FAR_Z
    steps = 28
    front = level if has_progress else 1.0
    for i in range(steps):
      t0, t1 = i / steps, min((i + 1) / steps, front)
      if t1 <= t0:
        break
      y0, y1 = near_y + (far_y - near_y) * t0, near_y + (far_y - near_y) * t1
      z0, z1 = depth / (y0 - horizon), depth / (y1 - horizon)
      pulse = 0.5 + 0.5 * math.cos(2 * math.pi * (i / steps - self._time * 0.7))
      alpha = (0.74 if has_progress else 0.4) * (1.0 - 0.45 * t0) * (0.72 + 0.28 * pulse)
      quad(at(-0.5, z1), at(0.5, z1), at(-0.5, z0), at(0.5, z0), tint(GREEN, alpha))
    if has_progress and 0.01 < front < 0.995:
      y = near_y + (far_y - near_y) * front
      half = 0.5 * lane_half * (y - horizon) / depth
      rl.draw_line_ex(rl.Vector2(cx - half, y), rl.Vector2(cx + half, y), max(2.0, rect.height * 0.006), tint((214, 255, 232), 0.95))

    # Solid outer lines and flowing dashes
    lit = 0.26 + 0.55 * beams
    z = 1.0
    while z < FAR_Z:
      far = min(z * 1.3, FAR_Z)
      fade = lit * (1.0 - z / FAR_Z) ** 0.8
      for side in (-1, 1):
        quad(at(side * 2.9 - 0.035, far), at(side * 2.9 + 0.035, far), at(side * 2.9 - 0.035, z), at(side * 2.9 + 0.035, z), tint(LANE, fade * 0.6))
      z = far
    offset = (self._time * LANE_SPEED) % 2.0
    z = 1.0 - offset
    while z < FAR_Z:
      near, far = max(z, 0.8), min(z + 0.9, FAR_Z)
      if far > near:
        fade = lit * (1.0 - near / FAR_Z)
        for side in (-1, 1):
          quad(at(side - 0.035, far), at(side + 0.035, far), at(side - 0.035, near), at(side + 0.035, near), tint(LANE, fade))
      z += 2.0

    # The road ends in the dark before the status line.
    fade_h = int(rect.height * 0.14)
    bottom = int(rect.y + rect.height)
    solid = int(rect.height * 0.12)
    rl.draw_rectangle_gradient_v(int(rect.x), bottom - solid - fade_h, int(rect.width), fade_h, rl.Color(0, 0, 0, 0), rl.BLACK)
    rl.draw_rectangle(int(rect.x), bottom - solid, int(rect.width), solid, rl.BLACK)

    pos = rl.Vector2(round(car_x), round(car_y))
    rl.draw_ellipse(int(cx), int(car_y + self._car_h * 0.95), self._car_w * 0.56, self._car_h * 0.07, rl.Color(0, 0, 0, 170))
    rl.draw_texture_v(self._body, pos, grey(0.16 + 0.8 * body))
    rl.draw_texture_v(self._rim, pos, tint((255, 255, 255), 0.85 - 0.6 * body))
    rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
    rl.draw_texture_v(self._lamp, pos, tint((255, 255, 255), 0.95 * lamps))
    rl.end_blend_mode()


class FrontScene(BootScene):
  def __init__(self, width: float, height: float):
    super().__init__()
    self._h = height * 0.78
    self._w = self._h * 1002 / 719
    self._body, self._rim, self._drl, self._lamp = (self._texture(f"front_{n}", self._w, self._h) for n in ("body", "rim", "drl", "lamp"))

  def _draw(self, rect: rl.Rectangle, level: float, has_progress: bool) -> None:
    x = rect.x + (rect.width - self._w) / 2
    y = rect.y + rect.height * 0.115
    drl = ramp(level, 0.0, 0.2)
    lamp = ramp(level, 0.22, 0.5)
    body = ramp(level, 0.3, 1.0)

    floor = rect.y + rect.height * 0.8
    rl.draw_ellipse(int(x + self._w * 0.48), int(floor), self._w * 0.47, rect.height * 0.035, tint((120, 140, 175), 0.05 + 0.1 * body))
    pos = rl.Vector2(round(x), round(y))
    rl.draw_texture_v(self._body, pos, grey(0.11 + 0.83 * body))
    rl.draw_texture_v(self._rim, pos, tint((255, 255, 255), 0.9 - 0.65 * body))
    rl.begin_blend_mode(rl.BlendMode.BLEND_ADDITIVE)
    rl.draw_texture_v(self._drl, pos, tint((255, 255, 255), drl))
    rl.draw_texture_v(self._lamp, pos, tint((255, 255, 255), 0.9 * lamp))
    rl.end_blend_mode()

    # The lane line under the car is the progress bar.
    bar_w, bar_h = rect.width * 0.62, max(3.0, rect.height * 0.008)
    bar_x, bar_y = rect.x + (rect.width - bar_w) / 2, rect.y + rect.height * 0.845
    rl.draw_rectangle_rec(rl.Rectangle(bar_x, bar_y, bar_w, bar_h), rl.Color(52, 57, 66, 255))
    if has_progress:
      rl.draw_rectangle_rec(rl.Rectangle(bar_x, bar_y, bar_w * level, bar_h), tint(GREEN, 1.0))
    else:
      seg = bar_w * 0.22
      start = (self._time * 0.45 % 1.0) * (bar_w + seg) - seg
      left, right = max(start, 0.0), min(start + seg, bar_w)
      rl.draw_rectangle_rec(rl.Rectangle(bar_x + left, bar_y, max(right - left, 0.0), bar_h), tint(GREEN, 0.9))
