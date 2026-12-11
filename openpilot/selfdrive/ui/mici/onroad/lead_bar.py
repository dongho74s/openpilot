"""Short-lived presentation of a lead, independent of detection and control."""
from dataclasses import dataclass
import math

import pyray as rl

from openpilot.system.ui.lib.text_measure import measure_text_cached

INFO_FULL_KPH = 20.0  # relative speed at which the label reaches full green / red
INFO_NEUTRAL_KPH = 1.0
INFO_NEUTRAL = (235, 238, 240)
INFO_GREEN_SOFT, INFO_GREEN = (190, 240, 205), (40, 255, 110)
INFO_AMBER, INFO_RED = (255, 175, 60), (255, 55, 55)


@dataclass(frozen=True)
class LeadInfo:
  """NewUiLeadInfo: the lead's relative speed (lead minus ego, m/s) and distance (m), display only."""
  d_rel: float
  v_rel: float
  metric: bool = True


@dataclass(frozen=True)
class LeadBarTarget:
  x: float
  y: float
  width: float
  radar: bool
  track_id: int = -1
  info: LeadInfo | None = None
  bounds: tuple[float, float, float, float] | None = None  # x, y, width, height the label must stay inside


def _blend(a, b, t):
  return tuple(round(x + (y - x) * t) for x, y in zip(a, b, strict=True))


def lead_info_color(v_rel_kph: float) -> tuple[int, int, int]:
  """White near 0; pulling away turns a brighter green, closing in turns amber then red (full at 20 km/h)."""
  if not math.isfinite(v_rel_kph) or abs(v_rel_kph) <= INFO_NEUTRAL_KPH:
    return INFO_NEUTRAL
  t = min(1.0, (abs(v_rel_kph) - INFO_NEUTRAL_KPH) / (INFO_FULL_KPH - INFO_NEUTRAL_KPH))
  if v_rel_kph > 0:
    return _blend(INFO_GREEN_SOFT, INFO_GREEN, t)
  return _blend(INFO_NEUTRAL, INFO_AMBER, t * 2) if t < 0.5 else _blend(INFO_AMBER, INFO_RED, t * 2 - 1)


def lead_info_text(info: LeadInfo, v_rel_shown: float) -> tuple[str, str]:
  speed = v_rel_shown * (3.6 if info.metric else 2.2369363)
  value = round(speed)
  speed_text = f"{'+' if value > 0 else ''}{value}{' km/h' if info.metric else ' mph'}"
  distance = info.d_rel if info.metric else info.d_rel * 3.28084
  distance_text = f"{distance:.1f} m" if info.metric and distance < 10 else f"{round(distance)}{' m' if info.metric else ' ft'}"
  return speed_text, distance_text


def _label_font():
  from openpilot.system.ui.lib.application import gui_app, FontWeight
  return gui_app.font(FontWeight.BOLD)


class LeadBar:
  RADAR_COLOR = (32, 216, 106)
  VISION_COLOR = (80, 190, 255)
  HEIGHT = 3.0
  FADE_IN = 0.18
  FADE_OUT = 0.20
  POSITION_TAU = 0.10
  SPEED_TAU = 0.30  # the radar's relative speed jitters; the label must stay readable
  SPEED_SIZE = 17  # drawn x1.16 (FONT_SCALE): about 20 px on the 536x240 screen
  DISTANCE_SIZE = 14

  def __init__(self):
    self._font = None
    self.reset()

  def reset(self):
    self.alpha = 0.0
    self._target = None
    self._geometry = None
    self._previous = None
    self._v_rel_shown = None

  def draw(self, target: LeadBarTarget | None, now: float):
    if not math.isfinite(now):
      self.reset()
      return
    dt = 0.0 if self._previous is None else now - self._previous
    if dt < 0 or dt > 0.5:
      self.reset()
      dt = 0.0
    self._previous = now

    if target is not None and (target.width <= 0 or not all(math.isfinite(value) for value in (target.x, target.y, target.width))):
      target = None
    if target is not None:
      # Do not slide the old marker across the screen onto a different radar car.
      replaced = (self._target is not None and self._target.radar and target.radar and
                  self._target.track_id >= 0 and target.track_id >= 0 and self._target.track_id != target.track_id)
      geometry = (target.x, target.y, max(24.0, min(140.0, target.width)))
      if self._geometry is None or replaced:
        self._geometry = geometry
        self.alpha = 0.0
        self._v_rel_shown = None
        dt = 0.0
      else:
        blend = 1.0 - math.exp(-dt / self.POSITION_TAU)
        self._geometry = tuple(old + blend * (new - old) for old, new in zip(self._geometry, geometry, strict=True))
      self._target = target
      self.alpha = min(1.0, self.alpha + dt / self.FADE_IN)
    else:
      self.alpha = max(0.0, self.alpha - dt / self.FADE_OUT)
      if self.alpha <= 1e-6:
        self.alpha = 0.0
        self._target = self._geometry = self._v_rel_shown = None

    if self._geometry is None or self.alpha <= 0.0:
      return
    x, y, width = self._geometry
    color = self.RADAR_COLOR if self._target.radar else self.VISION_COLOR
    # A thin dark underlay keeps the small bar visible over bright camera pixels.
    rl.draw_rectangle_rounded(rl.Rectangle(x - width / 2 - 1, y - 1, width + 2, self.HEIGHT + 2),
                              1.0, 6, rl.Color(0, 0, 0, round(160 * self.alpha)))
    rl.draw_rectangle_rounded(rl.Rectangle(x - width / 2, y, width, self.HEIGHT),
                              1.0, 6, rl.Color(*color, round(255 * self.alpha)))
    if target is not None:
      self._update_info_speed(target.info, dt)
    self._draw_info(x, y, width)

  def _update_info_speed(self, info: LeadInfo | None, dt: float):
    if info is None or not math.isfinite(info.v_rel) or not math.isfinite(info.d_rel):
      self._v_rel_shown = None
      return
    if self._v_rel_shown is None:
      self._v_rel_shown = info.v_rel
    else:
      self._v_rel_shown += (1.0 - math.exp(-dt / self.SPEED_TAU)) * (info.v_rel - self._v_rel_shown)

  def _draw_info(self, x: float, y: float, width: float):
    """Relative speed and distance at the lead's top-right corner (the bar is 0.8 of the car, a car is ~0.6 as
    tall as wide), fading with the bar."""
    info = self._target.info
    if info is None or self._v_rel_shown is None:
      return
    if self._font is None:
      self._font = _label_font()
    speed_text, distance_text = lead_info_text(info, self._v_rel_shown)
    speed = measure_text_cached(self._font, speed_text, self.SPEED_SIZE)
    distance = measure_text_cached(self._font, distance_text, self.DISTANCE_SIZE)
    pad = 4.0
    box_w = max(speed.x, distance.x) + pad * 2
    box_h = speed.y + distance.y + pad * 2 - 2
    car_width = width / 0.8
    left = x + car_width / 2 + 2
    top = y - car_width * 0.6 - box_h / 2
    if self._target.bounds is not None:
      bx, by, bw, bh = self._target.bounds
      if left + box_w > bx + bw and x - car_width / 2 - 2 - box_w >= bx:
        left = x - car_width / 2 - 2 - box_w  # no room at the right edge: top-left instead of covering the car
      left = min(max(left, bx), bx + bw - box_w)
      top = min(max(top, by), by + bh - box_h)
    a = self.alpha
    rl.draw_rectangle_rounded(rl.Rectangle(left, top, box_w, box_h), 0.3, 6, rl.Color(0, 0, 0, round(150 * a)))
    color = lead_info_color(self._v_rel_shown * 3.6)
    rl.draw_text_ex(self._font, speed_text, rl.Vector2(left + pad, top + pad - 1), self.SPEED_SIZE, 0,
                    rl.Color(*color, round(255 * a)))
    rl.draw_text_ex(self._font, distance_text, rl.Vector2(left + pad, top + pad - 3 + speed.y), self.DISTANCE_SIZE, 0,
                    rl.Color(*INFO_NEUTRAL, round(235 * a)))
