"""Raylib drawing for layout 3's welcome, drive summary and park screens (cluster_screens.py), mixed into
ClusterUiRenderer next to layout 3. Coordinates are layout 3's: design x, panel y (design y + CONTENT_Y).

Each screen comes in stages (cluster_screens.item_motion): its backdrop eases in, then its groups rise a little into
place one after another; leaving, the groups go first and the backdrop follows."""
from __future__ import annotations

import math
import time
from contextlib import contextmanager

import pyray as rl

try:
  import cluster_layout3 as L3
  import cluster_screens as S
  from cluster_layout2_draw import _emit_tri
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_screens as S
  from openpilot.selfdrive.carrot.cluster.cluster_layout2_draw import _emit_tri


def _oy(y: float) -> float:
  return y + L3.CONTENT_Y


class ScreensDrawMixin:
  def _sc(self, color):
    a = float(self.__dict__.get("_sc_alpha", 1.0))
    return (color[0], color[1], color[2], int(round(color[3] * a)))

  def _draw_cluster_screen(self, state, screen, view) -> None:
    self._sc_screen = screen
    self._sc_bg = max(0.0, min(1.0, screen.alpha))
    # over the driving layout the groups wait for the backdrop to cover it; out of black they need not
    self._sc_items = self._sc_bg if screen.under != S.BLACK or screen.leave > 0.0 else 1.0
    self._sc_alpha = self._sc_bg
    self._sc_dy = 0.0
    if screen.kind == S.BLANK:
      return
    if screen.kind == S.PARK:
      self._sc_park(state, screen.data, view)
    elif screen.kind == S.WELCOME:
      self._sc_welcome(screen.data)
    else:
      self._sc_summary(screen.data)

  def _close_screen_resources(self) -> None:
    for key in ("_sc_cover_cache", "_sc_art_cache"):
      entry = self.__dict__.pop(key, None)
      if entry is not None:
        for texture in (entry[1], entry[2]):
          if texture is not None:
            try:
              rl.unload_texture(texture)
            except Exception:
              pass

  @contextmanager
  def _sc_item(self, delay: float, extra: float = 1.0, extra_dy: float = 0.0, rise: bool = True):
    """Draw one group of the screen: faded and lifted as it comes and goes (cluster_screens.item_motion)."""
    sc = self._sc_screen
    a, dy = S.item_motion(sc.t, sc.leave, delay)
    dy = (dy if rise else 0.0) + extra_dy
    saved = (self._sc_alpha, self._sc_dy)
    self._sc_alpha = self._sc_items * a * max(0.0, min(1.0, extra))
    self._sc_dy = saved[1] + dy
    rl.rl_push_matrix()
    rl.rl_translatef(0.0, dy, 0.0)
    try:
      yield self._sc_alpha > 0.004
    finally:
      rl.rl_pop_matrix()
      self._sc_alpha, self._sc_dy = saved

  # --- pieces --------------------------------------------------------------------------------------------------------
  def _sc_fill(self, color) -> None:
    rl.draw_rectangle_rec(rl.Rectangle(0.0, 0.0, L3.DESIGN_W, L3.PANEL_H), rl.Color(*self._sc(color)))

  def _sc_glow(self, glow) -> None:
    """The bottom glow, blooming out as the screen comes: an ellipse 60 % of the panel wide and GLOW_H tall from the
    bottom edge, and a 2 px line."""
    sc = self._sc_screen
    grow = S.ease_out_cubic((sc.t - 0.1) / 1.4) * (1.0 - S.ease_in_out_sine(sc.leave))
    if grow <= 0.0:
      return
    saved = self._sc_alpha
    self._sc_alpha = self._sc_bg * grow
    try:
      centre, mid, line35, line50 = glow
      clear = L3.with_alpha(centre, 0.0)
      stops = ((0.0, self._sc(centre)), (0.55, self._sc(mid)), (1.0, clear))
      spread = 0.75 + 0.25 * grow
      self._l3_radial(L3.DESIGN_W * 0.5, L3.PANEL_H, S.GLOW_RX * spread, S.GLOW_H * spread, stops, 180.0, 360.0,
                      segments=48)
      w = (L3.DESIGN_W - 2.0 * L3.DESIGN_W * S.GLOW_LINE_INSET) * spread
      x0 = (L3.DESIGN_W - w) * 0.5
      lc = L3.with_alpha(line35, 0.0)
      self._l3_linear(x0, L3.PANEL_H - 2.0, w, 2.0, ((0.0, lc), (0.35, self._sc(line35)), (0.5, self._sc(line50)),
                                                     (0.65, self._sc(line35)), (1.0, lc)), True)
    finally:
      self._sc_alpha = saved

  def _sc_clock(self) -> None:
    self._l3_status_text(L3.clock_text(self._l3_epoch()), L3.CLOCK_RIGHT, _oy(L3.CLOCK_CY), self._sc(L3.WHITE))

  def _sc_divider(self, x: float, cy: float) -> float:
    x -= L3.STATUS_GAP + L3.STATUS_DIVIDER_W
    rl.draw_rectangle_rec(rl.Rectangle(x, cy - L3.STATUS_DIVIDER_H * 0.5, L3.STATUS_DIVIDER_W, L3.STATUS_DIVIDER_H),
                          rl.Color(*self._sc(L3.STATUS_DIVIDER)))
    return x - L3.STATUS_GAP

  def _sc_fuel(self, cx: float, cy: float, percent: float) -> None:
    """Layout 3's fuel circle (_l3_fuel), faded with the screen."""
    outer = L3.FUEL_D * 0.5
    inner = outer - L3.FUEL_RING_W
    centre = rl.Vector2(cx, cy)
    rl.draw_ring(centre, inner, outer, 0.0, 360.0, 48, rl.Color(*self._sc(L3.FUEL_TRACK)))
    sweep = 360.0 * percent / 100.0
    if sweep > 0.0:
      colour = rl.Color(*self._sc(L3.fuel_ring_color(percent)))
      rl.draw_ring(centre, inner, outer, -90.0, -90.0 + sweep, max(2, int(math.ceil(sweep / 6.0))), colour)
      if sweep < 360.0:
        mid = (inner + outer) * 0.5
        for angle in (-90.0, -90.0 + sweep):
          a = math.radians(angle)
          rl.draw_circle_v(rl.Vector2(cx + mid * math.cos(a), cy + mid * math.sin(a)), L3.FUEL_RING_W * 0.5, colour)
    pump = self._l3_icon_texture("fuelpump_circle_pump.png")
    if pump is not None:
      rl.draw_texture_pro(pump, rl.Rectangle(0.0, 0.0, float(pump.width), float(pump.height)),
                          rl.Rectangle(cx - outer, cy - outer, L3.FUEL_D, L3.FUEL_D), rl.Vector2(0.0, 0.0), 0.0,
                          rl.Color(*self._sc(L3.STATUS_ICON)))

  def _sc_status_row(self, state) -> None:
    """Layout 3's status row (fuel | outside temperature | clock), as the driving layout draws it, led by P R N D with
    the car's gear lit, so the park screen says at a glance that the car is in P."""
    cy = _oy(L3.CLOCK_CY)
    x = L3.CLOCK_RIGHT
    white = self._sc(L3.WHITE)
    x -= self._l3_status_text(L3.clock_text(self._l3_epoch()), x, cy, white)
    temp = L3.outside_temp_text(state) if state is not None else None
    if temp is not None:
      x = self._sc_divider(x, cy)
      x -= self._l3_status_text(temp, x, cy, white) + L3.STATUS_ICON_GAP
      thermo = self._l3_icon_texture("thermometer_medium.png")
      if thermo is not None:
        w = L3.STATUS_ICON_H * thermo.width / thermo.height
        rl.draw_texture_pro(thermo, rl.Rectangle(0.0, 0.0, float(thermo.width), float(thermo.height)),
                            rl.Rectangle(x - w, cy - L3.STATUS_ICON_H * 0.5, w, L3.STATUS_ICON_H), rl.Vector2(0.0, 0.0),
                            0.0, rl.Color(*self._sc(L3.STATUS_ICON)))
        x -= w
    fuel = L3.fuel_percent(state) if state is not None else None
    if fuel is not None:
      x = self._sc_divider(x, cy)
      x -= self._l3_status_text(L3.fuel_text(fuel), x, cy, self._sc(L3.fuel_ring_color(fuel))) + L3.STATUS_ICON_GAP
      self._sc_fuel(x - L3.FUEL_D * 0.5, cy, fuel)
      x -= L3.FUEL_D
    x = self._sc_divider(x, cy)
    for letter, lit in reversed(S.gear_row(state.gear_text if state is not None else None)):
      x -= self._sc_text(letter, x, cy, S.PARK_GEAR_SIZE, L3.WHITE if lit else S.PARK_GEAR_OFF, "semibold",
                         anchor="right", spacing=0.0) + S.PARK_GEAR_GAP

  def _sc_text(self, text, x, cy, size, color, weight="regular", anchor="left", spacing=-0.02) -> float:
    return self._l3_text(text, x, cy, size, self._sc(color), weight, anchor=anchor, spacing_em=spacing)

  def _sc_base(self, text, x, base, size, color, weight="semibold_num", spacing=-0.01) -> float:
    """Text on a baseline (design y); returns its CSS advance (raylib's width plus the trailing letter-spacing)."""
    if not text:
      return 0.0
    return self._l3_text_baseline(text, x, _oy(base), size, self._sc(color), weight, spacing) + spacing * size

  def _sc_width(self, text, size, weight, spacing) -> float:
    return self._l3_measure(text, size, weight, spacing)[0] + spacing * size if text else 0.0

  def _sc_fit(self, text, size, weight, spacing, max_w) -> str:
    if self._sc_width(text, size, weight, spacing) <= max_w:
      return text
    while len(text) > 1 and self._sc_width(text + "…", size, weight, spacing) > max_w:
      text = text[:-1]
    return text.rstrip() + "…"

  def _sc_runs(self, runs, cx, cy, size) -> None:
    """Runs of (text, colour, weight, spacing) on one line centred on cx."""
    x = cx - sum(self._sc_width(t, size, w, sp) for t, _c, w, sp in runs) * 0.5
    for text, color, weight, spacing in runs:
      x += self._l3_text(text, x, cy, size, self._sc(color), weight, anchor="left", spacing_em=spacing) + spacing * size

  def _sc_dot(self, cx, cy, d, color) -> None:
    """A dot with box-shadow 0 0 10px currentColor."""
    r = d * 0.5
    reach = r + 7.0
    inner = r / reach
    stops = ((0.0, self._sc(L3.with_alpha(color, 0.35))), (inner, self._sc(L3.with_alpha(color, 0.35))),
             (inner + (1.0 - inner) * 0.35, self._sc(L3.with_alpha(color, 0.12))), (1.0, L3.with_alpha(color, 0.0)))
    self._l3_radial(cx, cy, reach, reach, stops, 0.0, 360.0, segments=32)
    self._l3_soft_circle(cx, cy, r, self._sc(color))

  def _sc_pill(self, x, top, text, bg, ink, icon=None, center=False) -> None:
    size = S.PILL_SIZE
    text_w = self._l3_measure(text, size, "semibold", -0.02)[0]
    lead = {"ice": S.ICE_ICON, "pause": 2.0 * S.PAUSE_BAR_W + S.PAUSE_GAP}.get(icon, S.PILL_DOT)
    w = S.PILL_PAD_L + lead + S.PILL_GAP + text_w + S.PILL_PAD_R
    if center:
      x -= w * 0.5
    h = S.PILL_H
    y = _oy(top)
    self._l3_soft_rounded(x, y, w, h, h * 0.5, fill=self._sc(bg))
    cy = y + h * 0.5
    lx = x + S.PILL_PAD_L
    if icon == "ice":
      self._sc_snowflake(lx + S.ICE_ICON * 0.5, cy, S.ICE_ICON, ink)
    elif icon == "pause":
      for bx in (lx, lx + S.PAUSE_BAR_W + S.PAUSE_GAP):
        self._l2_rounded(bx, cy - S.PAUSE_BAR_H * 0.5, S.PAUSE_BAR_W, S.PAUSE_BAR_H, 1.5, fill=self._sc(ink))
    else:
      self._sc_dot(lx + S.PILL_DOT * 0.5, cy, S.PILL_DOT, ink)
    self._sc_text(text, lx + lead + S.PILL_GAP, cy, size, ink, "semibold")

  def _sc_snowflake(self, cx, cy, size, color) -> None:
    """The mock's 24-unit snowflake (three strokes and two chevrons, 2 units wide, round caps)."""
    k = size / 24.0
    c = rl.Color(*self._sc(color))
    w = 2.0 * k
    strokes = (((12, 2), (12, 22)), ((4.9, 6.5), (19.1, 17.5)), ((4.9, 17.5), (19.1, 6.5)),
               ((9.5, 3.5), (12, 6)), ((12, 6), (14.5, 3.5)), ((9.5, 20.5), (12, 18)), ((12, 18), (14.5, 20.5)))
    for (x0, y0), (x1, y1) in strokes:
      p0 = rl.Vector2(cx + (x0 - 12) * k, cy + (y0 - 12) * k)
      p1 = rl.Vector2(cx + (x1 - 12) * k, cy + (y1 - 12) * k)
      rl.draw_line_ex(p0, p1, w, c)
      rl.draw_circle_v(p0, w * 0.5, c)
      rl.draw_circle_v(p1, w * 0.5, c)

  def _sc_bar(self, x, y, w, h, frac, color) -> None:
    frac = max(0.0, min(1.0, frac))
    if frac * w >= 0.5:
      self._l2_rounded(x, y, max(h, w * frac), h, h * 0.5, fill=self._sc(color))

  def _sc_hatch(self, x0, x1, y, h) -> None:
    """The summary's used fuel: amber stripes at 135° (4 px .95, 4 px .45), clipped to x0..x1."""
    if x1 - x0 < 0.5:
      return
    strong, weak = self._sc((255, 165, 37, 242)), self._sc((255, 165, 37, 115))
    rl.draw_rectangle_rec(rl.Rectangle(x0, y, x1 - x0, h), rl.Color(*weak))
    rl.rl_check_render_batch_limit(int((x1 - x0) / 8.0 + 3) * 6)
    rl.rl_begin(rl.RL_TRIANGLES)
    sx = x0 - h
    while sx < x1:
      quad = [(max(x0, min(x1, sx)), y + h), (max(x0, min(x1, sx + 4.0)), y + h),
              (max(x0, min(x1, sx + 4.0 + h)), y), (max(x0, min(x1, sx + h)), y)]
      if quad[1][0] > quad[0][0] or quad[2][0] > quad[3][0]:
        _emit_tri(quad[0], quad[1], quad[2], strong, strong, strong)
        _emit_tri(quad[0], quad[2], quad[3], strong, strong, strong)
      sx += 8.0
    rl.rl_end()

  def _sc_card(self, x, top, card) -> None:
    y = _oy(top)
    self._l3_soft_rounded(x, y, S.CARD_W, S.CARD_H, S.CARD_R, fill=self._sc(S.CARD), line=self._sc(S.CARD_LINE),
                          line_w=1.0)
    ix = x + S.CARD_PAD_X
    self._sc_text(card.label, ix, y + S.CARD_PAD_TOP + S.line_h(S.CARD_LABEL) * 0.5, S.CARD_LABEL, S.MUTED)
    base = top + S.baseline(S.CARD_VALUE_TOP, S.CARD_VALUE, S.CARD_VALUE)
    ink = S.FAINT if card.empty else (S.AMBER if card.hit else L3.WHITE)
    w = self._sc_base(card.value, ix, base, S.CARD_VALUE, ink)
    if card.unit:
      self._sc_base(card.unit, ix + w + 3.0, base, S.CARD_UNIT, S.FAINT)
    bar_w = S.CARD_W - 2.0 * S.CARD_PAD_X
    by = y + S.CARD_BAR_TOP
    self._l2_rounded(ix, by, bar_w, S.CARD_BAR_H, S.CARD_BAR_H * 0.5, fill=self._sc(S.TRACK))
    self._sc_bar(ix, by, bar_w, S.CARD_BAR_H, card.bar, card.bar_color)
    if card.used is not None:
      self._sc_hatch(ix + bar_w * card.used[0], ix + bar_w * card.used[1], by, S.CARD_BAR_H)

  def _sc_cards(self, cards, delay) -> None:
    x0 = S.CARDS_RIGHT - S.CARDS_W
    for i, card in enumerate(cards):
      with self._sc_item(delay + 0.07 * i) as visible:
        if visible:
          self._sc_card(x0 + (i % 2) * (S.CARD_W + S.CARD_GAP), S.CARDS_TOP + (i // 2) * (S.CARD_H + S.CARD_GAP), card)

  def _sc_big(self, label, value, unit, unit_size, unit_raise=0.0, unit_gap=6.0, empty=False, dy=0.0) -> float:
    self._sc_text(label, S.LEFT_X, _oy(S.BIG_TOP + dy + S.line_h(S.BIG_LABEL_SIZE) * 0.5), S.BIG_LABEL_SIZE, S.MUTED)
    w = self._sc_base(value, S.LEFT_X, S.BIG_BASELINE + dy, S.BIG_SIZE, S.FAINT if empty else L3.WHITE,
                      spacing=S.BIG_SPACING)
    if unit and not empty:
      self._sc_base(unit, S.LEFT_X + w + unit_gap, S.BIG_BASELINE + dy - unit_raise, unit_size, S.MUTED,
                    spacing=-0.01 if unit_raise == 0.0 else 0.0)
    return w

  # --- welcome -------------------------------------------------------------------------------------------------------
  def _sc_welcome(self, data) -> None:
    self._sc_fill(L3.BG)
    self._sc_glow(S.GLOW_WARM)
    with self._sc_item(0.0, rise=False):
      self._sc_clock()
    outside = data.outside_c
    icy = outside is not None and outside <= S.ICE_C
    dy = S.welcome_dy(icy)
    with self._sc_item(0.10):
      if outside is None:
        self._sc_big("바깥 기온", "—", "", 0.0, empty=True, dy=dy)
      else:
        self._sc_big("바깥 기온", S.temp_text(outside), "°", S.DEGREE_SIZE, S.DEGREE_RAISE, 4.0, dy=dy)
    if icy:
      with self._sc_item(0.26):
        self._sc_pill(S.LEFT_X, S.PILL_TOP + dy, "노면이 얼었을 수 있어요", S.PILL_ICE_BG, S.PILL_ICE_INK, icon="ice")
    with self._sc_item(0.16):
      self._sc_text(S.date_text(data.epoch_s), S.CENTER_X, _oy(S.HELLO_D_CY + dy), S.HELLO_SMALL, S.MUTED, anchor="center")
    with self._sc_item(0.22):
      self._sc_text(S.greeting(data.epoch_s), S.CENTER_X, _oy(S.HELLO_H1_CY + dy), S.HELLO_H1, L3.WHITE, "semibold",
                    anchor="center", spacing=S.HELLO_H1_SPACING)
    if data.door_open:
      with self._sc_item(0.30):
        text = "문이 열려 있어요"
        text_w = self._l3_measure(text, S.HELLO_SMALL, "regular", -0.02)[0]
        x = S.CENTER_X - (S.DOOR_DOT + S.DOOR_GAP + text_w) * 0.5
        cy = _oy(S.HELLO_S_CY + dy)
        self._sc_dot(x + S.DOOR_DOT * 0.5, cy, S.DOOR_DOT, S.AMBER)
        self._sc_text(text, x + S.DOOR_DOT + S.DOOR_GAP, cy, S.HELLO_SMALL, S.MUTED)
    self._sc_cards(data.cards, 0.30)

  # --- summary -------------------------------------------------------------------------------------------------------
  def _sc_summary(self, data) -> None:
    self._sc_fill(L3.BG)
    self._sc_glow(S.GLOW_GREEN)
    with self._sc_item(0.0, rise=False):
      self._sc_clock()
    with self._sc_item(0.10):
      self._sc_big("달린 거리", S.distance_text(data.distance_km), "km", S.UNIT_SIZE)
    if data.op_percent > 0:
      with self._sc_item(0.26):
        self._sc_pill(S.LEFT_X, S.PILL_TOP, f"오픈파일럿 {data.op_percent}%", S.PILL_GREEN_BG, S.PILL_GREEN_INK)
    times = []
    if data.started_s is not None:
      times.append(f"{S.clock12(data.started_s)} 출발")
    if data.ended_s is not None:
      times.append(f"{S.clock12(data.ended_s)} 도착")
    times.append(S.minutes_text(data.duration_s))
    with self._sc_item(0.16):
      self._sc_text(" · ".join(times), S.CENTER_X, _oy(S.HELLO_D_CY), S.HELLO_SMALL, S.MUTED, anchor="center")
    with self._sc_item(0.22):
      self._sc_text("수고하셨어요", S.CENTER_X, _oy(S.HELLO_H1_CY), S.HELLO_H1, L3.WHITE, "semibold", anchor="center",
                    spacing=S.HELLO_H1_SPACING)
    m, w, b = S.MUTED, L3.WHITE, "semibold_num"
    runs = [("평균 ", m, "regular", -0.02), (f"{data.avg_kph:.0f}", w, b, -0.01), (" km/h · 최고 ", m, "regular", -0.02),
            (f"{data.max_kph:.0f}", w, b, -0.01), (" km/h · 멈춘 시간 ", m, "regular", -0.02),
            (f"{int(data.stopped_s // 60)}", w, b, -0.01), ("분", m, "regular", -0.02)]
    if data.idle_s >= 60.0:
      runs += [(" · 공회전 ", m, "regular", -0.02), (f"{int(data.idle_s // 60)}", w, b, -0.01), ("분", m, "regular", -0.02)]
    with self._sc_item(0.30):
      self._sc_runs(runs, S.CENTER_X, _oy(S.HELLO_S_CY), S.HELLO_SMALL)
    self._sc_cards(data.cards, 0.30)

  # --- park ----------------------------------------------------------------------------------------------------------
  def _sc_park(self, state, data, view) -> None:
    media = state.phone_media if state is not None else None
    title = (media.title or "").strip() if media is not None else ""
    artist = (media.artist or "").strip() if media is not None else ""
    has_song = bool(title or artist)
    now = time.monotonic()
    sc = self._sc_screen
    mixer = self.__dict__.get("_sc_mixer")
    if mixer is None or sc.t < self.__dict__.get("_sc_park_t", -1.0):   # a new park screen
      mixer = self._sc_mixer = S.MusicMix()
      self.__dict__.pop("_sc_track", None)
    self._sc_park_t = sc.t
    mix = mixer.update(has_song, bool(has_song and media.is_playing), now)

    # the backdrop: slow drifting light, under the song's art while one plays
    self._sc_fill(L3.BG)
    if mix < 0.999:
      saved = self._sc_alpha
      self._sc_alpha = self._sc_bg * (1.0 - mix)
      self._sc_ambient(now)
      self._sc_alpha = saved
    bg = None
    if has_song and mix > 0.001:
      bg, prev, xf = self._sc_art_texture(media)
      if prev is not None:
        self._sc_bg_region(0.0, 0.0, L3.DESIGN_W, L3.PANEL_H, mix, prev)
      if bg is not None:
        self._sc_bg_region(0.0, 0.0, L3.DESIGN_W, L3.PANEL_H, mix * (xf if prev is not None else 1.0), bg)
    with self._sc_item(0.0, rise=False):
      self._sc_status_row(state)

    # the song and the clock take turns rather than lie over each other: one goes in the first half of the change
    # while the light behind shifts, the other rises in the second
    song_a = S.ease_in_out_sine((mix - 0.45) / 0.55)
    clock_a = S.ease_in_out_sine((0.55 - mix) / 0.55)
    if has_song and song_a > 0.001:
      with self._sc_item(0.08, extra=song_a, extra_dy=(1.0 - song_a) * 10.0) as visible:
        if visible:
          self._sc_cover(media)
      self._sc_meta(media, title, artist, bg, now, 0.16, song_a)
    if clock_a > 0.001:
      with self._sc_item(0.12, extra=clock_a, extra_dy=(1.0 - clock_a) * 10.0) as visible:
        if visible:
          self._sc_idle(media if has_song else None)

    # the right: one hairline, then how long in P and the fuel burned idling
    with self._sc_item(0.26):
      rl.draw_rectangle_rec(rl.Rectangle(S.FIGS_RIGHT - S.FIGS_W, _oy(S.FIGS_TOP), 1.0, S.FIGS_BOTTOM - S.FIGS_TOP),
                            rl.Color(*self._sc(S.PARK_HAIRLINE)))
      fx = S.FIGS_X
      self._sc_text("P · 주차한 지", fx, _oy(S.FIG1_LABEL_CY), S.FIG_LABEL, S.PARK_LABEL)
      x = fx
      for text, big in S.parked_parts(data.parked_s):
        if big:
          x += self._sc_base(text, x, S.FIG1_BASELINE, S.FIG_VALUE, L3.WHITE, spacing=-0.03)
        else:
          x += 6.0 + self._sc_base(text, x + 6.0, S.FIG1_BASELINE, S.FIG_UNIT, S.PARK_LABEL, "regular", 0.0)
      if data.since_s is not None:
        self._sc_base(f"{S.clock12(data.since_s)}부터", x + 14.0, S.FIG1_BASELINE, S.FIG_NOTE, S.PARK_SMALL, "regular",
                      0.0)
    with self._sc_item(0.34):
      self._sc_text("공회전으로 쓴 연료", fx, _oy(S.FIG2_LABEL_CY), S.FIG_LABEL, S.PARK_LABEL)
      if data.idle_l is None:
        self._sc_base("—", fx, S.FIG2_BASELINE, S.FIG_VALUE, S.FAINT, spacing=-0.03)
      else:
        w = self._sc_base(S.litres_text(data.idle_l), fx, S.FIG2_BASELINE, S.FIG_VALUE, L3.WHITE, spacing=-0.03)
        w += 6.0 + self._sc_base("L", fx + w + 6.0, S.FIG2_BASELINE, S.FIG_UNIT, S.PARK_LABEL, "regular", 0.0)
        if data.idle_lph is not None:
          self._sc_base(f"시간당 {data.idle_lph:.1f} L", fx + w + 14.0, S.FIG2_BASELINE, S.FIG_NOTE, S.PARK_SMALL,
                        "regular", 0.0)

  def _sc_ambient(self, now: float) -> None:
    """Soft coloured light drifting slowly behind the clock (minutes per loop, so it reads as still at a glance)."""
    for blob in S.AMBIENT_BLOBS:
      color, alpha, rx, ry = blob[0], blob[1], blob[2], blob[3]
      cx, cy = S.ambient_centre(blob, now)
      c = (color[0], color[1], color[2], 255)
      stops = ((0.0, self._sc(L3.with_alpha(c, alpha))), (0.45, self._sc(L3.with_alpha(c, alpha * 0.5))),
               (1.0, L3.with_alpha(c, 0.0)))
      self._l3_radial(cx, _oy(cy), rx, ry, stops, 0.0, 360.0, segments=48)

  def _sc_cover(self, media) -> None:
    x, y, size = S.COVER_X, _oy(S.COVER_Y), S.COVER
    for i, spread in enumerate((60.0, 44.0, 30.0, 18.0, 9.0, 3.0)):   # box-shadow 0 30px 70px rgba(0,0,0,.6)
      self._l2_rounded(x - spread, y + 30.0 - spread * 0.6, size + 2 * spread, size + 2 * spread * 0.9,
                       S.COVER_R + spread, fill=self._sc((0, 0, 0, 10 + 7 * i)))
    cover, prev, xf = self._sc_cover_texture(media)
    dst = rl.Rectangle(x, y, size, size)
    if prev is not None:
      rl.draw_texture_pro(prev, rl.Rectangle(0, 0, prev.width, prev.height), dst, rl.Vector2(0, 0), 0.0,
                          rl.Color(*self._sc(L3.WHITE)))
    if cover is not None:
      tint = self._sc(L3.with_alpha(L3.WHITE, xf if prev is not None else 1.0))
      rl.draw_texture_pro(cover, rl.Rectangle(0, 0, cover.width, cover.height), dst, rl.Vector2(0, 0), 0.0,
                          rl.Color(*tint))
    elif prev is None:
      self._l2_rounded(x, y, size, size, S.COVER_R, fill=self._sc((30, 36, 48, 255)))
    self._l2_rounded(x, y, size, size, S.COVER_R, line=self._sc(S.PARK_COVER_LINE), line_width=1.0)

  def _sc_meta(self, media, title, artist, bg, now, delay, mix) -> None:
    """The song's label, title, artist and progress; a new song's rise in as the last one's drift away."""
    key = (title, artist)
    track = self.__dict__.get("_sc_track")
    if track is None:
      track = {"key": key, "prev": None, "since": -1e9, "start": now}
    elif track["key"] != key:
      track = {"key": key, "prev": track["media"], "since": now, "start": now + 0.35}
    track["media"] = media
    self._sc_track = track
    k = now - track["since"]
    if track["prev"] is not None and k < 0.45:
      old = track["prev"]
      with self._sc_item(delay, extra=mix * (1.0 - S.ease_in_out_sine(k / 0.4)),
                         extra_dy=-8.0 * S.ease_in_quad(k / 0.4)) as visible:
        if visible:
          self._sc_meta_body(old, (old.title or "").strip(), (old.artist or "").strip(), bg, 0.0)
    come = (k - 0.35) / S.ITEM_IN_S
    with self._sc_item(delay, extra=mix * S.ease_in_out_sine(come),
                       extra_dy=S.ITEM_RISE * (1.0 - S.ease_out_cubic(come))) as visible:
      if visible:
        self._sc_meta_body(media, title, artist, bg, max(0.0, now - track["start"]))

  def _sc_meta_body(self, media, title, artist, bg, t) -> None:
    label = "지금 재생 중" if media.is_playing else "잠시 멈춤"
    self._sc_text(label, S.META_X, _oy(S.META_LABEL_CY), S.META_LABEL, S.PARK_LABEL)
    self._sc_marquee(title, _oy(S.META_TITLE_CY), S.META_TITLE, L3.WHITE, "semibold", S.META_TITLE_SPACING,
                     S.MARQUEE_TITLE_PX_S, t, bg)
    self._sc_marquee(artist, _oy(S.META_ARTIST_CY), S.META_ARTIST, S.PARK_ARTIST, "regular", -0.02,
                     S.MARQUEE_ARTIST_PX_S, t, bg)
    pos = S.media_position_ms(media, time.time() * 1000.0)
    if pos is None:
      return
    by = _oy(S.META_BAR_TOP)
    self._l2_rounded(S.META_X, by, S.META_BAR_W, S.META_BAR_H, 3.0, fill=self._sc(S.PARK_TRACK))
    frac = pos[0] / pos[1]
    if frac * S.META_BAR_W >= 0.5:
      rl.draw_rectangle_rec(rl.Rectangle(S.META_X, by, S.META_BAR_W * frac, S.META_BAR_H), rl.Color(*self._sc(L3.WHITE)))
    cy = _oy(S.META_TIME_CY)
    self._sc_text(S.mmss(pos[0]), S.META_X, cy, S.META_TIME, S.PARK_SMALL, "semibold_num", spacing=-0.01)
    self._sc_text(S.mmss(pos[1]), S.META_X + S.META_BAR_W, cy, S.META_TIME, S.PARK_SMALL, "semibold_num",
                  anchor="right", spacing=-0.01)

  def _sc_idle(self, media) -> None:
    """No song playing: the date on the figures' label row (and, for a paused song, a pause mark and its name beside it)
    and a large clock under it whose baseline is level with the last figure's."""
    epoch = self._l3_epoch()
    x, cy = S.LEFT_X, _oy(S.FIG1_LABEL_CY)
    x_name = x + self._sc_text(S.date_text(epoch), x, cy, S.FIG_LABEL, S.MUTED) + S.IDLE_PAUSE_GAP
    if media is not None:
      name = " · ".join(p for p in ((media.title or "").strip(), (media.artist or "").strip()) if p)
      if name:
        for bx in (x_name, x_name + S.PAUSE_BAR_W + S.PAUSE_GAP):
          self._l2_rounded(bx, cy - S.PAUSE_BAR_H * 0.5, S.PAUSE_BAR_W, S.PAUSE_BAR_H, 1.5, fill=self._sc(S.MUTED))
        x_text = x_name + 2.0 * S.PAUSE_BAR_W + S.PAUSE_GAP + S.IDLE_NAME_GAP
        name = self._sc_fit(name, S.FIG_LABEL, "regular", -0.02, S.IDLE_NAME_RIGHT - x_text)
        self._sc_text(name, x_text, cy, S.FIG_LABEL, S.MUTED)
    cx = x + S.IDLE_CLOCK_NUDGE
    w = self._sc_base(S.clock12(epoch), cx, S.FIG2_BASELINE, S.IDLE_CLOCK_SIZE, L3.WHITE, spacing=S.IDLE_CLOCK_SPACING)
    self._sc_base(S.ampm(epoch), cx + w + S.IDLE_AMPM_GAP, S.FIG2_BASELINE, S.IDLE_AMPM, S.MUTED, "regular", -0.02)

  def _sc_bg_region(self, x, y, w, h, alpha, texture) -> None:
    """The park backdrop over a box (the whole panel, or a marquee's fading end drawn back over its text)."""
    if w <= 0.0 or h <= 0.0 or alpha <= 0.0:
      return
    if texture is None:
      rl.draw_rectangle_rec(rl.Rectangle(x, y, w, h), rl.Color(*self._sc(L3.with_alpha(L3.BG, alpha))))
      return
    tw, th = float(texture.width), float(texture.height)
    src = rl.Rectangle(x / L3.DESIGN_W * tw, y / L3.PANEL_H * th, w / L3.DESIGN_W * tw, h / L3.PANEL_H * th)
    rl.draw_texture_pro(texture, src, rl.Rectangle(x, y, w, h), rl.Vector2(0, 0), 0.0,
                        rl.Color(*self._sc((255, 255, 255, int(round(255 * alpha))))))

  def _sc_marquee(self, text, cy, size, color, weight, spacing, speed, t, bg) -> None:
    if not text:
      return
    x, box = S.META_X, S.META_W
    width = self._sc_width(text, size, weight, spacing)
    m = S.marquee(width, box, size, speed, t)
    if m is None:
      self._sc_text(text, x, cy, size, color, weight, spacing=spacing)
      return
    offset, left_fade, right_fade = m
    line_h = size * 1.3
    top = cy - line_h * 0.5
    sx, sy = self._l3_scale
    y0 = top + self._sc_dy
    rl.begin_scissor_mode(int(round(x * sx)), int(round(y0 * sy)), int(round(box * sx)), int(round(line_h * sy)))
    try:
      self._sc_text(text, x + offset, cy, size, color, weight, spacing=spacing)
      self._sc_text(text, x + offset + width + S.marquee_gap(size), cy, size, color, weight, spacing=spacing)
      # the mask: the backdrop drawn back over both ends, opaque at the edge and clear a fade's width in. The strips
      # sample the backdrop where they sit on the panel, so they move back by the group's lift
      saved = self._sc_alpha
      self._sc_alpha = self._sc_bg
      steps = 10
      try:
        for fade, left in ((left_fade, True), (right_fade, False)):
          if fade <= 0.5:
            continue
          step = fade / steps
          for i in range(steps):
            opacity = S.mask_opacity((i + 0.5) / steps)
            sx0 = x + i * step if left else x + box - (i + 1) * step
            self._sc_strip(sx0, top, step + 0.5, line_h, (1.0 - opacity) * (saved / max(self._sc_bg, 1e-3)), bg)
      finally:
        self._sc_alpha = saved
    finally:
      rl.end_scissor_mode()

  def _sc_strip(self, x, y, w, h, alpha, texture) -> None:
    """A piece of the backdrop at (x, y + the group's lift) drawn at (x, y) in the lifted group."""
    dy = self._sc_dy
    if texture is None:
      self._sc_bg_region(x, y, w, h, alpha, None)
      return
    tw, th = float(texture.width), float(texture.height)
    py = y + dy
    src = rl.Rectangle(x / L3.DESIGN_W * tw, py / L3.PANEL_H * th, w / L3.DESIGN_W * tw, h / L3.PANEL_H * th)
    rl.draw_texture_pro(texture, src, rl.Rectangle(x, y, w, h), rl.Vector2(0, 0), 0.0,
                        rl.Color(*self._sc((255, 255, 255, int(round(255 * max(0.0, min(1.0, alpha))))))))

  # --- album art textures --------------------------------------------------------------------------------------------
  def _sc_art_image(self, media):
    try:
      from cluster_renderer import decode_phone_media_art_base64
    except ModuleNotFoundError:
      from openpilot.selfdrive.carrot.cluster.cluster_renderer import decode_phone_media_art_base64
    image, _error = self._load_phone_media_art_image(decode_phone_media_art_base64(media.art_base64), media.art_mime)
    return image if self._is_image_valid(image) else None

  def _sc_unload(self, texture) -> None:
    if texture is None:
      return
    flush = getattr(rl, "rl_draw_render_batch_active", None)
    if flush is not None:
      flush()
    try:
      rl.unload_texture(texture)
    except Exception:
      pass

  def _sc_cached(self, key, media, build):
    """(texture, the previous song's still fading out or None, how far this one has come in 0..1) for media's art."""
    art = media.art_base64 if media is not None else ""
    if not art:
      return None, None, 1.0
    now = time.monotonic()
    art_hash = media.art_hash or str(hash(art))
    entry = self.__dict__.get(key)   # (hash, texture, previous texture, since)
    if entry is None or entry[0] != art_hash:
      texture = None
      try:
        texture = build(media)
      except Exception as exc:
        print(f"cluster screen {key} failed: {exc}")
      keep = entry is not None and entry[1] is not None and self._sc_screen.t > 1.0
      if entry is not None:
        self._sc_unload(entry[2])
        if not keep:
          self._sc_unload(entry[1])
      entry = (art_hash, texture, entry[1] if keep else None, now)
      self.__dict__[key] = entry
    _hash, texture, prev, since = entry
    xf = (now - since) / S.TRACK_XF_S
    if prev is not None and xf >= 1.0:
      self._sc_unload(prev)
      prev = None
      self.__dict__[key] = (_hash, texture, None, since)
    return texture, prev, S.ease_in_out_sine(xf)

  def _sc_cover_texture(self, media):
    def build(media):
      image = self._sc_art_image(media)
      if image is None:
        return None
      try:
        side = int(S.COVER)
        rl.image_resize(image, side, side)
        self._apply_rounded_image_alpha(image, int(S.COVER_R))
        texture = rl.load_texture_from_image(image)
      finally:
        rl.unload_image(image)
      if not self._is_texture_valid(texture):
        return None
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      return texture
    return self._sc_cached("_sc_cover_cache", media, build)

  def _sc_art_texture(self, media):
    def build(media):
      import numpy as np
      image = self._sc_art_image(media)
      if image is None:
        return None
      try:
        side = 256
        rl.image_resize(image, side, side)
        if image.format != rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8:
          rl.image_format(image, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
        pixels = np.frombuffer(rl.ffi.buffer(image.data, side * side * 4), dtype=np.uint8).reshape(side, side, 4)
        rgba = S.art_background(pixels[..., :3].astype(np.float32) / 255.0)
      finally:
        rl.unload_image(image)
      out = rl.gen_image_color(rgba.shape[1], rgba.shape[0], rl.Color(0, 0, 0, 255))
      try:
        rl.ffi.memmove(out.data, rgba.tobytes(), rgba.size)
        texture = rl.load_texture_from_image(out)
      finally:
        rl.unload_image(out)
      if not self._is_texture_valid(texture):
        return None
      rl.set_texture_filter(texture, rl.TextureFilter.TEXTURE_FILTER_BILINEAR)
      rl.set_texture_wrap(texture, rl.TextureWrap.TEXTURE_WRAP_CLAMP)
      return texture
    return self._sc_cached("_sc_art_cache", media, build)
