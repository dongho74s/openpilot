#!/usr/bin/env python3
import pyray as rl
import select
import sys

from openpilot.common.basedir import BASEDIR
from openpilot.common.network_info import start_ip_monitor, label_with_port
from openpilot.system.ui.boot_scene import FrontScene, RoadScene
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.text import wrap_text
from openpilot.system.ui.widgets import Widget

# Constants
if gui_app.big_ui():
  MARGIN_H = 100
  FONT_SIZE = 72
  LINE_HEIGHT = 84
  IP_FONT_SIZE = 56
  IP_TOP_MARGIN = 36
  STATUS_FONT_SIZE = 44
  BOTTOM_MARGIN = 34
else:
  MARGIN_H = 24
  FONT_SIZE = 24
  LINE_HEIGHT = 28
  IP_FONT_SIZE = 24
  IP_TOP_MARGIN = 8
  STATUS_FONT_SIZE = 20
  BOTTOM_MARGIN = 6
RECOVERY_PORT = 6999


def clamp(value, min_value, max_value):
  return max(min(value, max_value), min_value)


def fit_single_line(text: str, font: rl.Font, font_size: float, max_width: float) -> str:
  text = " ".join(text.split())
  if not text:
    return ""
  if rl.measure_text_ex(font, text, font_size, 0.0).x <= max_width:
    return text

  suffix = "..."
  lo, hi = 0, len(text)
  while lo < hi:
    mid = (lo + hi + 1) // 2
    candidate = text[:mid].rstrip() + suffix
    if rl.measure_text_ex(font, candidate, font_size, 0.0).x <= max_width:
      lo = mid
    else:
      hi = mid - 1
  return text[:lo].rstrip() + suffix


class Spinner(Widget):
  def __init__(self):
    super().__init__()
    self._scene = (RoadScene if gui_app.big_ui() else FrontScene)(gui_app.width, gui_app.height)
    self._progress: int | None = None
    self._status_line = ""
    self._wrapped_lines: list[str] = []
    start_ip_monitor()
    
  def set_text(self, text: str) -> None:
    text = text.strip()
    if text.isdigit():
      self._progress = clamp(int(text), 0, 100)
      self._wrapped_lines = []
    else:
      self._status_line = text
      if self._progress is None:
        self._wrapped_lines = wrap_text(text, FONT_SIZE, gui_app.width - MARGIN_H)

  def _render(self, rect: rl.Rectangle):
    self._scene.render(rect, self._progress)

    font = gui_app.font(FontWeight.PRETENDARD)
    draw_text_ex = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)

    # Recovery IP label at top-center.
    ip_label = label_with_port(RECOVERY_PORT)
    ip_size = IP_FONT_SIZE * FONT_SCALE
    ip_width = rl.measure_text_ex(font, ip_label, ip_size, 0.0).x
    draw_text_ex(font, ip_label, rl.Vector2(round(rect.x + (rect.width - ip_width) / 2), rect.y + IP_TOP_MARGIN),
                 ip_size, 0.0, rl.Color(200, 205, 214, 235))

    if self._progress is not None:
      # One line along the bottom: what is being built on the left, the percentage on the right.
      size = STATUS_FONT_SIZE * FONT_SCALE
      left, right = rect.x + MARGIN_H / 2, rect.x + rect.width - MARGIN_H / 2
      percent = f"{self._progress}%"
      percent_size = rl.measure_text_ex(font, percent, size, 0.0)
      y = round(rect.y + rect.height - BOTTOM_MARGIN - percent_size.y)
      draw_text_ex(font, percent, rl.Vector2(round(right - percent_size.x), y), size, 0.0, rl.WHITE)
      status = fit_single_line(self._status_line, font, size, right - left - percent_size.x - MARGIN_H / 2)
      if status:
        draw_text_ex(font, status, rl.Vector2(round(left), y), size, 0.0, rl.Color(150, 158, 172, 255))
    elif self._wrapped_lines:
      height = len(self._wrapped_lines) * LINE_HEIGHT
      top = max(rect.y + rect.height - BOTTOM_MARGIN - height, rect.y)
      # Keep the message readable where it runs over the car.
      shade = LINE_HEIGHT
      rl.draw_rectangle_gradient_v(int(rect.x), int(top - shade), int(rect.width), int(shade), rl.Color(0, 0, 0, 0), rl.Color(0, 0, 0, 200))
      rl.draw_rectangle(int(rect.x), int(top), int(rect.width), int(rect.y + rect.height - top), rl.Color(0, 0, 0, 200))
      for i, line in enumerate(self._wrapped_lines):
        text_size = measure_text_cached(gui_app.font(), line, FONT_SIZE)
        rl.draw_text_ex(gui_app.font(), line, rl.Vector2(rect.x + (rect.width - text_size.x) / 2, top + i * LINE_HEIGHT),
                        FONT_SIZE, 0.0, rl.WHITE)


def _read_stdin():
  """Non-blocking read of available lines from stdin."""
  lines = []
  while True:
    rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
    if not rlist:
      break
    line = sys.stdin.readline().strip()
    if line == "":
      break
    lines.append(line)
  return lines


def main():
  # The source-build spinner starts before SCons has generated every font atlas.
  # Loading only these fonts avoids generating the large CJK atlases in parallel
  # with the build.
  gui_app.init_window("Spinner", font_weights=(FontWeight.NORMAL, FontWeight.PRETENDARD))
  spinner = Spinner()
  for _ in gui_app.render():
    text_list = _read_stdin()
    for text in text_list:
      spinner.set_text(text)

    spinner.render(rl.Rectangle(0, 0, gui_app.width, gui_app.height))


if __name__ == "__main__":
  main()
