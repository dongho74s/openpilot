"""Three quick taps on the road view bookmark the moment, on every comma (mici/layouts/main.py, layouts/main.py)."""
from collections import deque
from collections.abc import Callable, Iterable
from typing import Any, NamedTuple

from openpilot.system.ui.lib.application import MousePos, MouseEvent

TAPS = 3
SPAN_S = 1.0         # from the first touch to the third
TAP_S = 0.5          # a longer touch is a press
AGAIN_S = 0.5        # a tap this soon after the last one, at the same place, is another of the same
MOVE_SHARE = 0.06    # of the screen's width: further than this is a swipe. A finger in a moving car does not hold still


class Tap(NamedTuple):
  pos: MousePos
  start: float
  before: Any


class TripleTap:
  def __init__(self, width: float):
    self._reach = MOVE_SHARE * width
    self._taps: deque[Tap] = deque(maxlen=TAPS)
    self._down: Tap | None = None
    self._last: tuple[MousePos, float] | None = None     # where and when the last tap that counted ended
    self._made = False
    self.before: Any = None      # what update() was given with the first tap of the three

  def follows(self, press: MouseEvent) -> bool:
    """A press that goes on with the taps so far, not one for a button that came up there: soon after the last one, or the
    third within the time, and at the same place."""
    if self._last is None:
      return False
    third = len(self._taps) >= TAPS - 1 and press.t - self._taps[1 - TAPS].start <= SPAN_S
    pos = self._last[0]
    return (third or press.t - self._last[1] <= AGAIN_S) and max(abs(press.pos.x - pos.x), abs(press.pos.y - pos.y)) <= self._reach

  def extra(self, t: float) -> bool:
    """A tap at this time only goes on with three that already made a bookmark."""
    return self._made and self._last is not None and t - self._last[1] <= AGAIN_S

  def _reset(self) -> None:
    self._taps.clear()
    self._down = self._last = None

  def update(self, events: Iterable[MouseEvent], allowed: Callable[[MouseEvent], bool], before: Any = None) -> bool:
    """True with the end of the third tap. allowed: whether this press is on the road view."""
    made = False
    for event in events:
      if event.slot != 0:
        continue
      if self.extra(event.t):
        self._last = (event.pos, event.t)
      elif event.left_pressed:
        self._made = False
        if self._down is not None or not allowed(event):
          self._reset()
        if allowed(event):
          self._down = Tap(event.pos, event.t, before)
      elif self._down is not None:
        pos, start, _ = self._down
        if max(abs(event.pos.x - pos.x), abs(event.pos.y - pos.y)) > self._reach or event.t - start > TAP_S:
          self._reset()     # swiped or held
        elif event.left_released:
          self._taps.append(self._down)
          self._last, self._down = (event.pos, event.t), None
          if len(self._taps) == TAPS and self._taps[-1].start - self._taps[0].start <= SPAN_S:
            self.before = self._taps[0].before
            self._taps.clear()
            self._made = made = True
    return made
