"""Three quick taps on the road view bookmark the moment, on every comma (mici/layouts/main.py, layouts/main.py)."""
from collections import deque
from collections.abc import Callable, Iterable
from typing import Any, NamedTuple

from openpilot.system.ui.lib.application import MousePos, MouseEvent

TAPS = 3
SPAN_S = 1.0         # from the first touch to the third
TAP_S = 0.5          # a longer touch is a press
AGAIN_S = 0.5        # a tap this soon after the three belongs to them
QUICK_S = 0.25       # from touch to touch: nobody aims at a button that came up this soon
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
    self._last: tuple[float, float] | None = None     # when the last tap that counted began and ended
    self._made = False
    self.before: Any = None      # what update() was given with the first tap of the three

  def first(self, press: MouseEvent) -> Tap | None:
    """The first of the taps that this press goes on with too soon to be aimed at what the last one brought up."""
    if press.slot != 0 or self._last is None or press.t - self._last[0] > QUICK_S:
      return None
    return next((tap for tap in self._taps if press.t - tap.start <= SPAN_S), None)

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
        self._last = (event.t if event.left_pressed else self._last[0], event.t)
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
          self._last, self._down = (start, event.t), None
          if len(self._taps) == TAPS and self._taps[-1].start - self._taps[0].start <= SPAN_S:
            self.before = self._taps[0].before
            self._taps.clear()
            self._made = made = True
    return made
