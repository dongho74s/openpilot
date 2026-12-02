"""Display-only GM hold session and its hand-off to the electric parking brake (Traverse).

Ported from the Wayon sunnypilot tracker (selfdrive/car/auto_hold_session.py), asked for by the user
("wayon sunnypilot처럼 오토홀드 타이머 및 사이드브레이크로 전환됨"):
- a session starts when the car holds at a standstill in a drivable gear without gas, survives a hold signal
  gap of up to 2 s, and ends on gas, leaving the gear, moving (> 0.5 m/s) or a longer signal loss;
- expectedProgress = elapsed / 120 s, the usual time GM hands a hydraulic hold to the parking brake;
- when the parking brake closes during a session the timer freezes and epbTransferred is true for 4 s.
The parking brake is carState.parkingBrake (BCMGeneralPlatformStatus ParkBrakeSwActive). On the Traverse it is the
EPB state itself: in 11 EPBStatus 0x230 EPBClosed changes on the comma's drives (2026-12-02) it followed within 0.05 s
every time, so the Wayon 0x230 parser is not needed. Never used for control; every hold decision is unchanged.
"""
from dataclasses import dataclass

AUTO_HOLD_EPB_EXPECTED_SECONDS = 120.0
AUTO_HOLD_SIGNAL_GRACE_SECONDS = 2.0
AUTO_HOLD_TRANSFER_VISIBLE_SECONDS = 4.0
AUTO_HOLD_RELEASE_SPEED_MS = 0.5


@dataclass(frozen=True)
class AutoHoldSessionState:
  active: bool
  elapsed_s: float
  expected_progress: float
  epb_transferred: bool


class AutoHoldSessionTracker:
  def __init__(self):
    self.reset()

  def reset(self):
    self._active = False
    self._started_at = 0.0
    self._last_hold_seen_at = 0.0
    self._last_elapsed_s = 0.0
    self._epb_transferred_at: float | None = None

  def update(self, now: float, *, hold_requested: bool, epb_closed: bool, speed_ms: float, gas_pressed: bool,
             drivable_gear: bool) -> AutoHoldSessionState:
    now = max(0.0, float(now))
    if self._active and epb_closed:
      self._last_elapsed_s = max(0.0, now - self._started_at)
      self._active = False
      self._epb_transferred_at = now
    elif self._active:
      if hold_requested:
        self._last_hold_seen_at = now
      released = gas_pressed or not drivable_gear or speed_ms > AUTO_HOLD_RELEASE_SPEED_MS
      signal_expired = not hold_requested and now - self._last_hold_seen_at > AUTO_HOLD_SIGNAL_GRACE_SECONDS
      if released or signal_expired:
        self.reset()
    elif hold_requested and not epb_closed and drivable_gear and not gas_pressed:
      self._active = True
      self._started_at = now
      self._last_hold_seen_at = now
      self._last_elapsed_s = 0.0
      self._epb_transferred_at = None

    elapsed_s = max(0.0, now - self._started_at) if self._active else self._last_elapsed_s
    progress = min(1.0, elapsed_s / AUTO_HOLD_EPB_EXPECTED_SECONDS)
    epb_transferred = False
    if self._epb_transferred_at is not None:
      epb_transferred = max(0.0, now - self._epb_transferred_at) <= AUTO_HOLD_TRANSFER_VISIBLE_SECONDS
      if not epb_transferred:
        self._epb_transferred_at = None
        self._last_elapsed_s = 0.0
        elapsed_s = progress = 0.0
    return AutoHoldSessionState(self._active, elapsed_s, progress, epb_transferred)


def fill_auto_hold_session(msg, state: AutoHoldSessionState | None, valid: bool) -> None:
  msg.valid = bool(valid and state is not None)
  msg.active = bool(msg.valid and state.active)
  msg.elapsedS = float(state.elapsed_s) if msg.valid else 0.0
  msg.expectedProgress = float(state.expected_progress) if msg.valid else 0.0
  msg.epbTransferred = bool(msg.valid and state.epb_transferred)
