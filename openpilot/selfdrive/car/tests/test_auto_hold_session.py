"""Display-only hold session and parking-brake hand-off (Wayon sunnypilot tracker port)."""
from openpilot.cereal import car
from openpilot.selfdrive.car.auto_hold_session import (AUTO_HOLD_EPB_EXPECTED_SECONDS, AUTO_HOLD_SIGNAL_GRACE_SECONDS,
                                                       AUTO_HOLD_TRANSFER_VISIBLE_SECONDS, AutoHoldSessionTracker,
                                                       fill_auto_hold_session)


def update(tracker, now, **kwargs):
  defaults = {"hold_requested": True, "epb_closed": False, "speed_ms": 0.0, "gas_pressed": False, "drivable_gear": True}
  return tracker.update(now, **(defaults | kwargs))


def test_session_timer_survives_transient_hold_signal_loss():
  tracker = AutoHoldSessionTracker()
  assert update(tracker, 10.0).active
  state = update(tracker, 11.0, hold_requested=False)
  assert state.active and state.elapsed_s == 1.0
  state = update(tracker, 11.5)
  assert state.active and state.elapsed_s == 1.5
  assert state.expected_progress == 1.5 / AUTO_HOLD_EPB_EXPECTED_SECONDS


def test_session_resets_after_real_release_or_signal_timeout():
  tracker = AutoHoldSessionTracker()
  update(tracker, 10.0)
  assert not update(tracker, 10.1, gas_pressed=True).active
  update(tracker, 20.0)
  assert not update(tracker, 20.1, speed_ms=0.6).active
  update(tracker, 30.0)
  assert not update(tracker, 30.1, drivable_gear=False).active
  update(tracker, 40.0)
  state = update(tracker, 40.0 + AUTO_HOLD_SIGNAL_GRACE_SECONDS + 0.01, hold_requested=False)
  assert not state.active and state.elapsed_s == 0.0


def test_epb_transfer_freezes_timer_and_expires_banner():
  tracker = AutoHoldSessionTracker()
  update(tracker, 10.0)
  state = update(tracker, 10.0 + AUTO_HOLD_EPB_EXPECTED_SECONDS, epb_closed=True)
  assert not state.active and state.epb_transferred
  assert state.elapsed_s == AUTO_HOLD_EPB_EXPECTED_SECONDS and state.expected_progress == 1.0
  state = update(tracker, 10.0 + AUTO_HOLD_EPB_EXPECTED_SECONDS + AUTO_HOLD_TRANSFER_VISIBLE_SECONDS - 0.01,
                 hold_requested=False, epb_closed=True)
  assert state.epb_transferred
  state = update(tracker, 10.0 + AUTO_HOLD_EPB_EXPECTED_SECONDS + AUTO_HOLD_TRANSFER_VISIBLE_SECONDS + 0.01,
                 hold_requested=False, epb_closed=True)
  assert not state.epb_transferred and state.elapsed_s == 0.0


def test_existing_epb_does_not_start_a_session():
  tracker = AutoHoldSessionTracker()
  state = update(tracker, 10.0, epb_closed=True)
  assert not state.active and not state.epb_transferred


def test_fill_carstate():
  CS = car.CarState.new_message()
  tracker = AutoHoldSessionTracker()
  update(tracker, 5.0)
  fill_auto_hold_session(CS.autoHoldSession, update(tracker, 35.0), True)
  s = CS.autoHoldSession
  assert s.valid and s.active and s.elapsedS == 30.0 and abs(s.expectedProgress - 0.25) < 1e-6 and not s.epbTransferred
  fill_auto_hold_session(CS.autoHoldSession, None, True)
  assert not CS.autoHoldSession.valid and not CS.autoHoldSession.active and CS.autoHoldSession.elapsedS == 0.0
  fill_auto_hold_session(CS.autoHoldSession, update(tracker, 36.0), False)
  assert not CS.autoHoldSession.valid and not CS.autoHoldSession.active
