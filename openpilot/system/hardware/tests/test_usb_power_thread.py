import threading

import pytest

hardwared = pytest.importorskip("openpilot.system.hardware.hardwared")


def test_goes_on_after_an_error_and_ends_with_hardwared(monkeypatch):
  end, calls, errors, events = threading.Event(), [], [], []

  def refuse():
    calls.append(1)
    if len(calls) == 5:
      end.set()
    if len(calls) in (1, 2):
      raise RuntimeError("Params")
    return len(calls) == 4
  monkeypatch.setattr(hardwared.HARDWARE, "refuse_usb_power", refuse, raising=False)
  monkeypatch.setattr(hardwared.cloudlog, "exception", errors.append)
  monkeypatch.setattr(hardwared.cloudlog, "event", events.append)
  monkeypatch.setattr(end, "wait", lambda s: None)
  thread = threading.Thread(target=hardwared.usb_power_thread, args=(end,), daemon=True)
  thread.start()
  thread.join(5)
  assert not thread.is_alive() and len(calls) == 5
  assert len(errors) == 1 and len(events) == 1
