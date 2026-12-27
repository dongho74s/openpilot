import threading

import pytest

hardwared = pytest.importorskip("openpilot.system.hardware.hardwared")


@pytest.mark.parametrize("log_fails", [False, True])
def test_goes_on_after_an_error_and_ends_with_hardwared(monkeypatch, log_fails):
  end, calls, errors, events = threading.Event(), [], [], []

  def refuse():
    calls.append(1)
    if len(calls) == 5:
      end.set()
    if len(calls) in (1, 2):
      raise RuntimeError("Params")
    return len(calls) == 4
  monkeypatch.setattr(hardwared.HARDWARE, "refuse_usb_power", refuse, raising=False)

  def log_error(message):
    errors.append(message)
    if log_fails:
      raise OSError("log")
  monkeypatch.setattr(hardwared.cloudlog, "exception", log_error)
  monkeypatch.setattr(hardwared.cloudlog, "event", events.append)
  monkeypatch.setattr(end, "wait", lambda s: None)
  thread = threading.Thread(target=hardwared.usb_power_thread, args=(end,), daemon=True)
  thread.start()
  thread.join(5)
  assert not thread.is_alive() and len(calls) == 5
  assert len(errors) == 1 and len(events) == 1


@pytest.mark.parametrize("error", [RuntimeError("can't start new thread"), KeyboardInterrupt()])
def test_the_other_threads_end_when_this_one_does_not_start(monkeypatch, error):
  ended, real_start = [], threading.Thread.start

  def waits(end_event, *args):
    end_event.wait(5)
    ended.append(end_event.is_set())

  def start(thread):
    if thread._target is hardwared.usb_power_thread:
      raise error
    real_start(thread)

  def stop(s):   # one pass of the watch, then manager's SIGINT
    raise KeyboardInterrupt
  for name in ("hw_state_thread", "hardware_thread", "touch_thread"):
    monkeypatch.setattr(hardwared, name, waits)
  monkeypatch.setattr(hardwared.weak_wifi_guard, "guard_thread", waits)
  monkeypatch.setattr(hardwared, "TICI", True)
  monkeypatch.setattr(threading.Thread, "start", start)
  monkeypatch.setattr(hardwared.time, "sleep", stop)
  before = set(threading.enumerate())
  with pytest.raises(KeyboardInterrupt):
    hardwared.main()
  for t in set(threading.enumerate()) - before:
    t.join(2)
  assert ended == [True] * 4
