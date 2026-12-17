"""systemd's SIGTERM (a reboot or poweroff) marks a system stop, after which manager_cleanup first waits
SYSTEM_STOP_GRACE_S so daemons orphaned by a dead forkserver can finish their own SIGTERM handling (2026-12-16)."""
import signal

import pytest

import openpilot.system.manager.manager as manager


def test_sigterm_is_a_system_stop(monkeypatch):
  monkeypatch.setattr(manager, 'system_stop', False)
  term = signal.getsignal(signal.SIGTERM)
  try:
    with pytest.raises(SystemExit):
      manager.on_sigterm(signal.SIGTERM, None)
    assert manager.system_stop and signal.getsignal(signal.SIGTERM) == signal.SIG_IGN
  finally:
    signal.signal(signal.SIGTERM, term)


def test_the_grace_fits_inside_systemds_second():
  assert 0.7 < manager.SYSTEM_STOP_GRACE_S < 1.0
