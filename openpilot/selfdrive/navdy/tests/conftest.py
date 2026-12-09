import pytest
from types import SimpleNamespace

from openpilot.selfdrive.navdy import ambient_toggle, bridge, journal, trip_summary


@pytest.fixture(autouse=True)
def isolated_journal(monkeypatch, tmp_path):
  # Bridge tests must never write production logs, including when run as root.
  monkeypatch.setattr(journal, 'DIRECTORY', tmp_path.resolve() / 'diagnostics')
  # ...nor the running bridge's trip state in tmpfs.
  monkeypatch.setattr(trip_summary, 'SAVE_PATH', tmp_path.resolve() / 'navdy-trip-summary.json')
  monkeypatch.setattr(ambient_toggle, 'STORE_PATH', str(tmp_path.resolve() / 'navdy-ambient-toggle.json'))
  monkeypatch.setattr(bridge, 'read_transport_mode', lambda: 0)
  monkeypatch.setattr(bridge, 'read_ambient_module', lambda: False)
  monkeypatch.setattr(bridge, 'UsbFaultRecorder', lambda *a, **kw: SimpleNamespace(capture=lambda _: None, close=lambda: None))
