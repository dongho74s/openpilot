import pytest
from types import SimpleNamespace

from openpilot.selfdrive.navdy import ambient_toggle, bridge, journal, policy, trip_summary


@pytest.fixture(autouse=True)
def isolated_journal(monkeypatch, tmp_path):
  # Bridge tests must never write production logs, including when run as root.
  monkeypatch.setattr(journal, 'DIRECTORY', tmp_path.resolve() / 'diagnostics')
  # ...nor the running bridge's trip state in tmpfs.
  monkeypatch.setattr(trip_summary, 'SAVE_PATH', tmp_path.resolve() / 'navdy-trip-summary.json')
  monkeypatch.setattr(ambient_toggle, 'STORE_PATH', str(tmp_path.resolve() / 'navdy-ambient-toggle.json'))
  # The navigation input and connection mode as on a comma with the defaults (network, mode 0), never the running
  # one's settings, its /dev/shm files or a move of its old phone direct setting.
  monkeypatch.setattr(bridge, 'link_policy', lambda legacy_bluetooth_only, keep=False, previous=None: (
    'bluetooth_only' if legacy_bluetooth_only else 'usb_first', 0, ''))
  monkeypatch.setattr(bridge, 'migrate_legacy_phone_direct', lambda: False)
  monkeypatch.setattr(policy, 'STARTED_SOURCE_PATH', tmp_path.resolve() / 'carrot-navigation-input')
  monkeypatch.setattr(policy, 'KEPT_LINK_PATH', tmp_path.resolve() / 'navdy-link-policy')
  monkeypatch.setattr(bridge, 'read_ambient_module', lambda: False)
  monkeypatch.setattr(bridge, 'UsbFaultRecorder', lambda *a, **kw: SimpleNamespace(capture=lambda _: None, close=lambda: None))
