import pytest

from openpilot.selfdrive.carrot.deceleration_source import external_navigation_connected


@pytest.mark.parametrize(("remote", "connected", "expected"), [
  (None, False, False),
  ("", False, False),
  ("  ", False, False),
  ("192.0.2.1", False, True),
  ("", True, True),
])
def test_external_navigation_legacy_call_is_unchanged(remote, connected, expected):
  assert external_navigation_connected(remote, connected) is expected


@pytest.mark.parametrize("remote", ["", "192.0.2.1"])
@pytest.mark.parametrize("connected", [False, True])
@pytest.mark.parametrize("active", [False, True])
def test_navdy_selection_requires_its_own_fresh_navigation(remote, connected, active):
  assert external_navigation_connected(
    remote, connected, external_navigation_source="navdy", external_navigation_active=active,
  ) is active


@pytest.mark.parametrize(("remote", "connected", "active", "expected"), [
  ("", False, False, False),
  ("", False, True, True),
  ("192.0.2.1", False, False, False),
  ("", True, False, False),
  ("192.0.2.1", True, True, True),
])
def test_network_selection_requires_active_navigation(remote, connected, active, expected):
  # A known network source follows only verified navigation activity: a
  # connected phone with its nav app closed lights no badge (user report
  # 2026-12-11). Legacy callers without a source keep the old fallbacks.
  assert external_navigation_connected(
    remote, connected, external_navigation_source="network", external_navigation_active=active,
  ) is expected
