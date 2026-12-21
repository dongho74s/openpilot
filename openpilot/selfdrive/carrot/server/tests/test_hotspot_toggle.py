import asyncio
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import hotspot
  return hotspot


@pytest.fixture
def feature(monkeypatch):
  hotspot = load(monkeypatch)
  state = {"active": ["openpilot connection phone", "tailscale0"], "commands": []}

  async def fake_nmcli(args):
    state["commands"].append(args)
    if args[:4] == ["nmcli", "-t", "-f", "NAME"]:
      return 0, "\n".join(state["active"]) + "\n"
    if args == ["nmcli", "con", "up", "Hotspot"]:
      state["active"] = ["Hotspot", "tailscale0"]
      return 0, "Connection successfully activated"
    if args == ["nmcli", "con", "down", "Hotspot"]:
      state["active"] = ["tailscale0"]
      return 0, "Connection successfully deactivated"
    return 1, "unknown"

  monkeypatch.setattr(hotspot, "_run_nmcli", fake_nmcli)
  return hotspot, state


def run_client(hotspot, scenario):
  async def main():
    app = web.Application()
    hotspot.register(app)
    async with TestClient(TestServer(app)) as client:
      await scenario(client)
  asyncio.run(main())


def test_parse_active_connections(monkeypatch):
  hotspot = load(monkeypatch)
  hotspot_active, parse_active_connections = hotspot.hotspot_active, hotspot.parse_active_connections
  assert parse_active_connections("Hotspot\ntailscale0\n") == ["Hotspot", "tailscale0"]
  assert parse_active_connections("openpilot connection a\\:b\n") == ["openpilot connection a:b"]
  assert parse_active_connections("") == []
  assert hotspot_active(["Hotspot"]) is True
  assert hotspot_active(["openpilot connection Hotspot"]) is False


def test_get_reports_live_state(feature):
  hotspot, state = feature

  async def scenario(client):
    r = await client.get("/api/hotspot")
    assert r.status == 200
    assert await r.json() == {"ok": True, "enabled": False}
    state["active"] = ["Hotspot"]
    r = await client.get("/api/hotspot")
    assert (await r.json())["enabled"] is True
  run_client(hotspot, scenario)


def test_post_toggles_the_hotspot_connection(feature):
  hotspot, state = feature

  async def scenario(client):
    r = await client.post("/api/hotspot", json={"enabled": True})
    assert r.status == 200
    assert (await r.json())["enabled"] is True
    assert ["nmcli", "con", "up", "Hotspot"] in state["commands"]

    # Already on: no second activation, state reported as-is.
    state["commands"].clear()
    r = await client.post("/api/hotspot", json={"enabled": True})
    assert (await r.json())["enabled"] is True
    assert ["nmcli", "con", "up", "Hotspot"] not in state["commands"]

    r = await client.post("/api/hotspot", json={"enabled": False})
    assert (await r.json())["enabled"] is False
    assert ["nmcli", "con", "down", "Hotspot"] in state["commands"]
  run_client(hotspot, scenario)


def test_post_rejects_missing_enabled(feature):
  hotspot, _ = feature

  async def scenario(client):
    for body in ({}, {"enabled": "yes"}, {"enabled": 1}):
      r = await client.post("/api/hotspot", json=body)
      assert r.status == 400
  run_client(hotspot, scenario)


def test_nmcli_failure_is_503(feature, monkeypatch):
  hotspot, _ = feature

  async def failing(args):
    return 1, "Error: no such connection"
  monkeypatch.setattr(hotspot, "_run_nmcli", failing)

  async def scenario(client):
    r = await client.get("/api/hotspot")
    assert r.status == 503
    r = await client.post("/api/hotspot", json={"enabled": True})
    assert r.status == 503
  run_client(hotspot, scenario)
