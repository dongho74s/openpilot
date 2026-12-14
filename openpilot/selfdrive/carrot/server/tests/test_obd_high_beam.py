import asyncio
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer


class FakeParams:
  values = {}

  def get_bool(self, k):
    return bool(self.values.get(k))


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import obd_high_beam as api
  return api


@pytest.fixture
def feature(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdHighBeamButton": True, "IsOnroad": True}
  monkeypatch.setattr(api, "_params", FakeParams)
  beam, status = tmp_path / "beam", tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True}))
  monkeypatch.setattr(api, "BEAM_PATH", str(beam))
  monkeypatch.setattr(api, "STATUS_PATH", str(status))
  monkeypatch.setattr(api.write_press, "__defaults__", (str(beam), lambda: 1234.5))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  app = web.Application()
  api.register(app)
  return app, beam, status


def post(app, headers=None, data=None):
  async def run():
    async with TestClient(TestServer(app)) as client:
      if data is None:
        r = await client.post("/api/obd/high_beam", json={}, headers=headers)
      else:
        r = await client.post("/api/obd/high_beam", data=data, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_a_press_is_passed_on_with_the_monotonic_time(feature):
  app, beam, _ = feature
  assert post(app) == (200, {"ok": True})
  assert beam.read_text() == "1234.500000\n"


@pytest.mark.parametrize("headers, data, status", [
  ({"Origin": "https://evil.example.com"}, None, 403),
  ({"Sec-Fetch-Site": "cross-site"}, None, 403),
  ({"Content-Type": "text/plain"}, "{}", 415),
])
def test_cross_site_or_non_json_writes_are_refused(feature, headers, data, status):
  app, beam, _ = feature
  assert post(app, headers, data)[0] == status and not beam.exists()


def test_same_origin_page_press_passes(feature):
  async def run():
    async with TestClient(TestServer(app)) as client:
      origin = str(client.make_url("/")).rstrip("/")
      r = await client.post("/api/obd/high_beam", json={}, headers={"Origin": origin, "Sec-Fetch-Site": "same-origin"})
      return r.status
  app, beam, _ = feature
  assert asyncio.run(run()) == 200 and beam.exists()


@pytest.mark.parametrize("change, code", [({"ObdHighBeamButton": False}, "obd_high_beam_off"),
                                          ({"IsOnroad": False}, "obd_high_beam_offroad")])
def test_refused_when_the_button_or_the_car_is_off(feature, change, code):
  app, beam, _ = feature
  FakeParams.values.update(change)
  status, body = post(app)
  assert status == 409 and body["error_code"] == code and not beam.exists()


@pytest.mark.parametrize("text", [json.dumps({"connected": False}), "", "not json", "[]"])
def test_refused_without_a_connected_dongle(feature, text):
  app, beam, status_path = feature
  status_path.write_text(text)
  status, body = post(app)
  assert status == 409 and body["error_code"] == "obd_high_beam_no_dongle" and not beam.exists()


def test_paths_match_obd_control(monkeypatch):
  from openpilot.selfdrive.carrot import obd_control as oc
  api = load(monkeypatch)
  assert api.BEAM_PATH == oc.BEAM_PATH and api.STATUS_PATH == oc.STATUS_PATH


def test_remote_tunnel_may_press_and_turn_it_on():
  from openpilot.selfdrive.carrot.server import remote_gate
  assert remote_gate.REMOTE_ROUTES[("POST", "/api/obd/high_beam")] == remote_gate.WRITE   # session + exact Origin
  assert ("GET", "/api/obd/high_beam") not in remote_gate.REMOTE_ROUTES
  assert "ObdHighBeamButton" not in remote_gate.REMOTE_DENY_WRITE_PARAMS
