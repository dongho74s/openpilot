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
  puts = []

  def get_bool(self, k):
    return bool(self.values.get(k))

  def put_bool(self, k, v):
    self.puts.append((k, v))
    self.values[k] = v


def load(monkeypatch):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")   # not the package __init__ (BlueZ, D-Bus)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import obd_reverse_lamp as api
  return api


@pytest.fixture
def feature(monkeypatch, tmp_path):
  api = load(monkeypatch)
  FakeParams.values = {"ObdReverseButton": True, "IsOnroad": True, "ObdReverseLamp": False}
  FakeParams.puts = []
  monkeypatch.setattr(api, "_params", FakeParams)
  changes = []
  monkeypatch.setattr(api, "append_param_change", lambda *a, **k: changes.append((a, k)))
  monkeypatch.setattr(api, "_engaged", lambda request: False)
  status = tmp_path / "status.json"
  status.write_text(json.dumps({"connected": True, "reverse": False}))
  monkeypatch.setattr(api._status, "__defaults__", (str(status),))
  return api.register, status, changes


def call(app, method="post", body=None, headers=None, data=None):
  async def run():
    srv = web.Application()   # one per call: an aiohttp app is bound to the loop it first ran on
    app(srv)
    async with TestClient(TestServer(srv)) as client:
      if method == "get":
        r = await client.get("/api/obd/reverse_lamp", headers=headers)
      elif data is not None:
        r = await client.post("/api/obd/reverse_lamp", data=data, headers=headers)
      else:
        r = await client.post("/api/obd/reverse_lamp", json=body, headers=headers)
      return r.status, await r.json()
  return asyncio.run(run())


def test_get_answers_the_button_state_and_whether_they_are_lit(feature):
  app, status, _ = feature
  assert call(app, "get") == (200, {"ok": True, "button": True, "on": False, "lit": False, "connected": True})
  FakeParams.values["ObdReverseLamp"] = True
  status.write_text(json.dumps({"connected": True, "reverse": True}))
  assert call(app, "get")[1]["lit"] is True and call(app, "get")[1]["on"] is True


def test_get_without_a_status_file(feature, tmp_path, monkeypatch):
  app, status, _ = feature
  status.unlink()
  assert call(app, "get")[1] == {"ok": True, "button": True, "on": False, "lit": False, "connected": False}


def test_a_press_switches_the_setting_and_logs_it(feature):
  app, _, changes = feature
  st, body = call(app, body={"on": True})
  assert st == 200 and body["on"] is True and FakeParams.puts == [("ObdReverseLamp", True)]
  assert changes == [(("ObdReverseLamp", 0, 1), {"source": "drive_button", "engaged": False})]
  st, body = call(app, body={"on": False})
  assert st == 200 and body["on"] is False and FakeParams.puts[-1] == ("ObdReverseLamp", False) and len(changes) == 2


def test_the_same_state_again_is_not_logged(feature):
  app, _, changes = feature
  assert call(app, body={"on": False})[0] == 200 and changes == []


def test_refused_with_the_button_setting_off(feature):
  app, _, _ = feature
  FakeParams.values["ObdReverseButton"] = False
  st, body = call(app, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_reverse_off" and FakeParams.puts == []


def test_never_switched_on_with_the_car_off_but_always_off(feature):
  app, _, _ = feature
  FakeParams.values["IsOnroad"] = False   # it would light the lamps at the next start
  st, body = call(app, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_reverse_offroad" and FakeParams.puts == []
  FakeParams.values["ObdReverseLamp"] = True
  assert call(app, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdReverseLamp", False)]


@pytest.mark.parametrize("body", [{}, {"on": 1}, {"on": "true"}, [True], {"on": None}])
def test_on_must_be_a_bool(feature, body):
  app, _, _ = feature
  assert call(app, body=body)[0] == 400 and FakeParams.puts == []


def test_bad_json_and_content_type(feature):
  app, _, _ = feature
  assert call(app, data="{", headers={"Content-Type": "application/json"})[0] == 400
  assert call(app, data='{"on": true}', headers={"Content-Type": "text/plain"})[0] == 415
  assert FakeParams.puts == []


@pytest.mark.parametrize("headers", [{"Origin": "https://evil.example.com"}, {"Sec-Fetch-Site": "cross-site"}])
def test_cross_site_writes_are_refused(feature, headers):
  app, _, _ = feature
  assert call(app, body={"on": True}, headers=headers)[0] == 403 and FakeParams.puts == []


def test_registered_with_the_server():
  root = Path(__file__).resolve().parents[1]
  src = (root / "features/__init__.py").read_text()
  assert "obd_reverse_lamp," in src and "obd_reverse_lamp.register(app)" in src
