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


def test_on_is_refused_with_the_button_setting_off_but_off_goes_through(feature):
  app, _, _ = feature
  FakeParams.values["ObdReverseButton"] = False
  st, body = call(app, body={"on": True})
  assert st == 409 and body["error_code"] == "obd_reverse_off" and FakeParams.puts == []
  FakeParams.values["ObdReverseLamp"] = True   # lit, then the button hidden from another screen
  assert call(app, body={"on": False})[0] == 200 and FakeParams.puts == [("ObdReverseLamp", False)]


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


@pytest.fixture
def param_route(monkeypatch):
  import importlib.util
  from types import SimpleNamespace as NS
  root = Path(__file__).resolve().parents[4]
  name = "openpilot.selfdrive.carrot.server.features"
  package = ModuleType(name)
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, name, package)
  monkeypatch.setitem(sys.modules, name + ".system", NS(is_drive_engaged=lambda request: False))
  spec = importlib.util.spec_from_file_location(name + ".params", Path(package.__path__[0]) / "params.py")
  module = importlib.util.module_from_spec(spec)
  monkeypatch.setitem(sys.modules, spec.name, module)
  spec.loader.exec_module(module)
  writes = []
  monkeypatch.setattr(module, "set_param_value", lambda *a: writes.append(a[:2]))
  monkeypatch.setattr(module, "append_param_change", lambda *a, **k: None)
  monkeypatch.setattr(module, "get_settings_cached", lambda: (None, None, {}, None))
  monkeypatch.setattr(module, "get_param_values", lambda names, defaults=None: {n: 0 for n in names})
  return module, writes


class ParamRequest:
  host = "192.168.1.5:7000"

  def __init__(self, name, headers):
    self.body, self.headers = {"name": name, "value": 1}, headers

  async def json(self):
    return self.body


@pytest.mark.parametrize("headers", [{"Origin": "https://evil.example.com"}, {"Sec-Fetch-Site": "cross-site"}])
def test_the_settings_route_refuses_a_cross_site_obd_lamp_write(param_route, headers):
  module, writes = param_route
  for name in ("ObdReverseLamp", "ObdReverseButton", "ObdLightShow", "ObdNightMode"):
    assert asyncio.run(module.api_param_set(ParamRequest(name, headers))).status == 403
  assert writes == []


def test_the_settings_route_still_takes_same_origin_obd_writes_and_other_settings(param_route):
  module, writes = param_route
  same = {"Origin": "http://192.168.1.5:7000", "Sec-Fetch-Site": "same-origin"}
  assert asyncio.run(module.api_param_set(ParamRequest("ObdReverseLamp", same))).status == 200
  assert asyncio.run(module.api_param_set(ParamRequest("ObdReverseLamp", {}))).status == 200   # no Origin: an app
  assert writes == [("ObdReverseLamp", 1), ("ObdReverseLamp", 1)]


def test_a_value_stored_with_the_car_off_never_reaches_the_next_drive():
  keys = (Path(__file__).resolve().parents[4] / "common/params_keys.h").read_text()
  for name in ("ObdReverseLamp", "ObdLightShow"):
    assert f'{{"{name}", {{CLEAR_ON_OFFROAD_TRANSITION | CLEAR_ON_ONROAD_TRANSITION, BOOL, "0"}}}}' in keys
