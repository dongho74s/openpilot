"""LongitudinalPersonality is outside the settings catalog (no clamp), and selfdrived looks it up in a map without a
range check, so the real param_set API must refuse anything but 0..3 before it is stored (local and remote alike)."""
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

ROOT = Path(__file__).resolve().parents[4]
SETTINGS_PATH = ROOT / "selfdrive/carrot_settings.json"
KEY = "LongitudinalPersonality"


@pytest.fixture
def settings_api(monkeypatch, tmp_path):
  package_name = "openpilot.selfdrive.carrot.server.features"
  package = ModuleType(package_name)
  package.__path__ = [str(ROOT / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package_name, package)
  from openpilot.selfdrive.carrot.server.features import params as params_api
  from openpilot.selfdrive.carrot.server.services import param_changes, params, settings

  for module in (params, params_api):
    monkeypatch.setattr(module, "HAS_PARAMS", False)
  monkeypatch.setattr(params, "_mem_store", {})
  monkeypatch.setattr(settings, "settings_cache", {**settings.settings_cache, "path": str(SETTINGS_PATH), "data": None})
  monkeypatch.setattr(param_changes, "CARROT_PARAM_CHANGES_PATH", str(tmp_path / "changes.jsonl"))
  monkeypatch.setattr(param_changes, "_known_values", {})

  def make_app():
    app = web.Application()
    params_api.register(app)
    return app

  return make_app, params


def test_personality_outside_0_to_3_is_never_stored(settings_api):
  make_app, params = settings_api
  params._mem_store[KEY] = "1"

  async def run():
    async with TestClient(TestServer(make_app())) as client:
      for value in (4, -1, 99, "4", "-1", 1.5, "1.0", True, None, "relaxed", [1]):
        response = await client.post("/api/param_set", json={"name": KEY, "value": value})
        assert response.status == 400, json.dumps(value)
        assert params._mem_store[KEY] == "1", json.dumps(value)
      for value in (0, 3, "2"):
        response = await client.post("/api/param_set", json={"name": KEY, "value": value})
        assert response.status == 200, json.dumps(value)
        assert str(params._mem_store[KEY]) == str(value)

  import asyncio
  asyncio.run(run())
