"""ComfortBrake 0.1-step direct input.

The stored param is an int x10 (15 -> 1.5 ... 30 -> 3.0); values 0-3 are
the legacy select index kept for devices that still hold an old stored
value. carrot_functions cannot be imported on this VM without stubbing
the compiled extensions (msgq.ipc_pyx, params_pyx) and zmq (pre-existing:
test_t_follow.py fails the same way). Stub them here, following
test_carrot_auto_turn.py; the conversion logic touches none of them.
"""
import importlib
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

import pytest

try:
  importlib.import_module("msgq.ipc_pyx")
except ModuleNotFoundError:
  _ipc_pyx = ModuleType("msgq.ipc_pyx")
  for _name in ("Context", "Poller", "SubSocket", "PubSocket", "SocketEventHandle"):
    setattr(_ipc_pyx, _name, type(_name, (), {}))
  for _name in ("toggle_fake_events", "set_fake_prefix", "get_fake_prefix",
                "delete_fake_prefix", "wait_for_one_event"):
    setattr(_ipc_pyx, _name, lambda *a, **k: None)
  for _name in ("MultiplePublishersError", "IpcError"):
    setattr(_ipc_pyx, _name, type(_name, (Exception,), {}))
  sys.modules["msgq.ipc_pyx"] = _ipc_pyx

if "openpilot.common.params_pyx" not in sys.modules:
  try:
    importlib.import_module("openpilot.common.params_pyx")
  except ModuleNotFoundError:
    _params_pyx = ModuleType("openpilot.common.params_pyx")

    class _Stub:
      # Import-time readers (e.g. multilang) call .get(); there is no real
      # param store on this VM, so return an empty value.
      def get(self, *a, **k):
        return ""

      def get_int(self, *a, **k):
        return 0

      def put(self, *a, **k):
        return None

    _params_pyx.Params = _Stub
    _params_pyx.ParamKeyFlag = _Stub
    _params_pyx.ParamKeyType = _Stub
    _params_pyx.UnknownKeyName = Exception
    sys.modules["openpilot.common.params_pyx"] = _params_pyx

# Another test module in the same session may have installed a bare
# params_pyx stub first; make sure its Params can answer the import-time
# reads (e.g. multilang reads LanguageSetting at import). Patching the
# class itself also fixes modules that already hold a reference to it.
_pyx = sys.modules.get("openpilot.common.params_pyx")
if _pyx is not None and hasattr(_pyx, "Params") and not hasattr(_pyx.Params, "get"):
  _pyx.Params.get = lambda self, *a, **k: ""
  _pyx.Params.get_int = lambda self, *a, **k: 0
  _pyx.Params.put = lambda self, *a, **k: None

try:
  importlib.import_module("zmq")
except ModuleNotFoundError:
  _zmq = ModuleType("zmq")

  class _ZmqSocket:
    def setsockopt(self, *a, **k):
      pass

    def send(self, *a, **k):
      pass

    def connect(self, *a, **k):
      pass

  class _ZmqContext:
    def socket(self, *a, **k):
      return _ZmqSocket()

  _zmq.Context = _ZmqContext
  _zmq.PUSH = 8
  _zmq.LINGER = 17
  _zmq.NOBLOCK = 1
  _zmq.error = SimpleNamespace(Again=type("Again", (Exception,), {}))
  sys.modules["zmq"] = _zmq

from openpilot.selfdrive.carrot.carrot_functions import (
  comfort_brake_from_index,
  comfort_brake_from_value,
)

SETTINGS_PATH = Path(__file__).resolve().parents[2] / "carrot_settings.json"


@pytest.mark.parametrize("index,expected", [(0, 1.5), (1, 2.0), (2, 2.5), (3, 3.0)])
def test_legacy_index_still_maps_to_the_same_value(index, expected):
  assert comfort_brake_from_index(index) == expected
  # The stored param on existing devices is the old select index.
  assert comfort_brake_from_value(index) == expected


@pytest.mark.parametrize("stored,expected", [
  (15, 1.5),
  (17, 1.7),
  (20, 2.0),
  (22, 2.2),
  (25, 2.5),
  (29, 2.9),
  (30, 3.0),
])
def test_direct_input_in_tenths(stored, expected):
  assert comfort_brake_from_value(stored) == expected


@pytest.mark.parametrize("stored,expected", [
  (4, 1.5),    # below the new range: clamps to the gentlest value
  (14, 1.5),
  (-5, 1.5),
  (31, 3.0),   # above the new range: clamps to the firmest value
  (100, 3.0),
])
def test_out_of_range_values_clamp(stored, expected):
  assert comfort_brake_from_value(stored) == expected


@pytest.mark.parametrize("stored", [None, "x"])
def test_unreadable_value_falls_back_to_default(stored):
  assert comfort_brake_from_value(stored) == 2.0


def test_settings_catalog_exposes_direct_tenth_input():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    settings = json.load(f)
  comfort_brake = next(p for p in settings["params"] if p["name"] == "ComfortBrake")
  assert "control" not in comfort_brake
  assert "options" not in comfort_brake
  assert (comfort_brake["min"], comfort_brake["max"],
          comfort_brake["default"], comfort_brake["unit"]) == (15, 30, 20, 10)
