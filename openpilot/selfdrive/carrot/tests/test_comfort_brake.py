"""ComfortBrake FLOAT direct input (0.1 steps).

The stored param is a FLOAT (2.2 stored as "2.200000" by put_float, so it
always carries a "."). Two older integer forms are still accepted: the
legacy select index 0-3 and the x10 direct input 15-30. A bare "2" and
"2.0" differ (index 2.5 vs float 2.0), so readers use the raw stored
string. carrot_functions cannot be imported on this VM without stubbing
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

      def get_float(self, *a, **k):
        return 0.0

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
  _pyx.Params.get_float = lambda self, *a, **k: 0.0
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
  CarrotPlanner,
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
  ("15", 1.5),
  ("22", 2.2),
  ("30", 3.0),
  (22.0, 2.2),
])
def test_direct_input_in_tenths(stored, expected):
  assert comfort_brake_from_value(stored) == expected


@pytest.mark.parametrize("stored,expected", [
  ("1.5", 1.5),
  ("1.7", 1.7),
  ("2.0", 2.0),
  ("2.2", 2.2),
  ("2.5", 2.5),
  ("3.0", 3.0),
  ("2.200000", 2.2),  # put_float stores via std::to_string
  (1.5, 1.5),
  (2.0, 2.0),
  (2.2, 2.2),
  (3.0, 3.0),
])
def test_new_float_form_reads_as_is(stored, expected):
  assert comfort_brake_from_value(stored) == expected


def test_bare_two_and_two_point_zero_differ():
  # The disambiguation the raw string exists for: "2" is the legacy select
  # index (2.5) while "2.0" is the new float (2.0).
  assert comfort_brake_from_value("2") == 2.5
  assert comfort_brake_from_value("2.0") == 2.0
  assert comfort_brake_from_value(2) == 2.5
  assert comfort_brake_from_value("1") == 2.0
  assert comfort_brake_from_value("1.0") == 1.5  # below the range: clamps


@pytest.mark.parametrize("stored,expected", [
  (4, 1.5),    # below the new range: clamps to the gentlest value
  (14, 1.5),
  (-5, 1.5),
  (31, 3.0),   # above the new range: clamps to the firmest value
  (100, 3.0),
  ("0.5", 1.5),
  ("4.0", 3.0),
  (0.5, 1.5),
  (4.0, 3.0),
])
def test_out_of_range_values_clamp(stored, expected):
  assert comfort_brake_from_value(stored) == expected


@pytest.mark.parametrize("stored", [None, "x", ""])
def test_unreadable_value_falls_back_to_default(stored):
  assert comfort_brake_from_value(stored) == 2.0


def test_read_comfort_brake_distinguishes_bare_two_from_two_point_zero(tmp_path):
  # _read_comfort_brake reads the raw stored string (not get_float), so the
  # "2" vs "2.0" distinction survives the read path. CarrotPlanner is not
  # instantiated here; the unbound method only needs a .params.
  raw_two = tmp_path / "ComfortBrake"
  raw_two.write_bytes(b"2")
  raw_two_float = tmp_path / "ComfortBrake2"
  raw_two_float.write_bytes(b"2.0")

  class FakeParams:
    def __init__(self, path):
      self._path = path

    def get_param_path(self, key):
      assert key == "ComfortBrake"
      return str(self._path)

    def get_float(self, key):
      raise AssertionError("raw read must win; get_float must not be reached")

  assert CarrotPlanner._read_comfort_brake(SimpleNamespace(params=FakeParams(raw_two))) == 2.5
  assert CarrotPlanner._read_comfort_brake(SimpleNamespace(params=FakeParams(raw_two_float))) == 2.0


def test_read_comfort_brake_missing_file_falls_back_to_default(tmp_path):
  # A param that was never set has no backing file; the declared default
  # (2.0) applies instead of the legacy-index mapping of the default float.
  class FakeParams:
    def get_param_path(self, key):
      return str(tmp_path / "ComfortBrake")

    def get_float(self, key):
      raise AssertionError("missing file must return the default directly")

  assert CarrotPlanner._read_comfort_brake(SimpleNamespace(params=FakeParams())) == 2.0


def test_read_comfort_brake_current_device_value(tmp_path):
  # The device currently stores 22 (x10 -> 2.2); it must still read 2.2
  # after the FLOAT switch.
  stored = tmp_path / "ComfortBrake"
  stored.write_bytes(b"22")

  class FakeParams:
    def get_param_path(self, key):
      return str(stored)

    def get_float(self, key):
      raise AssertionError("raw read must win; get_float must not be reached")

  assert CarrotPlanner._read_comfort_brake(SimpleNamespace(params=FakeParams())) == 2.2


def test_settings_catalog_exposes_float_tenth_input():
  with SETTINGS_PATH.open(encoding="utf-8") as f:
    settings = json.load(f)
  comfort_brake = next(p for p in settings["params"] if p["name"] == "ComfortBrake")
  assert "control" not in comfort_brake
  assert "options" not in comfort_brake
  assert (comfort_brake["min"], comfort_brake["max"],
          comfort_brake["default"], comfort_brake["unit"],
          comfort_brake["display_decimals"]) == (1.5, 3.0, 2.0, 0.1, 1)
