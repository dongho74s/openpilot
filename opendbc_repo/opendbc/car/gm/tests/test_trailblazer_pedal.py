"""Trailblazer with a calibrated comma pedal: the Traverse standstill tap, default off (TrailblazerPedalTap 0).
Not yet verified on the road. No vehicle I/O."""
# ruff: noqa: INP001
import json
from pathlib import Path

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gm.fingerprints import FINGERPRINTS
from opendbc.car.gm.traverse_pedal import TAP_MAX, supports_pedal_tap, supports_trailblazer_pedal, supports_traverse_pedal
from opendbc.car.gm.values import CAR, GMSafetyFlags
from opendbc.car.gm.tests.test_display_speed import runtime  # noqa: F401

TRAILBLAZER = CAR.CHEVROLET_TRAILBLAZER
PEDAL_MSG = 0x201


def trailblazer_cp(runtime, pedal=True, alpha=True):
  fp = gen_empty_fingerprint()
  fp[0] = dict(FINGERPRINTS.get(TRAILBLAZER, [{}])[0])
  if pedal:
    fp[0][PEDAL_MSG] = 6
  return runtime.interface.CarInterface.get_params(TRAILBLAZER, fp, [], alpha, True, False)


def test_car_params_change_only_with_the_pedal_on_openpilot_long(runtime):
  without, with_pedal = trailblazer_cp(runtime, False), trailblazer_cp(runtime, True)
  assert with_pedal.enableGasInterceptorDEPRECATED and not without.enableGasInterceptorDEPRECATED
  assert supports_trailblazer_pedal(with_pedal) and supports_pedal_tap(with_pedal)
  assert not supports_trailblazer_pedal(without) and not supports_traverse_pedal(with_pedal)
  # the camera-long setup stays: no generic pedal block (which cleared the 5 km/h engage guard and set autoResumeSng)
  assert with_pedal.minEnableSpeed == without.minEnableSpeed > 0
  assert with_pedal.autoResumeSng == without.autoResumeSng
  assert with_pedal.pcmCruise == without.pcmCruise
  assert with_pedal.openpilotLongitudinalControl == without.openpilotLongitudinalControl
  added = GMSafetyFlags.GAS_INTERCEPTOR | GMSafetyFlags.TRAILBLAZER_PEDAL
  assert with_pedal.safetyConfigs[0].safetyParam == without.safetyConfigs[0].safetyParam | added
  before, after = without.to_dict(), with_pedal.to_dict()
  for key in ("enableGasInterceptorDEPRECATED", "safetyConfigs"):
    before.pop(key)
    after.pop(key)
  assert before == after


def test_stock_acc_leaves_the_pedal_alone(runtime):
  without, with_pedal = trailblazer_cp(runtime, False, alpha=False), trailblazer_cp(runtime, True, alpha=False)
  # without alpha long the generic pedal path still applies as before; the tap itself needs openpilot longitudinal
  assert not supports_trailblazer_pedal(with_pedal)
  assert not with_pedal.safetyConfigs[0].safetyParam & GMSafetyFlags.TRAILBLAZER_PEDAL
  assert without.carFingerprint == with_pedal.carFingerprint


def test_setting_is_registered_default_off():
  root = Path(__file__).resolve().parents[5]
  keys = (root / "openpilot/common/params_keys.h").read_text()
  assert '{"TrailblazerPedalTap", {PERSISTENT, INT, "0"}},' in keys
  settings = {p["name"]: p for p in json.loads((root / "openpilot/selfdrive/carrot_settings.json").read_text())["params"]}
  entry = settings["TrailblazerPedalTap"]
  assert (entry["min"], entry["max"], entry["default"]) == (0, TAP_MAX, 0)
  assert "gm" not in entry["hidden_brands"]
