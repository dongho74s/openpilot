"""Trailblazer with a calibrated comma pedal: the Traverse standstill tap, default off (TrailblazerPedalTap 0).
Not yet verified on the road. No vehicle I/O."""
# ruff: noqa: INP001
import json
from pathlib import Path

import pytest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.gm.fingerprints import FINGERPRINTS
from opendbc.car.gm.traverse_pedal import TAP_DEFAULT, TAP_MAX, create_traverse_pedal_command, sensor_d, supports_pedal_tap, \
  supports_trailblazer_pedal, supports_traverse_pedal
from opendbc.car.gm.values import AccState, CAR, DBC, GMSafetyFlags
from opendbc.car.gm.tests.test_display_speed import runtime  # noqa: F401
from opendbc.car.gm.tests.test_traverse_pedal import DRIVE_AND_STOP, REST_D, TAP_D, cs, feed, native, pedal_frame, \
  settings, starting, step, tx  # noqa: F401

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
  # usable on a Trailblazer: it was greyed out everywhere but on the Traverse
  assert [rule["when"] for rule in entry["inactive_when"]] == [{"not": {"ref": "trailblazer_op_long"}}]


# --- the calibrated pedal's channel order: the high sensor (APP D) first, the Traverse's firmware has it second


def test_the_calibration_gives_this_car_the_high_sensor_first():
  root = Path(__file__).resolve().parents[5]
  source = (root / "openpilot/selfdrive/pandad/pedal_cal.py").read_text()
  assert "LOW_FIRST = ('GNE',)" in source  # only the Traverse. Another car here: sensor_d and safety_gm.h follow


@pytest.mark.parametrize("first,second,high_first,d", [
  (283, 566, False, 566), (566, 283, True, 566), (283, 566, True, None), (425, 425, True, None), (566, 0, True, None)])
def test_sensor_d(first, second, high_first, d):
  assert sensor_d(first, second, high_first) == d


def test_carstate_learns_the_rest_from_the_first_channel(runtime):
  cp = trailblazer_cp(runtime)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)
  ci.CS.traverse_pedal_rest_d = None
  packer = runtime.CANPacker(DBC[TRAILBLAZER][Bus.pt])
  ret = ci.update([(1_000_000_000, [pedal_frame(runtime, packer, 566, 283)])])
  assert ci.CS.traverse_pedal_rest_d == 566 and not ret.gasPressed
  ci.update([(1_010_000_000, [pedal_frame(runtime, packer, 283, 566)])])  # a pedal with the Traverse's firmware
  assert ci.CS.traverse_pedal_rest_d is None  # no tap


@pytest.mark.parametrize("strength", [0, TAP_DEFAULT])
def test_real_controller_lifts_both_sensors_as_a_press_does(runtime, settings, strength):
  """E alone, as the Traverse's order would do here, is a sensor disagreement for the ECM (P2138)."""
  settings["TrailblazerPedalTap"] = strength
  settings["TraversePedalTap"] = 0
  controller = runtime.controller.CarController(DBC[TRAILBLAZER], trailblazer_cp(runtime))
  frame, pressed, sent = 0, [], 0
  for frames, control, state in DRIVE_AND_STOP + [(40, starting(), cs(pcm=AccState.STANDSTILL))]:
    state.cam_acc_status, state.cam_stock_long_active, state.cam_ascm_2cb_counter_ts_nanos = {}, True, 1
    for _ in range(frames):
      state.cam_ascm_2cb_counter_updated = frame % 4 == 0  # this car's commands follow the stock camera's 0x2CB
      state.cam_ascm_2cb_counter = frame // 4 % 4
      _, sends = step(controller, control, state, 1_000_000_000 + frame * 10_000_000)
      sent += sum(addr == 0x200 for addr, _, _ in sends)
      pressed += [dat for addr, dat, _ in sends if addr == 0x200 and any(dat[:4])]
      frame += 1
  assert sent == frame // 4 and bool(pressed) == bool(strength)
  assert all((int.from_bytes(dat[:2], "big"), int.from_bytes(dat[2:4], "big")) == (TAP_D, TAP_D // 2) for dat in pressed)
  assert TAP_D > REST_D


def test_panda_takes_the_tap_in_this_order_only(runtime, native):
  param = trailblazer_cp(runtime).safetyConfigs[0].safetyParam
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, param) == 0
  native.init_tests()
  native.set_timer(1_000_000)
  feed(native)
  native.set_controls_allowed(True)
  for e, d in [(366, 733), (550, 1100)]:
    assert tx(native, 0x200, create_traverse_pedal_command(e, d, 0, high_first=True)[1])
  for e, d in [(550, 1102), (551, 1100)]:
    assert not tx(native, 0x200, create_traverse_pedal_command(e, d, 0, high_first=True)[1])
  assert not tx(native, 0x200, create_traverse_pedal_command(550, 1100, 0)[1])  # D on the low sensor's channel
