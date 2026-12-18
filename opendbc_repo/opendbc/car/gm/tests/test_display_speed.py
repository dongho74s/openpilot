"""Wayon Traverse display parity. Real CAN codec/KF/schema; no device I/O."""
import ast
from collections import defaultdict
from pathlib import Path
import sys
from types import MethodType, ModuleType, SimpleNamespace as NS

import pytest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.gm import cluster_speed
from opendbc.car.gm.values import BOLT_CLUSTER_CAR, CAR, DBC, GMFlags, GMSafetyFlags, MALIBU_CLUSTER_CAR


@pytest.mark.parametrize("raw,display", [(0, 0), (-2, -2), (24, 25), (25, 26), (28, 29),
                                       (36, 38), (56, 60), (66, 70), (95, 100), (97.5, 102.5), (154, 160)])
def test_wayon_display_mapping(raw, display):
  assert cluster_speed.gm_cluster_display_kph_from_raw_display_kph(raw) == pytest.approx(display)
  assert cluster_speed.gm_cluster_cruise_speed_from_raw_ms(raw / 3.6) * 3.6 == pytest.approx(display)


@pytest.mark.parametrize("display,raw", cluster_speed._CLUSTER_TO_RAW_DISPLAY_TABLE)
def test_every_wayon_inverse_sample(display, raw):
  assert cluster_speed.gm_raw_display_kph_from_cluster_display_kph(display) == pytest.approx(raw)
  assert cluster_speed.gm_raw_cruise_speed_from_cluster_ms(display / 3.6) * 3.6 == pytest.approx(raw)


class MemoryParams:
  def __init__(self, *args):
    self.values = {"CruiseSpeedUnit": 10, "CruiseSpeedUnitBasic": 1, "CruiseButtonLongDelay": 50,
                   "AutoNaviSpeedSafetyFactor": 100, "AutoGasTokSpeed": 30, "AutoGasCancelSpeed": 30,
                   "LongActuatorDelay": 50, "SpeedFromPCM": 2}

  def get(self, key):
    return self.values.get(key)

  def get_int(self, key):
    return int(self.values.get(key, 0))

  def get_float(self, key):
    return float(self.values.get(key, 0))

  def get_bool(self, key):
    return bool(self.values.get(key, False))

  def put_int_nonblocking(self, key, value):
    self.values[key] = int(value)

  def put_bool_nonblocking(self, key, value):
    self.values[key] = bool(value)


@pytest.fixture(scope="module")
def runtime():
  # Desktop checkout need not build Params or open a hardware/IPC connection.
  # Only I/O dependencies are replaced; parser, state, KF and controller run whole.
  with pytest.MonkeyPatch.context() as patch:
    params = ModuleType("openpilot.common.params")
    params.Params = MemoryParams
    patch.setitem(sys.modules, params.__name__, params)
    realtime = ModuleType("openpilot.common.realtime")
    realtime.DT_CTRL, realtime.DT_MDL = 0.01, 0.05
    patch.setitem(sys.modules, realtime.__name__, realtime)
    from opendbc.can import CANPacker, CANParser
    import opendbc.car.gm.carstate as state
    import opendbc.car.gm.carcontroller as controller
    import opendbc.car.gm.interface as interface
    import opendbc.car.interfaces as interfaces
    import openpilot.selfdrive.car.cruise as cruise
    for module in (state, controller, interface, interfaces, cruise):
      patch.setattr(module, "Params", MemoryParams)
    patch.setattr(cruise, "CommandReader", lambda *args, **kwargs: NS(read=lambda **kwargs: None, is_repeat=False))
    yield NS(state=state, controller=controller, interface=interface, cruise=cruise,
             CANPacker=CANPacker, CANParser=CANParser)


def build_cp(runtime, candidate=CAR.CHEVROLET_TRAVERSE, alpha=True):
  return runtime.interface.CarInterface.get_params(candidate, gen_empty_fingerprint(), [], alpha, True, False)


def test_traverse_preserves_installed_physical_baseline(runtime):
  cp = build_cp(runtime)
  assert CAR.CHEVROLET_TRAVERSE.config.specs.mass == 2090
  assert cp.mass == pytest.approx(2090 + 136)
  assert cp.centerToFront / cp.wheelbase == pytest.approx(.7)


def parser_state(runtime, candidate=CAR.CHEVROLET_TRAVERSE, flags=0):
  cp = build_cp(runtime, candidate)
  cp.flags |= int(flags)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)  # Register lazily accessed messages before input.
  return ci, runtime.CANPacker(DBC[candidate][Bus.pt])


def frames(packer, raw_kph=95., set_kph=95., reverse=False):
  return [
    packer.make_can_msg("EBCMWheelSpdFront", 0, {"FLWheelSpd": raw_kph, "FRWheelSpd": raw_kph}),
    packer.make_can_msg("EBCMWheelSpdRear", 0, {"RLWheelSpd": raw_kph, "RRWheelSpd": raw_kph,
                                              "RLWheelDir": 2 if reverse else 0, "RRWheelDir": 2 if reverse else 0}),
    packer.make_can_msg("ASCMActiveCruiseControlStatus", 2, {"ACCSpeedSetpoint": set_kph}),
  ]


@pytest.mark.parametrize("flags", [0, GMFlags.SPEED_RELATED_MSG])
def test_real_can_interface_corrects_display_not_motion(runtime, flags):
  ci, packer = parser_state(runtime, flags=flags)
  ret = ci.update([(1_000_000_000, frames(packer))])
  assert ret.vEgo * 3.6 == pytest.approx(95, abs=.0311)
  assert ret.vEgoRaw == pytest.approx(ret.vEgo)
  assert ret.aEgo == pytest.approx(0)
  assert ret.wheelSpeeds.fl == pytest.approx(ret.vEgo)
  # Existing +/-0.5 km/h interface hysteresis is deliberately retained.
  assert round(ret.vEgoCluster * 3.6) == 100
  assert ret.cruiseState.speed * 3.6 == pytest.approx(95)
  assert ret.cruiseState.speedCluster * 3.6 == pytest.approx(100)
  assert not ret.standstill
  assert ret.vCluRatio == pytest.approx(.96 if flags else 0.)


def test_zero_and_reverse_do_not_gain_display_offset(runtime):
  ci, packer = parser_state(runtime)
  zero = ci.update([(1_000_000_000, frames(packer, 0, 0))])
  assert zero.vEgoCluster == zero.cruiseState.speedCluster == 0
  reverse = ci.update([(2_000_000_000, frames(packer, 30, 0, reverse=True))])
  assert reverse.vEgo < 0
  assert reverse.vEgoCluster <= 0
  assert reverse.cruiseState.speedCluster == 0


def test_other_camera_gm_display_unchanged(runtime):
  # was the Bolt EUV until the Bolts took their own measured table (2026-12-04)
  ci, packer = parser_state(runtime, CAR.CHEVROLET_SILVERADO)
  ret = ci.update([(1_000_000_000, frames(packer))])
  assert round(ret.vEgoCluster * 3.6) == 95
  assert ret.cruiseState.speedCluster == ret.cruiseState.speed
  assert ret.vCluRatio == 0.


@pytest.mark.parametrize("candidate", [CAR.CHEVROLET_TRAVERSE, CAR.CHEVROLET_SILVERADO, CAR.CHEVROLET_VOLT])
def test_state_trajectory_changes_only_traverse_display_fields(runtime, candidate):
  changed, packer = parser_state(runtime, candidate)
  original, _ = parser_state(runtime, candidate)
  tree = ast.parse(Path(runtime.state.__file__).read_text())
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "CarState")
  update = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "update")
  update.body = [node for node in update.body if not (isinstance(node, ast.If) and
                 ast.unparse(node.test) == "self.CP.carFingerprint == CAR.CHEVROLET_TRAVERSE")]
  namespace = vars(runtime.state).copy()
  exec(compile(ast.Module(body=[update], type_ignores=[]), "before-display-port", "exec"), namespace)
  original.CS.update = MethodType(namespace["update"], original.CS)
  samples = [0.] * 10 + [i * .5 for i in range(240)] + [120. - i * .5 for i in range(240)] + [0.] * 100
  for tick, raw_speed in enumerate(samples):
    packets = [(1_000_000_000 + tick * 10_000_000, frames(packer, raw_speed, 95.))]
    actual, before = changed.update(packets).to_dict(), original.update(packets).to_dict()
    if candidate == CAR.CHEVROLET_TRAVERSE:
      actual.pop("vEgoCluster")
      before.pop("vEgoCluster")
      actual["cruiseState"].pop("speedCluster")
      before["cruiseState"].pop("speedCluster")
    assert actual == before


@pytest.mark.parametrize("pcm", [False, True])
@pytest.mark.parametrize("mode", [0, 1, 2, 3])
@pytest.mark.parametrize("metric", [False, True])
@pytest.mark.parametrize("candidate", [CAR.CHEVROLET_TRAVERSE, CAR.CHEVROLET_BOLT_EUV])
def test_carrot_cruise_publishes_stock_display_without_rescaling_target(runtime, pcm, mode, metric, candidate):
  cp = build_cp(runtime, candidate, alpha=not pcm)
  helper = runtime.cruise.VCruiseCarrot(cp)
  helper.params.values["SpeedFromPCM"] = mode
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 80.
  helper.cruise_state_available_last = True
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  cs = structs.CarState(gearShifter="drive", vEgo=70/3.6, vEgoCluster=75/3.6,
                       cruiseState={"available": True, "enabled": True, "speed": 95/3.6, "speedCluster": 100/3.6})
  sm = {"carControl": structs.CarControl(enabled=True), "carrotMan": NS()}
  class Messages(dict):
    alive = dict.fromkeys(("carrotMan", "longitudinalPlan", "radarState", "drivingModelData"), False)
    valid = alive
    seen = alive
  helper.update_v_cruise(cs, Messages(sm), metric)
  # The Bolt EUV on the stock ACC shows the stock set speed too since 2026-12-04 (openpilot sends it only cancel).
  stock_display = pcm and (candidate in (CAR.CHEVROLET_TRAVERSE, CAR.CHEVROLET_BOLT_EUV) or mode == 1)
  assert helper.v_cruise_cluster_kph == pytest.approx(100 if stock_display else 80)
  # The Traverse's target is not rescaled. A Bolt's PCM set speed is taken in cluster numbers, which the planner's
  # vCluRatio turns back into wheel speed (the Bolt cluster table, 2026-12-04).
  pcm_target = 100 if candidate == CAR.CHEVROLET_BOLT_EUV else 95
  assert helper.v_cruise_kph == pytest.approx(pcm_target if pcm and mode == 1 else 80)


def controller_state():
  out = structs.CarState(vEgo=10., standstill=False)
  out.cruiseState.enabled = True
  # Same defaults as GM CarState.__init__, including the Trailblazer camera-long stock references.
  return NS(out=out, loopback_lka_steering_cmd_ts_nanos=0, loopback_lka_steering_cmd_updated=False,
            cam_lka_steering_cmd_counter=0, pt_lka_steering_cmd_counter=0, buttons_counter=0,
            pcm_acc_status=0, pscm_status=defaultdict(int),
            cam_ascm_2cb_counter=0, cam_ascm_2cb_counter_updated=False, cam_ascm_2cb_counter_ts_nanos=0,
            cam_stock_long_active=None, cam_stock_long_cancel=False, cam_acc_status=None, cam_fcw_alert=0)


@pytest.mark.parametrize("active", [False, True])
@pytest.mark.parametrize("accel", [-3., 0., 1.])
@pytest.mark.parametrize("set_kph", [0., 70., 100., 255.])
def test_dashboard_only_can_difference(runtime, monkeypatch, active, accel, set_kph):
  cp = build_cp(runtime)
  changed = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAVERSE], cp)
  original = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAVERSE], cp)
  cc = structs.CarControl(enabled=active, longActive=active)
  cc.actuators.accel = accel
  cc.actuators.longControlState = "pid" if active else "off"
  cc.hudControl.setSpeed = set_kph / 3.6
  state = controller_state()
  parser = runtime.CANParser(DBC[CAR.CHEVROLET_TRAVERSE][Bus.pt], [("ASCMActiveCruiseControlStatus", 25)], 0)
  baseline_parser = runtime.CANParser(DBC[CAR.CHEVROLET_TRAVERSE][Bus.pt], [("ASCMActiveCruiseControlStatus", 25)], 0)
  corrected_speed = runtime.controller.get_acc_dashboard_speed_kph
  for tick in range(100):
    now = 1_000_000_000 + tick * 10_000_000
    output, sends = changed.update(cc.as_reader(), state, now)
    monkeypatch.setattr(runtime.controller, "get_acc_dashboard_speed_kph", lambda cp, speed: speed)
    baseline, old_sends = original.update(cc.as_reader(), state, now)
    monkeypatch.setattr(runtime.controller, "get_acc_dashboard_speed_kph", corrected_speed)
    assert output.to_dict() == baseline.to_dict()
    assert [(a, d, b) for a, d, b in sends if a != 0x370] == [(a, d, b) for a, d, b in old_sends if a != 0x370]
    dashboards = [msg for msg in sends if msg[0] == 0x370]
    if dashboards:
      parser.update([(now, dashboards)])
      baseline_parser.update([(now, [msg for msg in old_sends if msg[0] == 0x370])])
      expected = cluster_speed.gm_raw_display_kph_from_cluster_display_kph(set_kph if set_kph < 252 else 0)
      assert parser.vl["ASCMActiveCruiseControlStatus"]["ACCSpeedSetpoint"] == pytest.approx(expected)
      actual = dict(parser.vl["ASCMActiveCruiseControlStatus"])
      before = dict(baseline_parser.vl["ASCMActiveCruiseControlStatus"])
      actual.pop("ACCSpeedSetpoint")
      before.pop("ACCSpeedSetpoint")
      assert actual == before


@pytest.mark.parametrize("main_on,engaged,can_valid,bars,expected", [
  (False, False, True, 2, 0),
  (False, True, True, 2, 0),
  (True, False, True, 1, 1),
  (True, False, True, 2, 2),
  (True, False, True, 3, 3),
  (True, False, True, 4, 3),
  (True, True, True, 2, 2),
  (True, True, True, 4, 3),
  (True, False, False, 2, 0),
  (True, True, False, 2, 0),
])
def test_traverse_dashboard_gap_follows_acc_main(runtime, monkeypatch, main_on, engaged, can_valid, bars, expected):
  candidate = CAR.CHEVROLET_TRAVERSE
  cp = build_cp(runtime)
  controller = runtime.controller.CarController(DBC[candidate], cp)
  baseline = runtime.controller.CarController(DBC[candidate], cp)
  state = controller_state()
  state.out.canValid = can_valid
  state.out.cruiseState.available = main_on
  state.out.cruiseState.enabled = engaged
  cc = structs.CarControl(enabled=engaged, longActive=engaged)
  cc.actuators.longControlState = "pid" if engaged else "off"
  cc.hudControl.setSpeed = 80 / 3.6
  cc.hudControl.leadDistanceBars = bars
  cc.hudControl.leadVisible = True
  cc.hudControl.visualAlert = "fcw"
  now = 1_000_000_000

  output, sends = controller.update(cc.as_reader(), state, now)
  encode_dashboard = runtime.controller.gmcan.create_acc_dashboard_command
  with monkeypatch.context() as patch:
    patch.setattr(runtime.controller.gmcan, "create_acc_dashboard_command", lambda *args, **kwargs: encode_dashboard(*args))
    before, old_sends = baseline.update(cc.as_reader(), state, now)
  assert output.to_dict() == before.to_dict()
  assert [m for m in sends if m[0] != 0x370] == [m for m in old_sends if m[0] != 0x370]
  dash, = [m for m in sends if m[0] == 0x370]
  old_dash, = [m for m in old_sends if m[0] == 0x370]
  assert dash[2] == old_dash[2] == 0
  assert dash[1][:2] == old_dash[1][:2]
  assert (dash[1][2] ^ old_dash[1][2]) & ~0x30 == 0
  assert dash[1][3:] == old_dash[1][3:]
  parser = runtime.CANParser(DBC[candidate][Bus.pt], [("ASCMActiveCruiseControlStatus", 25)], 0)
  parser.update([(now, [dash])])
  values = parser.vl["ASCMActiveCruiseControlStatus"]
  assert values["ACCGapLevel"] == expected
  assert values["ACCCmdActive"] == int(engaged)


@pytest.mark.parametrize("candidate,alpha,remove_sdgm,sends_dashboard,standby_gap", [
  # the Bolt EUV on camera long shows its gap in standby too since 2026-11-28, as the Bolt ACC with pedal in mode 1 (its
  # stock camera does: test_bolt_acc_pedal.test_cluster_gap_shows_before_engaging)
  (CAR.CHEVROLET_BOLT_EUV, True, False, True, 2),
  (CAR.CHEVROLET_TRAVERSE, True, True, True, 0),
  (CAR.CHEVROLET_TRAVERSE, False, False, False, 0),
])
def test_other_gm_paths_keep_standby_gap_behavior(runtime, candidate, alpha, remove_sdgm, sends_dashboard, standby_gap):
  cp = build_cp(runtime, candidate, alpha)
  if remove_sdgm:
    cp.safetyConfigs[0].safetyParam &= ~GMSafetyFlags.HW_SDGM.value
  controller = runtime.controller.CarController(DBC[candidate], cp)
  state = controller_state()
  state.out.canValid = state.out.cruiseState.available = True
  state.out.cruiseState.enabled = False
  cc = structs.CarControl()
  cc.hudControl.leadDistanceBars = 2
  now = 1_000_000_000
  _, sends = controller.update(cc.as_reader(), state, now)
  dashboards = [m for m in sends if m[0] == 0x370]
  assert len(dashboards) == int(sends_dashboard)
  if dashboards:
    parser = runtime.CANParser(DBC[candidate][Bus.pt], [("ASCMActiveCruiseControlStatus", 25)], 0)
    parser.update([(now, dashboards)])
    assert parser.vl["ASCMActiveCruiseControlStatus"]["ACCGapLevel"] == standby_gap
    assert parser.vl["ASCMActiveCruiseControlStatus"]["ACCCmdActive"] == 0


MALIBUS = (CAR.CHEVROLET_MALIBU, CAR.CHEVROLET_MALIBU_CC, CAR.CHEVROLET_MALIBU_ASCM)
BOLTS = (CAR.CHEVROLET_BOLT_EUV, CAR.CHEVROLET_BOLT_ACC_PEDAL, CAR.CHEVROLET_BOLT_CC)


def test_non_traverse_dashboard_passthrough(runtime):
  for candidate in CAR:
    if candidate != CAR.CHEVROLET_TRAVERSE and candidate not in MALIBUS and candidate not in BOLTS:
      assert runtime.controller.get_acc_dashboard_speed_kph(NS(carFingerprint=candidate), 100.) == 100.


def test_controlsd_hud_selects_set_not_transient_slowdown():
  # Execute the exact display-selection block without starting controls/modeld.
  root = Path(__file__).resolve().parents[5]
  tree = ast.parse((root / "openpilot/selfdrive/controls/controlsd.py").read_text())
  block = next(node for node in ast.walk(tree) if isinstance(node, ast.If) and
               ast.unparse(node.test) == "self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE")
  code = compile(ast.Module(body=[block], type_ignores=[]), "controlsd-display", "exec")
  for pcm in (True, False):
    for mode in range(4):
      for x_state in (0, 3):
        hud = NS()
        namespace = dict(self=NS(CP=NS(carFingerprint=CAR.CHEVROLET_TRAVERSE, pcmCruise=pcm),
                                 params=NS(get_int=lambda key: mode)), CS=NS(vCruiseCluster=100),
                         lp=NS(xState=x_state), hudControl=hud, GM_CAR=CAR, CV=CV,
                         desired_kph=50, setSpeed=40 / 3.6)
        exec(code, namespace)
        assert hud.setSpeed * 3.6 == pytest.approx(100)


def test_controlsd_non_traverse_selection_unchanged():
  root = Path(__file__).resolve().parents[5]
  tree = ast.parse((root / "openpilot/selfdrive/controls/controlsd.py").read_text())
  block = next(node for node in ast.walk(tree) if isinstance(node, ast.If) and
               ast.unparse(node.test) == "self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE")
  code = compile(ast.Module(body=[block], type_ignores=[]), "controlsd-display", "exec")
  old_code = compile(ast.Module(body=block.orelse, type_ignores=[]), "controlsd-before-display", "exec")
  for pcm in (True, False):
    for mode in range(4):
      for x_state in (0, 3):
        namespace = dict(self=NS(CP=NS(carFingerprint=CAR.CHEVROLET_BOLT_EUV, pcmCruise=pcm),
                                 params=NS(get_int=lambda key: mode)), CS=NS(vCruiseCluster=100),
                         lp=NS(xState=x_state), hudControl=NS(), GM_CAR=CAR, CV=CV,
                         desired_kph=50, setSpeed=40 / 3.6)
        exec(old_code, namespace)
        before = namespace["hudControl"].setSpeed
        exec(code, namespace)
        assert namespace["hudControl"].setSpeed == before


# --- Malibu like the Traverse (user request 2026-11-20) -----------------------------------------------------------
def test_malibu_ratio_is_the_measured_one():
  # ECMVehicleSpeed / vEgo on the 2026-11-19 Malibu ASCM log: 1.045-1.048 at 15-70 km/h
  assert cluster_speed.MALIBU_CLUSTER_RATIO == pytest.approx(1.046)
  assert cluster_speed.gm_malibu_cluster_speed_from_raw_ms(0.) == 0.
  assert cluster_speed.gm_malibu_cluster_speed_from_raw_ms(-1.) == -1.
  for kph in (20., 58.5, 100.):
    shown = cluster_speed.gm_malibu_cluster_speed_from_raw_ms(kph / 3.6) * 3.6
    assert cluster_speed.gm_malibu_raw_display_kph_from_cluster_display_kph(shown) == pytest.approx(kph)


@pytest.mark.parametrize("candidate", MALIBUS)
def test_malibu_shows_cluster_speeds_without_changing_motion(runtime, candidate):
  ci, packer = parser_state(runtime, candidate)
  ret = ci.update([(1_000_000_000, frames(packer, 95., 95.))])
  assert ret.vEgo * 3.6 == pytest.approx(95, abs=.0311)  # motion is untouched
  assert ret.vEgoRaw == pytest.approx(ret.vEgo)
  assert ret.vEgoCluster * 3.6 == pytest.approx(95 * 1.046, abs=.6)  # interface hysteresis is 0.5 km/h
  if candidate != CAR.CHEVROLET_MALIBU_ASCM:
    # openpilot long (ASCM replacement) or 0x3D1 cruise control: no stock 0x370 set speed is read, 0 in this frame
    assert ret.cruiseState.speedCluster == ret.cruiseState.speed == 0
  else:
    assert ret.cruiseState.speed * 3.6 == pytest.approx(95)
    assert ret.cruiseState.speedCluster * 3.6 == pytest.approx(95 * 1.046)
  assert ret.vCluRatio == pytest.approx(1 / 1.046)


def test_a_malibu_with_the_cluster_speed_message_keeps_it(runtime):
  ci, packer = parser_state(runtime, CAR.CHEVROLET_MALIBU_ASCM, flags=GMFlags.SPEED_RELATED_MSG)
  ret = ci.update([(1_000_000_000, frames(packer, 95., 95.))])
  assert ret.vCluRatio == pytest.approx(.96)  # the SPEED_RELATED path, unchanged
  assert ret.cruiseState.speedCluster * 3.6 == pytest.approx(95 * 1.046)


def test_zero_and_reverse_malibu_get_no_offset(runtime):
  ci, packer = parser_state(runtime, CAR.CHEVROLET_MALIBU_ASCM)
  zero = ci.update([(1_000_000_000, frames(packer, 0, 0))])
  assert zero.vEgoCluster == zero.cruiseState.speedCluster == 0
  reverse = ci.update([(2_000_000_000, frames(packer, 30, 0, reverse=True))])
  assert reverse.vEgo < 0 and reverse.vEgoCluster <= 0


@pytest.mark.parametrize("candidate", MALIBUS)
def test_malibu_dashboard_set_speed_goes_back_to_raw(runtime, candidate):
  assert runtime.controller.get_acc_dashboard_speed_kph(NS(carFingerprint=candidate), 104.6) == pytest.approx(100.)
  assert runtime.controller.get_acc_dashboard_speed_kph(NS(carFingerprint=candidate), 0.) == 0.


@pytest.mark.parametrize("mode", [0, 1, 2, 3])
@pytest.mark.parametrize("metric", [False, True])
def test_stock_acc_malibu_shows_the_stock_set_speed_in_every_mode(runtime, mode, metric):
  cp = build_cp(runtime, CAR.CHEVROLET_MALIBU_ASCM)
  assert cp.pcmCruise
  helper = runtime.cruise.VCruiseCarrot(cp)
  helper.params.values["SpeedFromPCM"] = mode
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 80.
  helper.cruise_state_available_last = True
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  cs = structs.CarState(gearShifter="drive", vEgo=70/3.6, vEgoCluster=73/3.6,
                       cruiseState={"available": True, "enabled": True, "speed": 95/3.6, "speedCluster": 99.37/3.6})
  sm = {"carControl": structs.CarControl(enabled=True), "carrotMan": NS()}
  class Messages(dict):
    alive = dict.fromkeys(("carrotMan", "longitudinalPlan", "radarState", "drivingModelData"), False)
    valid = alive
    seen = alive
  helper.update_v_cruise(cs, Messages(sm), metric)
  assert helper.v_cruise_cluster_kph == pytest.approx(99.37)  # the cluster's set speed, whatever SpeedFromPCM is
  assert helper.v_cruise_kph == pytest.approx(95 if mode == 1 else 80)  # the control target is not rescaled


@pytest.mark.parametrize("mode", [0, 2, 3])
def test_malibu_cc_keeps_showing_its_own_target(runtime, mode):
  # openpilot drives the Malibu CC with cruise buttons while it reports pcmCruise: its target stays on screen
  cp = build_cp(runtime, CAR.CHEVROLET_MALIBU_CC)
  helper = runtime.cruise.VCruiseCarrot(cp)
  helper.params.values["SpeedFromPCM"] = mode
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 100.
  helper.cruise_state_available_last = True
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  cs = structs.CarState(gearShifter="drive", vEgo=60/3.6, vEgoCluster=62.76/3.6,
                       cruiseState={"available": True, "enabled": True, "speed": 65/3.6, "speedCluster": 67.99/3.6})
  sm = {"carControl": structs.CarControl(enabled=True), "carrotMan": NS()}
  class Messages(dict):
    alive = dict.fromkeys(("carrotMan", "longitudinalPlan", "radarState", "drivingModelData"), False)
    valid = alive
    seen = alive
  helper.update_v_cruise(cs, Messages(sm), True)
  assert helper.v_cruise_cluster_kph == pytest.approx(100.)
  assert helper.v_cruise_kph == pytest.approx(100.)


def test_controlsd_hud_shows_the_malibu_set_speed():
  root = Path(__file__).resolve().parents[5]
  tree = ast.parse((root / "openpilot/selfdrive/controls/controlsd.py").read_text())
  block = next(node for node in ast.walk(tree) if isinstance(node, ast.If) and
               ast.unparse(node.test) == "self.CP.carFingerprint == GM_CAR.CHEVROLET_TRAVERSE")
  code = compile(ast.Module(body=[block], type_ignores=[]), "controlsd-display", "exec")
  for candidate in MALIBUS:
    for pcm in (True, False):
      for mode in range(4):
        for x_state in (0, 3):
          hud = NS()
          namespace = dict(self=NS(CP=NS(carFingerprint=candidate, pcmCruise=pcm), params=NS(get_int=lambda key: mode)),
                           CS=NS(vCruiseCluster=100), lp=NS(xState=x_state), hudControl=hud, GM_CAR=CAR, CV=CV,
                           desired_kph=50, setSpeed=40 / 3.6)
          exec(code, namespace)
          assert hud.setSpeed * 3.6 == pytest.approx(100)


# --- Bolt: the user's measured table (user request 2026-12-04) -----------------------------------------------------------
def test_bolt_cars_are_the_three_bolts():
  assert BOLT_CLUSTER_CAR == set(BOLTS)
  assert not BOLT_CLUSTER_CAR & (MALIBU_CLUSTER_CAR | {CAR.CHEVROLET_TRAVERSE})


# The user's message of 2026-12-04, as sent ("차량X 콤마Y"), kept apart from the implementation's tuple.
BOLT_USER_MEASUREMENT = """차량5 콤마5
차량10 콤마 10
차량21 콤마20
차량25 콤마24
차량32 콤마30
차량35 콤마33
차량40 콤마37
차량45 콤마42
차량50 콤마47
차량55 콤마51
차량60 콤마56
차량65 콤마61
차량70 콤마66
차량75 콤마 71
차량80 콤마76
차량85 콤마81
차량90 콤마86
차량95 콤마90
차량100 콤마95
차량105 콤마100
차량110 콤마105
차량115 콤마110
차량120 콤마115
차량125 콤마120
차량130 콤마124
차량135 콤마129
차량140 콤마134
차량145 콤마139
차량150 콤마144
차량155 콤마149
차량160 콤마153
차량165 콤마158
차량168 콤마161"""


def test_bolt_table_is_the_users_measurement():
  import re
  pairs = tuple((float(a), float(b)) for a, b in re.findall(r"차량\s*(\d+)\s*콤마\s*(\d+)", BOLT_USER_MEASUREMENT))
  assert len(pairs) == 33
  assert cluster_speed._BOLT_CLUSTER_TO_RAW_DISPLAY_TABLE == pairs


@pytest.mark.parametrize("display,raw", cluster_speed._BOLT_CLUSTER_TO_RAW_DISPLAY_TABLE)
def test_every_bolt_sample_both_ways(display, raw):
  # the user's pairs: the cluster's ACC set speed `display` when the comma sent and showed `raw`
  assert cluster_speed.gm_bolt_cluster_display_kph_from_raw_display_kph(raw) == pytest.approx(display)
  assert cluster_speed.gm_bolt_raw_display_kph_from_cluster_display_kph(display) == pytest.approx(raw)
  assert cluster_speed.gm_bolt_cluster_speed_from_raw_ms(raw / 3.6) * 3.6 == pytest.approx(display)


def test_bolt_table_is_monotonic_and_ends_extrapolate():
  table = cluster_speed._BOLT_CLUSTER_TO_RAW_DISPLAY_TABLE
  assert all(a[0] < b[0] and a[1] < b[1] for a, b in zip(table, table[1:]))
  to_cluster = cluster_speed.gm_bolt_cluster_display_kph_from_raw_display_kph
  assert to_cluster(2.) == pytest.approx(2.)  # 1:1 below 10 km/h, as measured at 5 and 10
  assert to_cluster(170.) == pytest.approx(177.)  # the last step (158 -> 165, 161 -> 168) carried on
  for value in (0., -3., float("nan")):
    for fn in (to_cluster, cluster_speed.gm_bolt_raw_display_kph_from_cluster_display_kph,
               cluster_speed.gm_bolt_cluster_speed_from_raw_ms):
      out = fn(value)
      assert out == value or (out != out and value != value)
    assert cluster_speed.gm_bolt_cluster_ratio(value) == 1.
  # just after a stop vEgo can be a few 1e-16 m/s (rlog 0000005b--a8dd19d66c--12): never a division by zero
  for value in (1e-300, 1.1646804933398096e-16, .1 / 3.6, 1. / 3.6):
    assert cluster_speed.gm_bolt_cluster_ratio(value) == 1.
  assert cluster_speed.gm_bolt_cluster_ratio(5. / 3.6) == pytest.approx(1.)


def bolt_parser_state(runtime, candidate, flags=0):
  """parser_state with the factory camera present (the empty fingerprint flags NO_CAMERA), so the camera's 0x370 set
  speed is read as on these cars."""
  cp = build_cp(runtime, candidate)
  cp.flags = (int(cp.flags) & ~GMFlags.NO_CAMERA.value) | int(flags)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)
  return ci, runtime.CANPacker(DBC[candidate][Bus.pt])


@pytest.mark.parametrize("candidate", BOLTS)
def test_bolt_shows_cluster_speeds_without_changing_motion(runtime, candidate):
  ci, packer = bolt_parser_state(runtime, candidate)
  ret = ci.update([(1_000_000_000, frames(packer, 95., 95.))])
  assert ret.vEgo * 3.6 == pytest.approx(95, abs=.0311)  # motion is untouched
  assert ret.vEgoRaw == pytest.approx(ret.vEgo)
  assert ret.aEgo == pytest.approx(0)
  assert ret.wheelSpeeds.fl == pytest.approx(ret.vEgo)
  assert ret.vEgoCluster * 3.6 == pytest.approx(100, abs=.6)  # interface hysteresis is 0.5 km/h
  assert ret.vCluRatio == pytest.approx(ret.vEgo / cluster_speed.gm_bolt_cluster_speed_from_raw_ms(ret.vEgo))
  assert ret.vCluRatio == pytest.approx(.95, abs=.001)
  if candidate == CAR.CHEVROLET_BOLT_CC:
    # CC-only: the set speed is the ECM's 0x3D1, absent in these frames
    assert ret.cruiseState.speedCluster == ret.cruiseState.speed == 0
  else:
    assert ret.cruiseState.speed * 3.6 == pytest.approx(95)
    assert ret.cruiseState.speedCluster * 3.6 == pytest.approx(100)


def test_a_bolt_with_the_cluster_speed_message_still_takes_the_table(runtime):
  # 0x260 is in the stored Bolt fingerprints: its fixed .96 would disagree with the table the 0x370 set speed goes through
  ci, packer = bolt_parser_state(runtime, CAR.CHEVROLET_BOLT_EUV, flags=GMFlags.SPEED_RELATED_MSG)
  ret = ci.update([(1_000_000_000, frames(packer, 95., 95.) +
                    [packer.make_can_msg("SPEED_RELATED", 0, {"ClusterSpeed": 77.})])])
  assert ret.vEgo * 3.6 == pytest.approx(95, abs=.0311)
  assert ret.vEgoCluster * 3.6 == pytest.approx(100, abs=.6)
  assert ret.vCluRatio == pytest.approx(cluster_speed.gm_bolt_cluster_ratio(ret.vEgo))
  assert ret.cruiseState.speedCluster * 3.6 == pytest.approx(100)


@pytest.mark.parametrize("candidate", BOLTS)
def test_bolts_never_read_the_cluster_speed_message(runtime, candidate):
  # Codex R2: reading 0x260 registers it as required (canValid drops when it stops) and its speed would come back in
  # reverse, where the table leaves vEgoCluster alone. A Bolt with the flag behaves exactly like one without it.
  traverse, _ = parser_state(runtime, flags=GMFlags.SPEED_RELATED_MSG)
  assert 608 in traverse.can_parsers[Bus.pt].addresses
  flagged, packer = bolt_parser_state(runtime, candidate, flags=GMFlags.SPEED_RELATED_MSG)
  plain, _ = bolt_parser_state(runtime, candidate)
  assert 608 not in flagged.can_parsers[Bus.pt].addresses
  cluster = [packer.make_can_msg("SPEED_RELATED", 0, {"ClusterSpeed": 6.})]
  for tick, (raw_kph, reverse) in enumerate([(.72, False), (0., False), (.72, True), (8., True), (30., False)]):
    t = 1_000_000_000 + tick * 10_000_000
    with_flag = flagged.update([(t, frames(packer, raw_kph, 95., reverse=reverse) + cluster)])
    without = plain.update([(t, frames(packer, raw_kph, 95., reverse=reverse))])
    for field in ("vEgo", "vEgoCluster", "vCluRatio"):
      assert getattr(with_flag, field) == getattr(without, field), (tick, field)
    assert with_flag.cruiseState.speedCluster == without.cruiseState.speedCluster


@pytest.mark.parametrize("candidate", BOLTS)
def test_zero_and_reverse_bolt_get_no_offset(runtime, candidate):
  ci, packer = parser_state(runtime, candidate)
  zero = ci.update([(1_000_000_000, frames(packer, 0, 0))])
  assert zero.vEgoCluster == zero.cruiseState.speedCluster == 0
  assert zero.vCluRatio == 1.
  reverse = ci.update([(2_000_000_000, frames(packer, 30, 0, reverse=True))])
  assert reverse.vEgo < 0 and reverse.vEgoCluster <= 0
  assert reverse.vCluRatio == 1.


@pytest.mark.parametrize("candidate", BOLTS)
def test_bolt_state_trajectory_changes_only_display_fields_and_ratio(runtime, candidate):
  changed, packer = parser_state(runtime, candidate)
  original, _ = parser_state(runtime, candidate)
  tree = ast.parse(Path(runtime.state.__file__).read_text())
  cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "CarState")
  update = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "update")
  bolt_blocks = [node for node in update.body if isinstance(node, ast.If) and
                 ast.unparse(node.test) == "self.CP.carFingerprint in BOLT_CLUSTER_CAR"]
  assert len(bolt_blocks) == 1
  update.body = [node for node in update.body if node not in bolt_blocks]
  namespace = vars(runtime.state).copy()
  exec(compile(ast.Module(body=[update], type_ignores=[]), "before-bolt-table", "exec"), namespace)
  original.CS.update = MethodType(namespace["update"], original.CS)
  samples = [0.] * 10 + [i * .5 for i in range(240)] + [120. - i * .5 for i in range(240)] + [0.] * 100
  for tick, raw_speed in enumerate(samples):
    packets = [(1_000_000_000 + tick * 10_000_000, frames(packer, raw_speed, 95.))]
    actual, before = changed.update(packets).to_dict(), original.update(packets).to_dict()
    for state in (actual, before):
      state.pop("vEgoCluster")
      state.pop("vCluRatio", None)
      state["cruiseState"].pop("speedCluster")
    assert actual == before


@pytest.mark.parametrize("kph", [k / 2 for k in range(1, 340)])
def test_bolt_set_keeps_the_speed(kph):
  # SET takes vEgoCluster as the set speed; the planner drives set x vCluRatio, which is the speed SET was pressed at
  v = kph / 3.6
  assert cluster_speed.gm_bolt_cluster_speed_from_raw_ms(v) * cluster_speed.gm_bolt_cluster_ratio(v) == pytest.approx(v)


@pytest.mark.parametrize("set_kph", range(10, 169))
def test_bolt_steady_set_speed_settles_where_the_cluster_reads_it(set_kph):
  # The planner's target is set x vCluRatio(current speed). Followed from a standstill and from 20 km/h above, the target
  # settles where the cluster shows the set speed (raw = the table's inverse), as the cluster's set speed display does.
  expected = cluster_speed.gm_bolt_raw_display_kph_from_cluster_display_kph(set_kph)
  for v_kph in (0., set_kph + 20.):
    for _ in range(200):
      v_kph = set_kph * cluster_speed.gm_bolt_cluster_ratio(v_kph / 3.6)
    assert v_kph == pytest.approx(expected, abs=1e-6)
    assert cluster_speed.gm_bolt_cluster_display_kph_from_raw_display_kph(v_kph) == pytest.approx(set_kph, abs=1e-6)


@pytest.mark.parametrize("band,bound", [(2., .41), (5., .82)])
def test_bolt_target_near_the_set_speed_is_close_to_the_tables(band, bound):
  # vCluRatio is taken at the current speed, so while the car is still away from the set speed the target is not exactly
  # the table's inverse (Codex review R1: set 100 at 37 km/h gives 92.5, not 95). Within a few km/h of it, where the
  # target matters, it stays close: at most 0.40 km/h off within 2 km/h and 0.81 within 5 (every set speed 20..168).
  worst = 0.
  for set_kph in range(20, 169):
    exact = cluster_speed.gm_bolt_raw_display_kph_from_cluster_display_kph(set_kph)
    for step in range(int(band * 20) + 1):
      v_kph = exact - band + step * .1
      worst = max(worst, abs(set_kph * cluster_speed.gm_bolt_cluster_ratio(v_kph / 3.6) - exact))
  assert worst < bound


@pytest.mark.parametrize("mode", [1, 2])
def test_no_acc_bolt_on_button_long_takes_the_pcm_set_speed_in_cluster_numbers(runtime, mode):
  # The No-ACC Bolt without a pedal runs openpilot long by pressing the ECM's cruise buttons and reports pcmCruise. With
  # SpeedFromPCM 1 the set speed is the ECM's (0x3D1, raw); taken raw, the planner's vCluRatio would aim below it, and
  # the buttons would then press DECEL_SET at the set speed itself, lowering it again and again (Codex review R1).
  cp = build_cp(runtime, CAR.CHEVROLET_BOLT_CC)
  assert cp.pcmCruise
  helper = runtime.cruise.VCruiseCarrot(cp)
  helper.params.values["SpeedFromPCM"] = mode
  helper.v_cruise_kph = helper.v_cruise_cluster_kph = 80.
  helper.cruise_state_available_last = True
  helper._gas_pressed_count = helper._brake_pressed_count = -2
  raw = 95 / 3.6
  cs = structs.CarState(gearShifter="drive", vEgo=raw, vEgoCluster=cluster_speed.gm_bolt_cluster_speed_from_raw_ms(raw),
                       cruiseState={"available": True, "enabled": True, "speed": raw,
                                    "speedCluster": cluster_speed.gm_bolt_cluster_speed_from_raw_ms(raw)})
  sm = {"carControl": structs.CarControl(enabled=True), "carrotMan": NS()}
  class Messages(dict):
    alive = dict.fromkeys(("carrotMan", "longitudinalPlan", "radarState", "drivingModelData"), False)
    valid = alive
    seen = alive
  helper.update_v_cruise(cs, Messages(sm), True)
  if mode == 1:
    assert helper.v_cruise_kph == pytest.approx(100)
    # the planner's target at the ECM's set speed is that set speed: no DECEL_SET from a target below it
    assert helper.v_cruise_kph * cluster_speed.gm_bolt_cluster_ratio(raw) == pytest.approx(95)
  else:
    assert helper.v_cruise_kph == pytest.approx(80)  # Carrot's own target, in cluster numbers already
  # openpilot drives this one with buttons, so its own target stays on screen (not a stock-display car)
  assert helper.v_cruise_cluster_kph == pytest.approx(100 if mode == 1 else 80)


@pytest.mark.parametrize("candidate", BOLTS)
def test_bolt_dashboard_set_speed_goes_back_to_raw(runtime, candidate):
  speed = runtime.controller.get_acc_dashboard_speed_kph
  assert speed(NS(carFingerprint=candidate), 100.) == pytest.approx(95.)
  assert speed(NS(carFingerprint=candidate), 90.) == pytest.approx(86.)
  assert speed(NS(carFingerprint=candidate), 0.) == 0.
