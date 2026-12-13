"""Traverse with a comma pedal (traverse_pedal.py): CarParams, CarState gas, the standstill tap through the real controller
and CAN codec, and the compiled panda hooks. No vehicle I/O."""
# ruff: noqa: INP001
import ctypes

import pytest

from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.gm.fingerprints import FINGERPRINTS
from opendbc.car.gm.manual_auto_hold import manual_hold_supported
from opendbc.car.gm.traverse_pedal import TAP_DEFAULT, TAP_MAX, TAP_MAX_COMMANDS, TraversePedalTap, supports_traverse_pedal, \
  tap_strength
from opendbc.car.gm.values import AccState, CAR, DBC, GMSafetyFlags
from opendbc.car.gm.tests.test_display_speed import controller_state, runtime  # noqa: F401

TRAVERSE = CAR.CHEVROLET_TRAVERSE
PEDAL_MSG = 0x201


def fingerprint(pedal, real=True):
  fp = gen_empty_fingerprint()
  if real:
    fp[0] = dict(FINGERPRINTS[TRAVERSE][0])
  if pedal:
    fp[0][PEDAL_MSG] = 6
  return fp


def traverse_cp(runtime, pedal=True, alpha=True, real=True):
  return runtime.interface.CarInterface.get_params(TRAVERSE, fingerprint(pedal, real), [], alpha, True, False)


# --- CarParams


@pytest.mark.parametrize("real", [True, False])
@pytest.mark.parametrize("alpha", [True, False])
def test_car_params_change_only_with_the_pedal_on_openpilot_long(runtime, alpha, real):
  without, with_pedal = traverse_cp(runtime, False, alpha, real), traverse_cp(runtime, True, alpha, real)
  before, after = without.to_dict(), with_pedal.to_dict()
  if not alpha:
    assert before == after  # the stock ACC leaves the pedal alone
    assert not with_pedal.enableGasInterceptorDEPRECATED and not supports_traverse_pedal(with_pedal)
    return
  assert with_pedal.enableGasInterceptorDEPRECATED and not without.enableGasInterceptorDEPRECATED
  assert (without.startAccel, with_pedal.startAccel) == (2.0, 1.0)
  required = (GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.HW_SDGM | GMSafetyFlags.MANUAL_AUTO_HOLD)
  assert without.safetyConfigs[0].safetyParam & required == required
  assert with_pedal.safetyConfigs[0].safetyParam == without.safetyConfigs[0].safetyParam | GMSafetyFlags.GAS_INTERCEPTOR
  assert supports_traverse_pedal(with_pedal) and not supports_traverse_pedal(without)
  assert manual_hold_supported(with_pedal) and manual_hold_supported(without)
  for key in ("enableGasInterceptorDEPRECATED", "startAccel", "safetyConfigs"):
    before.pop(key)
    after.pop(key)
  assert before == after  # stop/start speeds, autoResumeSng, networkLocation, pcmCruise, tuning: all the Traverse's own


# --- CarState


def traverse_gas_pressed(runtime, raw1, raw2):
  cp = traverse_cp(runtime)
  ci = runtime.interface.CarInterface.__new__(runtime.interface.CarInterface)
  ci.CS = runtime.state.CarState(cp)
  ci.can_parsers = ci.CS.get_can_parsers(cp)
  ci.v_ego_cluster_seen = False
  ci.CS.update(ci.can_parsers)  # first access registers GAS_SENSOR
  packer = runtime.CANPacker(DBC[TRAVERSE][Bus.pt])
  (scale1, offset1), (scale2, offset2) = runtime.state.INTERCEPTOR_GAS_SCALE
  ret = None
  for tick in range(5):
    frame = packer.make_can_msg("GAS_SENSOR", 0, {"INTERCEPTOR_GAS": raw1 * scale1 + offset1,
                                                  "INTERCEPTOR_GAS2": raw2 * scale2 + offset2})
    ret = ci.update([(1_000_000_000 + tick * 10_000_000, [frame])])
  return bool(ret.gasPressed)


@pytest.mark.parametrize("raw1,raw2", [(475, 475), (550, 550), (551, 550), (551, 551), (733, 367), (734, 368), (760, 342),
                                       (1100, 0), (1102, 1), (600, 600)])
def test_gas_pressed_is_the_pandas_decision(runtime, raw1, raw2):
  """The panda's (track1 + track2) // 2 > 550 on the same frame: the pedal resting near 475 is no press (the generic 4
  would have read about 3 as nearly pressed), and host and panda see the same edges."""
  assert traverse_gas_pressed(runtime, raw1, raw2) == ((raw1 + raw2) // 2 > 550)


# --- the tap itself


def cc(long_active=True, state="starting"):
  control = structs.CarControl(enabled=long_active, longActive=long_active)
  control.actuators.longControlState = state
  return control.as_reader()


def cs(pcm=AccState.STANDSTILL, v=0., gas=False, brake=False):
  state = controller_state()
  state.out = structs.CarState(vEgo=v, gasPressed=gas, brakePressed=brake, standstill=abs(v) < 0.01)
  state.out.cruiseState.enabled = True
  state.pcm_acc_status = pcm
  return state


def test_tap_presses_for_one_second_per_start():
  tap = TraversePedalTap()
  presses = [tap.update(cc(), cs(), False, False, False) for _ in range(TAP_MAX_COMMANDS + 10)]
  assert presses == [TAP_DEFAULT / 255.] * TAP_MAX_COMMANDS + [0.] * 10
  tap.update(cc(state="pid"), cs(), False, False, False)  # the start ended: the next one gets its own second
  assert tap.update(cc(), cs(), False, False, False) == TAP_DEFAULT / 255.
  tap.update(cc(long_active=False), cs(), False, False, False)
  assert tap.commands == 0


@pytest.mark.parametrize("blocked", [
  dict(control=cc(state="pid")), dict(control=cc(state="stopping")), dict(control=cc(state="off")),
  dict(control=cc(long_active=False)),
  dict(state=cs(pcm=AccState.ACTIVE)), dict(state=cs(pcm=AccState.STANDBY)), dict(state=cs(pcm=AccState.FAULTED)),
  dict(state=cs(pcm=AccState.OFF)),
  dict(state=cs(gas=True)), dict(state=cs(brake=True)),
  dict(state=cs(v=0.5)), dict(state=cs(v=-0.5)), dict(state=cs(v=3.)),
  dict(stopping=True), dict(manual_hold=True), dict(start_guard=True),
])
def test_tap_never_presses_when_blocked(blocked):
  tap = TraversePedalTap()
  args = dict(control=cc(), state=cs(), stopping=False, manual_hold=False, start_guard=False)
  args.update(blocked)
  assert tap.update(args["control"], args["state"], args["stopping"], args["manual_hold"], args["start_guard"]) == 0.
  # a blocked command does not spend the start's second
  assert tap.commands == 0
  assert tap.update(cc(), cs(), False, False, False) == TAP_DEFAULT / 255.


@pytest.mark.parametrize("v", [0., 0.49, -0.49])
def test_tap_presses_while_the_wheels_are_still(v):
  assert TraversePedalTap().update(cc(), cs(v=v), False, False, False) == TAP_DEFAULT / 255.


def test_strength_zero_turns_it_off():
  tap = TraversePedalTap()
  tap.strength = 0
  assert all(tap.update(cc(), cs(), False, False, False) == 0. for _ in range(10))


@pytest.mark.parametrize("stored,strength", [(None, TAP_DEFAULT), ("x", TAP_DEFAULT), (float("inf"), TAP_DEFAULT), (-5, 0),
                                             (0, 0), (24, 24), (TAP_MAX, TAP_MAX), (255, TAP_MAX), ("30", 30)])
def test_tap_strength_reads_the_setting(stored, strength):
  assert tap_strength(stored) == strength


def test_setting_is_registered_with_default_18():
  from pathlib import Path
  import json
  root = Path(__file__).resolve().parents[5]
  keys = (root / "openpilot/common/params_keys.h").read_text()
  assert '{"TraversePedalTap", {PERSISTENT, INT, "18"}},' in keys
  settings = {p["name"]: p for p in json.loads((root / "openpilot/selfdrive/carrot_settings.json").read_text())["params"]}
  entry = settings["TraversePedalTap"]
  assert (entry["min"], entry["max"], entry["default"]) == (0, TAP_MAX, TAP_DEFAULT)
  assert "gm" not in entry["hidden_brands"]


# --- the real controller and CAN codec


def decode(runtime, now, sends, parser):
  """(pedal sent, pedal GAS_COMMAND in carstate units or None when released, ENABLE, 0x2CB gas, 0x315 brake)"""
  pedal = [dat for addr, dat, bus in sends if addr == 0x200]
  gas = [(addr, dat, bus) for addr, dat, bus in sends if addr == 0x2CB]
  parser.update([(now, gas)])
  brakes = [dat for addr, dat, bus in sends if addr == 0x315]
  assert all(bus == 2 for addr, dat, bus in sends if addr == 0x315)
  brake = (-int.from_bytes(brakes[0][:2], "big")) & 0xFFF if brakes else None
  command, enable = None, 0
  if pedal:
    raw = int.from_bytes(pedal[0][:2], "big")
    (scale, offset), _ = runtime.state.INTERCEPTOR_GAS_SCALE
    command = raw * scale + offset if raw else None
    enable = pedal[0][4] >> 7
  return bool(pedal), command, enable, parser.vl["ASCMGasRegenCmd"]["GasRegenCmd"], brake


def run_controller(runtime, cp, steps):
  """steps: (frames, CarControl reader, CarState) runs; returns one decoded record per 25 Hz command."""
  controller = runtime.controller.CarController(DBC[TRAVERSE], cp)
  parser = runtime.CANParser(DBC[TRAVERSE][Bus.pt], [("ASCMGasRegenCmd", float("nan"))], 0)
  records, frame = [], 0
  for frames, control, state in steps:
    for _ in range(frames):
      now = 1_000_000_000 + frame * 10_000_000
      _, sends = controller.update(control, state, now)
      if any(addr == 0x2CB for addr, _, _ in sends):
        records.append(decode(runtime, now, sends, parser))
      frame += 1
  return controller, records


def starting(accel=1.0, long_active=True):
  control = structs.CarControl(enabled=long_active, longActive=long_active)
  control.actuators.longControlState = "starting"
  control.actuators.accel = accel
  return control.as_reader()


def test_real_controller_taps_out_of_the_ecm_standstill(runtime):
  cp = traverse_cp(runtime)
  controller, records = run_controller(runtime, cp, [(4 * (TAP_MAX_COMMANDS + 8), starting(), cs())])
  assert all(sent for sent, *_ in records)  # the pedal is commanded on every longitudinal command
  taps = records[:TAP_MAX_COMMANDS]
  assert all(gas == pytest.approx(TAP_DEFAULT, abs=0.13) and enable == 1 for _, gas, enable, _, _ in taps)
  assert all(regen == controller.params.INACTIVE_REGEN and brake == 0 for *_, regen, brake in taps)
  after = records[TAP_MAX_COMMANDS:]
  assert all(gas is None and enable == 0 for _, gas, enable, _, _ in after)  # 1 s and no more
  assert all(regen > 0 for *_, regen, _ in after)  # the start's own gas again


def test_real_controller_stops_tapping_once_the_ecm_is_active(runtime):
  cp = traverse_cp(runtime)
  controller, records = run_controller(runtime, cp, [(4 * 5, starting(), cs()), (4 * 10, starting(), cs(pcm=AccState.ACTIVE))])
  assert all(gas == pytest.approx(TAP_DEFAULT, abs=0.13) and enable == 1 for _, gas, enable, _, _ in records[:5])
  assert all(gas is None and enable == 0 for _, gas, enable, _, _ in records[5:])
  assert all(regen > 0 for *_, regen, _ in records[5:])


def control(state, accel, long_active=True):
  c = structs.CarControl(enabled=long_active, longActive=long_active)
  c.actuators.longControlState = state
  c.actuators.accel = accel
  return c.as_reader()


# Everything but a start from the ECM's standstill: driving, braking, stopping, a start with the ECM already active, a
# start with the driver's foot, a stopped car disengaged
UNTAPPED = [
  (40, control("pid", 0.8), cs(pcm=AccState.ACTIVE, v=12.)),
  (40, control("pid", -1.5), cs(pcm=AccState.ACTIVE, v=8.)),
  (40, control("stopping", -0.6), cs(pcm=AccState.ACTIVE, v=0.4)),
  (40, control("stopping", -0.6), cs(pcm=AccState.STANDSTILL)),
  (40, control("starting", 1.0), cs(pcm=AccState.ACTIVE)),
  (40, control("starting", 1.0), cs(gas=True)),
  (40, control("off", 0., long_active=False), cs(pcm=AccState.STANDBY)),
]


def test_real_controller_is_the_traverses_without_a_tap(runtime):
  """With the pedal fitted and no tap due, every frame but the pedal's own 0x200 is what the Traverse sends without one."""
  with_pedal, without = traverse_cp(runtime), traverse_cp(runtime, pedal=False)
  pedal_controller = runtime.controller.CarController(DBC[TRAVERSE], with_pedal)
  plain_controller = runtime.controller.CarController(DBC[TRAVERSE], without)
  frame = 0
  for frames, c, state in UNTAPPED:
    for _ in range(frames):
      now = 1_000_000_000 + frame * 10_000_000
      pedal_out, pedal_sends = pedal_controller.update(c, state, now)
      plain_out, plain_sends = plain_controller.update(c, state, now)
      assert pedal_out.to_dict() == plain_out.to_dict()
      assert [m for m in pedal_sends if m[0] != 0x200] == plain_sends
      assert all(dat[0] == 0 and dat[1] == 0 for addr, dat, _ in pedal_sends if addr == 0x200)  # released
      frame += 1


# --- compiled panda hooks


SDGM_LONG = int(GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG | GMSafetyFlags.HW_SDGM)
PEDAL_FLAGS = SDGM_LONG | int(GMSafetyFlags.MANUAL_AUTO_HOLD | GMSafetyFlags.GAS_INTERCEPTOR)


@pytest.fixture(scope="module")
def native(tmp_path_factory):
  from opendbc.safety.tests.test_gm_sdgm import native_safety
  lib = native_safety.__wrapped__(tmp_path_factory)
  lib.set_timer.argtypes = [ctypes.c_uint32]
  lib.safety_config_valid.restype = ctypes.c_bool
  return lib


@pytest.fixture
def safety(native):
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, PEDAL_FLAGS) == 0
  native.init_tests()
  return native


def rx(lib, addr, data):
  return lib.gm_test_frame(0, addr, 0, data, len(data))


def tx(lib, addr, data, bus=0):
  return bool(lib.gm_test_frame(1, addr, bus, data, len(data)))


def pedal_sensor(raw):
  return raw.to_bytes(2, "big") * 2 + bytes(2)


def pedal_command(gas):
  return bytes([0, gas, 0, gas, 0x80, 0])


def feed(lib, pedal=True, accel_pos=True, gas_raw=475, brake=False, cruise=1, ecm_gas=0):
  frames = [(0x184, bytes(8)), (0x34A, bytes(5)), (0x1E1, bytes(7)),
            (0x1C4, bytes([0, cruise << 5, 0, 0, 0, ecm_gas, 0, 0])),
            (0xC9, bytes([0, 0, 0, 0x20, 0, int(brake), 0, 0]))]
  if accel_pos:
    frames.append((0xBE, bytes(6)))
  if pedal:
    frames.append((PEDAL_MSG, pedal_sensor(gas_raw)))
  for addr, data in frames:
    assert rx(lib, addr, data)


def run_seconds(lib, seconds, start=0., **inputs):
  """Feeds every input at 10 Hz from `start` s and runs the 1 Hz safety tick, as the firmware does."""
  for step in range(int(seconds * 10)):
    lib.set_timer(int((1. + start) * 1e6) + step * 100_000)
    feed(lib, **inputs)
    if step % 10 == 9:
      lib.safety_tick_current_safety_config()


def test_panda_keeps_control_without_the_ev_regen_paddle(safety):
  """The Traverse never sends 0xBD: the pedal checks used to wait for it and dropped control every tick."""
  safety.set_controls_allowed(True)
  run_seconds(safety, 3)
  assert safety.safety_config_valid()
  assert safety.get_controls_allowed()


def test_panda_drops_control_when_the_pedal_goes_quiet(safety):
  safety.set_controls_allowed(True)
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  run_seconds(safety, 3, start=1., pedal=False)
  assert not safety.safety_config_valid()
  assert not safety.get_controls_allowed()


def test_panda_still_waits_for_its_usual_messages(safety):
  safety.set_controls_allowed(True)
  run_seconds(safety, 3, accel_pos=False)
  assert not safety.get_controls_allowed()


def test_other_pedal_setups_keep_the_regen_paddle_check(native):
  """Camera long with a pedal off the SDGM keeps the old checks (0xBD included), so nothing else changes."""
  assert native.set_safety_hooks(structs.CarParams.SafetyModel.gm, int(GMSafetyFlags.HW_CAM | GMSafetyFlags.HW_CAM_LONG |
                                                                       GMSafetyFlags.GAS_INTERCEPTOR)) == 0
  native.init_tests()
  native.set_controls_allowed(True)
  run_seconds(native, 3)
  assert not native.get_controls_allowed()


def test_panda_pedal_command_needs_control_and_no_brake(safety):
  run_seconds(safety, 1)
  assert tx(safety, 0x200, pedal_command(0))  # a released pedal is always allowed
  assert not tx(safety, 0x200, pedal_command(18))
  safety.set_controls_allowed(True)
  assert tx(safety, 0x200, pedal_command(18))
  feed(safety, brake=True)
  assert not tx(safety, 0x200, pedal_command(18))


def test_panda_reads_the_drivers_gas_from_the_pedal(safety):
  run_seconds(safety, 1)
  safety.set_controls_allowed(True)
  feed(safety, ecm_gas=40)  # the ECM sees the pedal's own press: not the driver
  assert safety.get_controls_allowed()
  assert tx(safety, 0x200, pedal_command(18))
  feed(safety, gas_raw=550)
  assert safety.get_controls_allowed()
  feed(safety, gas_raw=551)  # the driver's foot on the pedal's sensor
  assert not safety.get_controls_allowed()


def brake_command(value=400):
  raw = (-value) & 0xFFF
  return bytes([0xA0 | raw >> 8, raw & 255, 0, 0, 0])


def hold_inputs(lib, gas_raw=475):
  for addr, data in [(0x34A, bytes(5)), (0xC9, bytes([0, 0, 0, 0x20, 0, 1, 0, 0])), (0x1C4, bytes(8)),
                     (0xBE, bytes([0, 80, 0, 0, 0, 0])), (PEDAL_MSG, pedal_sensor(gas_raw))]:
    assert rx(lib, addr, data)


def test_panda_manual_hold_works_with_the_pedal(safety):
  assert not tx(safety, 0x315, brake_command(), bus=2)
  for _ in range(3):
    hold_inputs(safety)
  assert tx(safety, 0x315, brake_command(), bus=2)
  hold_inputs(safety, gas_raw=600)  # the driver's foot on the pedal ends the hold
  assert not tx(safety, 0x315, brake_command(), bus=2)
