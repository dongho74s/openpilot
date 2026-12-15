"""The Bolt on camera long sends no friction brake under gas (user request 2026-12-15, "ㄱㄱ").

Bolt ACC with pedal 2efbab78, rlog 000000b0--65ffb7b4e7--73 (2026-12-14, "저곡오르막말타기"): on a 5 % uphill at 8-11 km/h
behind a lead the plan asked -0.03..-0.17 m/s^2. The pitch-compensated gas side sent 230-300 Nm while the brake side,
which takes no pitch below 5 m/s, sent 1-6 counts. Each time the EBCM went active (0x214 byte2 bit2) and the axle torque
(0xD3) fell from 240-310 to -20..-40 Nm within 0.1-0.16 s with no brake pressure built; the car went -0.55..-0.69 m/s^2
and the torque came back 0.2-0.3 s after the brake left: 14 bucks in that minute. Real DBC, packer and CarController.
The limits (request, speed, gear, rounding edge) follow the Codex review of 2026-12-15."""
import pytest

from opendbc.car.gm.carcontroller import BOLT_GAS_ONLY_ENTER_GAS, BOLT_GAS_ONLY_ENTER_SPEED, BOLT_GAS_ONLY_MIN_ACCEL
from opendbc.car.gm.values import CAR, DBC
from opendbc.car.gm.tests.test_display_speed import build_cp, runtime  # noqa: F401
from opendbc.car.gm.tests.test_bolt_acc_pedal import bolt_cp, memory_params
from opendbc.car.gm.tests.test_gas_brake_hysteresis import Drive

UPHILL = 0.05  # rad, the #59 grade
V = 2.8  # m/s, 10 km/h

BOLT_CAMERA_LONG = {
  "mode1": lambda rt: bolt_cp(rt, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False),
  "euv": lambda rt: build_cp(rt, CAR.CHEVROLET_BOLT_EUV, True),
}


def uphill_drive(runtime, monkeypatch, cp, seconds=1.0, pitch=UPHILL, **params):
  d = Drive(runtime, monkeypatch, cp, **params)
  d.run(0.3, seconds, v=V, pitch=pitch)  # pulling up the hill, and the pitch filter settled
  return d


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("low_speed_brake", [0, 2])
@pytest.mark.parametrize("accel", [-0.04, -0.1, -0.17, -0.3])
def test_uphill_light_decel_is_gas_alone(runtime, monkeypatch, key, low_speed_brake, accel):
  """Pitch-compensated, these requests still need drive torque on this grade: send it, without a brake count that would
  make the EBCM cut it (this used to send gas with a brake of -100 x accel: 4, 10, 17, 30)."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), BoltLowSpeedBrake=low_speed_brake)
  pairs = d.run(accel, 0.6, v=V, pitch=UPHILL)
  assert pairs and all(g > 0 and b == 0 for g, b in pairs), pairs


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("accel,brake", [(-0.45, 45), (-0.6, 60), (-1.0, 100)])
def test_uphill_decel_past_gravity_still_brakes(runtime, monkeypatch, key, accel, brake):
  """Where gravity is not enough the gas input goes below 0: regen and the brake as before."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  pairs = d.run(accel, 0.6, v=V, pitch=UPHILL)
  assert pairs[-1] == (-540, brake)
  assert all(g <= 0 for g, b in pairs if b > 0)


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_brake_side_after_gas_alone_fades_in_from_zero(runtime, monkeypatch, key):
  """After gas alone the switch to regen fades the brake in from the 0 sent, as after any gas phase on level ground
  (BLEND_FRAMES, faster for a stronger request; the prefill below 15 km/h lifts its start). It used to start from the
  brake sent under gas (30 here, while the EBCM had cut the torque)."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), BoltLowSpeedBrake=2)
  assert all(g > 0 and b == 0 for g, b in d.run(-0.3, 0.6, v=V, pitch=UPHILL))
  fade = d.run(-0.45, 0.4, v=V, pitch=UPHILL)
  brakes = [b for _, b in fade]
  assert all(g < 0 for g, _ in fade)
  assert brakes[0] == 20 and all(b1 <= b2 for b1, b2 in zip(brakes, brakes[1:], strict=False)) and brakes[-1] == 45


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("accel,pitch,brake", [(-0.5, 0.08, 50), (-0.9, 0.12, 90)])
def test_strong_request_keeps_its_brake_on_a_steep_grade(runtime, monkeypatch, key, accel, pitch, brake):
  """Past BOLT_GAS_ONLY_MIN_ACCEL the pitch is not trusted with the request: gas and the brake as before, so an
  overestimated grade cannot leave a strong request on gas alone."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), pitch=pitch)
  pairs = d.run(accel, 0.6, v=V, pitch=pitch)
  assert all(g > 0 and b == brake for g, b in pairs), pairs


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("case", ["near_stop", "rolling_back", "reverse", "unknown_gear"])
def test_brake_kept_near_a_stop_and_out_of_drive(runtime, monkeypatch, key, case):
  kwargs = {"near_stop": {"v": 0.6}, "rolling_back": {"v": -0.3}, "reverse": {"v": V, "gear": "reverse"},
            "unknown_gear": {"v": V, "gear": "unknown"}}[case]
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  pairs = d.run(-0.17, 0.6, pitch=UPHILL, **kwargs)
  assert pairs and all(b > 0 for _, b in pairs), (case, pairs)
  assert any(g > 0 for g, _ in pairs), (case, pairs)  # still the gas of before: only the brake is in question


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_low_gear_is_forward_too(runtime, monkeypatch, key):
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  for gear in ("low", "manumatic"):
    assert all(g > 0 and b == 0 for g, b in d.run(-0.17, 0.6, v=V, pitch=UPHILL, gear=gear)), gear


def toggles(pairs):
  """How often the friction brake switches between off and on (the 0x315 mode between 0x9 and 0xA)."""
  on = [b > 0 for _, b in pairs]
  return sum(a != b for a, b in zip(on, on[1:], strict=False))


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_rounding_edge_does_not_toggle_the_brake(runtime, monkeypatch, key):
  """9.81 x (0.05 - 0.01) = 0.3924: -0.391 rounds the gas to 1 Nm and -0.392 to 0. With no gas it leaves (nothing to cut)
  and needs BOLT_GAS_ONLY_ENTER_GAS to come back, so the brake switches on once and stays (it went 0 <-> 39 with the
  0x315 mode 0x9 <-> 0xA; Codex review R1)."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), seconds=4.8)
  pairs = []
  for _ in range(20):
    pairs += d.run(-0.391, 0.04, v=V, pitch=UPHILL) + d.run(-0.392, 0.04, v=V, pitch=UPHILL)
  assert {g for g, _ in pairs} == {0, 1} and toggles(pairs) <= 1 and set(pairs[-6:]) <= {(0, 39), (1, 39)}


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_no_gas_keeps_the_prefill(runtime, monkeypatch, key):
  """With the gas input just at or above 0 but no gas sent there is no torque to lose: the prefill stays (Codex review
  R2: 9.81 x (0.03 - 0.01) = 0.1962, -0.196 and -0.197 gave (0,0) <-> (0,14) instead of (0,20) <-> (0,14))."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), seconds=4.8, pitch=0.03, BoltLowSpeedBrake=2)
  pairs = []
  for _ in range(20):
    pairs += d.run(-0.196, 0.04, v=V, pitch=0.03) + d.run(-0.197, 0.04, v=V, pitch=0.03)
  assert {g for g, _ in pairs} == {0} and all(b > 0 for _, b in pairs[2:]), pairs


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("case", ["speed", "request"])
def test_hovering_at_a_limit_does_not_toggle_the_brake(runtime, monkeypatch, key, case):
  """A speed at BOLT_GAS_ONLY_MIN_SPEED or a request at BOLT_GAS_ONLY_MIN_ACCEL: leaving takes the brake back once, and
  coming back needs the ENTER limits (Codex review R2: 5 on and 5 off in 4 s at 3.58 <-> 3.61 km/h)."""
  if case == "speed":
    pitch, a = UPHILL, -0.06
    steps = [dict(v=v) for v in (0.994, 1.003) * 10]
  else:
    pitch, a = 0.08, None
    steps = [dict(v=V, accel=x) for x in (-0.41, -0.39) * 10]
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), seconds=4.0, pitch=pitch)
  d.run(-0.06 if a is not None else -0.2, 0.4, v=1.2 if case == "speed" else V, pitch=pitch)
  pairs = []
  for st in steps:
    pairs += d.run(st.get("accel", a), 0.4, v=st["v"], pitch=pitch)
  assert all(g > 0 for g, _ in pairs) and toggles(pairs) <= 1 and pairs[-1][1] > 0, pairs


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_entering_needs_the_stricter_limits(runtime, monkeypatch, key):
  """From a brake kept below BOLT_GAS_ONLY_ENTER_SPEED, a light request keeps it until 1.4 m/s."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  assert all(b > 0 for _, b in d.run(-0.17, 0.4, v=0.8, pitch=UPHILL))  # below the leave limit: kept
  assert all(g > 0 and b > 0 for g, b in d.run(-0.17, 0.4, v=1.2, pitch=UPHILL))  # between: still kept
  assert all(g > 0 and b == 0 for g, b in d.run(-0.17, 0.4, v=1.5, pitch=UPHILL)[1:])  # past the enter limit


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
@pytest.mark.parametrize("phase", range(4))
def test_a_short_override_between_commands_resets_it(runtime, monkeypatch, key, phase):
  """Two frames (20 ms) without long control at any phase of the 25 Hz commands: back on pid, -0.35 does not meet the
  ENTER limit (-0.3), so the brake is kept whichever frames the override hit (Codex review R3: one phase kept 0)."""
  d = uphill_drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime), BoltLowSpeedBrake=2)
  assert all(b == 0 for _, b in d.run(-0.35, 0.4, v=V, pitch=UPHILL))  # in the state since the +0.3 phase
  d.run(-0.35, frames=phase, v=V, pitch=UPHILL)
  d.run(-0.35, frames=2, v=V, pitch=UPHILL, long_active=False)
  after = d.run(-0.35, 0.4, v=V, pitch=UPHILL)
  assert after and all(b > 0 for _, b in after[1:]), after


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_a_start_keeps_its_brake(runtime, monkeypatch, key):
  """Only pid: a starting command (re-engaging on a downhill at speed, whose gas input the start clips to 0) keeps the
  brake it had (Codex review R2: (0,24) became (0,0))."""
  d = Drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  d.run(0.0, 4.0, v=10.0, pitch=-0.05, long_active=False)
  pairs = d.run(0.15, 0.04, state="starting", v=10.0, pitch=-0.05)
  assert pairs and all(b > 0 for _, b in pairs), pairs


@pytest.mark.parametrize("key", list(BOLT_CAMERA_LONG))
def test_no_command_mixes_gas_and_brake_where_gravity_is_trusted(runtime, monkeypatch, key):
  d = Drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  mixed, kept = [], 0
  for pitch in (0.0, 0.03, UPHILL, 0.08, -0.04):
    for v in (1.0, 2.8, 4.5, 8.0, 15.0):
      for accel in (0.4, 0.05, -0.02, -0.1, -0.25, -0.38, -0.5, -0.9, 0.2):
        pairs = d.run(accel, 0.4, v=v, pitch=pitch)
        both = [p for p in pairs if p[0] >= BOLT_GAS_ONLY_ENTER_GAS and p[1] > 0]
        if accel >= BOLT_GAS_ONLY_MIN_ACCEL and v >= BOLT_GAS_ONLY_ENTER_SPEED:
          mixed += [(pitch, v, accel, p) for p in both]
        else:
          kept += len(both)
  assert not mixed
  assert kept  # the strong requests on the steeper grades and the slow speed still brake under gas


def test_other_cars_keep_their_brake_under_gas(runtime, monkeypatch):
  """Only the Bolt on camera long: the Traverse and the Equinox (LongPitch on) and the Bolt with a pedal on pedal long
  (StarPilot mode) are unchanged."""
  cps = [build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), build_cp(runtime, CAR.CHEVROLET_EQUINOX, True)]
  monkeypatch.setattr(runtime.interface, "Params", memory_params(BoltPedalLongMode=2))
  cps.append(bolt_cp(runtime, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False))
  monkeypatch.undo()
  for cp in cps:
    assert not runtime.controller.CarController(DBC[cp.carFingerprint], cp).bolt_camera_long, cp.carFingerprint
  for cp in cps[:2]:
    d = uphill_drive(runtime, monkeypatch, cp, LongPitch=True)
    assert all(g > 0 and b == 17 for g, b in d.run(-0.17, 0.6, v=V, pitch=UPHILL)), cp.carFingerprint
