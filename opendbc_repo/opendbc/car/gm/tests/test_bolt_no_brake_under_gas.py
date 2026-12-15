"""The Bolt on camera long sends no friction brake under gas (user request 2026-12-15, "ㄱㄱ").

Bolt ACC with pedal 2efbab78, rlog 000000b0--65ffb7b4e7--73 (2026-12-14, "저곡오르막말타기"): on a 5 % uphill at 8-11 km/h
behind a lead the plan asked -0.03..-0.17 m/s^2. The pitch-compensated gas side sent 230-300 Nm while the brake side,
which takes no pitch below 5 m/s, sent 1-6 counts. Each time the EBCM went active (0x214 byte2 bit2) and the axle torque
(0xD3) fell from 240-310 to -20..-40 Nm within 0.1-0.16 s with no brake pressure built; the car went -0.55..-0.69 m/s^2
and the torque came back 0.2-0.3 s after the brake left: 14 bucks in that minute. Real DBC, packer and CarController."""
import pytest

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


def uphill_drive(runtime, monkeypatch, cp, **params):
  d = Drive(runtime, monkeypatch, cp, **params)
  d.run(0.3, 1.0, v=V, pitch=UPHILL)  # pulling up the hill, and the pitch filter settled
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
def test_no_command_mixes_gas_and_brake(runtime, monkeypatch, key):
  d = Drive(runtime, monkeypatch, BOLT_CAMERA_LONG[key](runtime))
  pairs = []
  for pitch in (0.0, 0.03, UPHILL, 0.08, -0.04):
    for v in (1.0, 2.8, 4.5, 8.0, 15.0):
      for accel in (0.4, 0.05, -0.02, -0.1, -0.25, -0.5, -0.9, 0.2):
        pairs += d.run(accel, 0.4, v=v, pitch=pitch)
  assert pairs and not [p for p in pairs if p[0] > 0 and p[1] > 0]
  assert any(b > 0 for _, b in pairs) and any(g > 0 for g, _ in pairs)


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
