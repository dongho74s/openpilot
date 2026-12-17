"""In P with the ignition on (system/manager/parked.py): what lets offroad-only jobs run with the car on."""
from types import SimpleNamespace

from openpilot.cereal import car
from openpilot.system.manager.parked import PARKED_HOLD_S, ParkedGate, job_allowed, offroad_or_parked, parked_now

P, D = car.CarState.GearShifter.park, car.CarState.GearShifter.drive


class FakeSM:
  def __init__(self, gear=P, standstill=True, enabled=False, active=False, lat=False, long=False, alive=True, valid=True,
               cc_alive=True):
    self.data = {
      "carState": SimpleNamespace(gearShifter=gear, standstill=standstill),
      "selfdriveState": SimpleNamespace(enabled=enabled, active=active),
      "carControl": SimpleNamespace(enabled=False, latActive=lat, longActive=long),
    }
    self.alive = {"carState": alive, "selfdriveState": alive, "carControl": cc_alive}
    self.valid = {"carState": valid, "selfdriveState": valid, "carControl": valid}

  def __getitem__(self, key):
    return self.data[key]


class FakeParams:
  def __init__(self, **values):
    self.values = values

  def get_bool(self, key):
    if key not in self.values:
      raise KeyError(key)
    return self.values[key]


def test_parked_needs_ignition_p_standstill_and_nothing_engaged():
  assert parked_now(True, FakeSM())
  assert not parked_now(False, FakeSM())                      # offroad is not "parked with the ignition on"
  assert not parked_now(True, FakeSM(gear=D))
  assert not parked_now(True, FakeSM(standstill=False))       # rolling in P (a GM reads P before stopping)
  assert not parked_now(True, FakeSM(enabled=True))
  assert not parked_now(True, FakeSM(active=True))
  assert not parked_now(True, FakeSM(lat=True))               # AlwaysLateral steering with openpilot off
  assert not parked_now(True, FakeSM(long=True))
  assert not parked_now(True, FakeSM(alive=False))            # card or selfdrived not up: unknown is not parked
  assert not parked_now(True, FakeSM(valid=False))
  assert parked_now(True, FakeSM(cc_alive=False))             # controlsd stopped is not actuating


def test_gate_holds_p_before_it_says_parked_and_drops_at_once():
  gate = ParkedGate()
  assert not gate.update(True, FakeSM(), 100.0)
  assert not gate.update(True, FakeSM(), 100.0 + PARKED_HOLD_S - 0.1)
  assert gate.update(True, FakeSM(), 100.0 + PARKED_HOLD_S)
  assert not gate.update(True, FakeSM(gear=D), 106.0)       # out of P: at once
  assert not gate.update(True, FakeSM(), 106.5)             # back in P: the hold starts over
  assert not gate.update(True, FakeSM(), 106.5 + PARKED_HOLD_S - 0.1)
  assert gate.update(True, FakeSM(), 106.5 + PARKED_HOLD_S)
  assert not gate.update(False, FakeSM(), 120.0)            # ignition off: offroad, not parked


def test_passing_through_p_never_counts():
  gate = ParkedGate()
  t = 0.0
  for gear in (P, P, D, P, P, D):                           # a three-point turn
    assert not gate.update(True, FakeSM(gear=gear), t)
    t += 1.0


def test_run_condition_and_job_check():
  assert offroad_or_parked(False, FakeParams(IsParked=False), None)
  assert offroad_or_parked(True, FakeParams(IsParked=True), None)
  assert not offroad_or_parked(True, FakeParams(IsParked=False), None)
  assert job_allowed(FakeParams(IsOnroad=False, IsParked=False))
  assert job_allowed(FakeParams(IsOnroad=True, IsParked=True))
  assert not job_allowed(FakeParams(IsOnroad=True, IsParked=False))
  assert not job_allowed(FakeParams(IsOnroad=True))         # unreadable: stop
