"""In P with the ignition on (system/manager/parked.py): what lets offroad-only jobs run with the car on."""
import json
from types import SimpleNamespace

from openpilot.cereal import car
from openpilot.system.manager import parked
from openpilot.system.manager.parked import (PARKED_HOLD_S, STALE_S, ParkedGate, ignition_on, job_allowed, offroad_or_parked,
                                             parked_fresh, parked_now, publish, read_state)

P, D = car.CarState.GearShifter.park, car.CarState.GearShifter.drive


class FakeSM:
  def __init__(self, gear=P, standstill=True, v=0.0, enabled=False, active=False, lat=False, long=False, alive=True,
               valid=True, cc_alive=True, lag_ns=0):
    self.data = {
      "carState": SimpleNamespace(gearShifter=gear, standstill=standstill, vEgoRaw=v),
      "selfdriveState": SimpleNamespace(enabled=enabled, active=active),
      "carControl": SimpleNamespace(enabled=False, latActive=lat, longActive=long),
    }
    self.alive = {"carState": alive, "selfdriveState": alive, "carControl": cc_alive}
    self.valid = {"carState": valid, "selfdriveState": valid, "carControl": valid}
    self.logMonoTime = {"deviceState": 10_000_000_000, "carState": 10_000_000_000 - lag_ns}

  def __getitem__(self, key):
    return self.data[key]


def test_parked_needs_ignition_p_standstill_and_nothing_engaged():
  assert parked_now(True, FakeSM())
  assert not parked_now(False, FakeSM())                      # offroad is not "parked with the ignition on"
  assert not parked_now(True, FakeSM(gear=D))
  assert not parked_now(True, FakeSM(standstill=False))       # rolling in P (a GM reads P before stopping)
  assert not parked_now(True, FakeSM(v=0.2))                  # GM standstill is the rear wheels only
  assert not parked_now(True, FakeSM(enabled=True))
  assert not parked_now(True, FakeSM(active=True))
  assert not parked_now(True, FakeSM(lat=True))               # AlwaysLateral steers disengaged
  assert not parked_now(True, FakeSM(long=True))
  assert not parked_now(True, FakeSM(alive=False))            # unknown is not parked
  assert not parked_now(True, FakeSM(valid=False))
  assert not parked_now(True, FakeSM(lag_ns=int(0.5e9)))      # a carState older than the deviceState that woke us
  assert parked_now(True, FakeSM(cc_alive=False))             # carControl absent (controlsd not up yet) is not active


def hold(gate, t, seconds, sm=None, started=True):
  """Feed the gate at the manager's 2 Hz for this long; returns (last decision, time)."""
  out = False
  for _ in range(int(round(seconds / 0.5))):
    t += 0.5
    out = gate.update(started, sm or FakeSM(), t)
  return out, t


def test_parked_holds_five_seconds_and_any_break_starts_over():
  gate, t = ParkedGate(), 100.0
  assert not gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S - 0.5)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out
  # a three-point turn through P: D, then P again starts the hold over
  out, t = hold(gate, t, 0.5, FakeSM(gear=D))
  assert not out
  out, t = hold(gate, t, PARKED_HOLD_S)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out
  # the ignition off ends it too
  out, t = hold(gate, t, 0.5, started=False)
  assert not out


def test_a_stall_in_the_manager_loop_starts_the_hold_over():
  gate, t = ParkedGate(), 100.0
  gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S)
  assert out
  # nothing was watched for 3 s: whatever happened then (a shift, rolling) is unknown
  t += 3.0
  assert not gate.update(True, FakeSM(), t)
  out, t = hold(gate, t, PARKED_HOLD_S - 0.5)
  assert not out
  out, t = hold(gate, t, 0.5)
  assert out


def test_the_manager_decision_and_its_state_file(tmp_path):
  path = str(tmp_path / "parked.json")
  # the car off: jobs run
  publish(False, False, False, path=path, now=10.0)
  assert offroad_or_parked(False, None, None) and job_allowed(read_state(path, now=10.5))
  assert not ignition_on(read_state(path, now=10.5))
  # booting before deviceState arrived: the car is not taken to be off
  publish(False, False, False, known=False, path=path, now=11.0)
  assert not offroad_or_parked(False, None, None) and not job_allowed(read_state(path, now=11.0))
  # ignition on, driving
  publish(True, True, False, path=path, now=20.0)
  state = read_state(path, now=20.0)
  assert not offroad_or_parked(True, None, None) and not job_allowed(state) and ignition_on(state)
  drive = state["drive"]
  # parked in P: jobs run, same drive
  publish(True, True, True, path=path, now=30.0)
  state = read_state(path, now=30.0)
  assert offroad_or_parked(True, None, None) and job_allowed(state) and state["drive"] == drive
  # too hot or a restart request: started drops with the ignition still on, nothing runs, still the same drive
  publish(False, True, False, path=path, now=31.0)
  state = read_state(path, now=31.0)
  assert not offroad_or_parked(False, None, None) and not job_allowed(state) and state["drive"] == drive
  # ignition off and on again: a new drive
  publish(False, False, False, path=path, now=40.0)
  publish(True, True, False, path=path, now=50.0)
  assert read_state(path, now=50.0)["drive"] == 50.0 != drive


def test_a_stale_or_broken_state_file_allows_nothing(tmp_path):
  path = str(tmp_path / "parked.json")
  publish(True, True, True, path=path, now=10.0)
  assert job_allowed(read_state(path, now=10.0 + STALE_S))
  assert read_state(path, now=10.0 + STALE_S + 0.1) is None and not job_allowed(read_state(path, now=12.5))
  assert read_state(str(tmp_path / "missing.json")) is None
  (tmp_path / "parked.json").write_text("{")
  assert read_state(path) is None
  assert ignition_on(None)   # unknown counts as on: the resource limits apply


def test_a_failed_write_leaves_the_old_file_to_go_stale(tmp_path, monkeypatch):
  path = str(tmp_path / "parked.json")
  publish(True, True, True, path=path, now=10.0)
  monkeypatch.setattr(parked.json, "dump", lambda *a, **k: (_ for _ in ()).throw(OSError(28, "full")))
  publish(True, True, False, path=path, now=10.5)   # leaving P, but the write fails
  # the manager's own run condition already says no; readers stop once the old "parked" goes stale
  assert not offroad_or_parked(True, None, None)
  assert read_state(path, now=10.0 + STALE_S + 0.1) is None
  assert json.loads((tmp_path / "parked.json").read_text())["parked"]


def test_carrot_web_reads_parked_from_the_fresh_state(tmp_path, monkeypatch):
  path = tmp_path / "parked.json"
  monkeypatch.setattr(parked, "state_path", lambda: str(path))
  assert not parked_fresh()
  publish(True, True, True, path=str(path))
  assert parked_fresh()
  publish(False, False, False, path=str(path))   # the car off is not "parked" (Carrot Web checks IsOnroad for that)
  assert not parked_fresh()
