"""Trailblazer brake-release RES: unit tests for the state machine plus a
real-controller test that the RES burst actually goes out on the wire."""
# ruff: noqa: INP001
import pytest

from opendbc.car import structs
from opendbc.car.gm.brake_release_res import BURST_SENDS, BrakeReleaseRes
from opendbc.car.gm.values import AccState, CAR, DBC
from opendbc.car.gm.tests.test_display_speed import build_cp, controller_state, runtime as desktop_runtime


@pytest.fixture(scope="module")
def runtime():
  yield from desktop_runtime.__wrapped__()


def step(res, *, stop=True, gas=False, resume=False, standstill=True, fault=False, enabled=True):
  res.update(at_full_stop=stop, gas_pressed=gas, resume_wanted=resume,
             pcm_standstill=standstill, acc_faulted=fault, enabled=enabled)


def stopped_with_resume():
  res = BrakeReleaseRes()
  for _ in range(5):
    step(res, resume=True)
  assert not res.send_now
  return res


def test_no_burst_while_held():
  res = stopped_with_resume()
  for _ in range(10):
    step(res, resume=True)
    assert not res.send_now


def test_burst_on_gas_tap_release():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True)
  assert res.send_now and res.left == BURST_SENDS
  for _ in range(BURST_SENDS):
    assert res.send_now
    res.mark_sent()
  assert not res.send_now and res.left == 0


def test_no_burst_without_resume():
  # Red light, or lead still there: the planner wants to stay stopped.
  res = BrakeReleaseRes()
  for _ in range(5):
    step(res)
  step(res, stop=False, gas=True)
  assert not res.send_now


def test_no_burst_without_gas():
  # The hold cleared for another reason (e.g. the stock gate revoked
  # authority): no driver tap, no RES.
  res = stopped_with_resume()
  step(res, stop=False, resume=True)
  assert not res.send_now


def test_no_burst_when_pcm_not_standstill():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True, standstill=False)
  assert not res.send_now


def test_no_burst_when_faulted_or_disabled():
  for kwargs in (dict(fault=True), dict(enabled=False)):
    res = stopped_with_resume()
    step(res, stop=False, gas=True, resume=True, **kwargs)
    assert not res.send_now


def test_burst_ends_when_cruise_reengages():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True)
  assert res.send_now
  res.mark_sent()
  step(res, stop=False, gas=True, resume=True, standstill=False)
  assert not res.send_now and res.left == 0


def test_burst_ends_on_fault():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True)
  assert res.send_now
  step(res, stop=False, gas=True, resume=True, fault=True)
  assert not res.send_now and res.left == 0


def test_holding_gas_does_not_repeat():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True)
  for _ in range(BURST_SENDS):
    res.mark_sent()
  for _ in range(5):
    step(res, stop=False, gas=True, resume=True)
    assert not res.send_now


def test_second_tap_rearms():
  res = stopped_with_resume()
  step(res, stop=False, gas=True, resume=True)
  for _ in range(BURST_SENDS):
    res.mark_sent()
  step(res, gas=True, resume=True)  # stopped again (e.g. next light)
  step(res, stop=False, gas=True, resume=True)
  assert res.send_now and res.left == BURST_SENDS


def res_packets(frames):
  out = []
  for addr, data, _bus in frames:
    if addr == 0x1E1:
      out.append((data[5] >> 4) & 0x3)
  return out


def drive(controller, cs, cc, ticks, base_frame):
  """Run the real controller for `ticks` command frames (100 ms apart) and
  return the 0x1E1 button values sent, plus the next base frame."""
  sent = []
  for tick in range(ticks):
    frame = base_frame + tick * 10
    controller.frame = frame
    _, frames = controller.update(cc.as_reader(), cs, 1_000_000_000 + frame * 10_000_000)
    sent.extend(res_packets(frames))
  return sent, base_frame + ticks * 10


def trailblazer_cs():
  cs = controller_state()
  cs.out = structs.CarState(vEgo=0., standstill=True, canValid=True)
  cs.out.cruiseState.enabled = True
  cs.out.gasPressed = False
  cs.pcm_acc_status = AccState.STANDSTILL
  cs.cam_stock_long_active = True
  cs.cam_acc_status = {"ACCCmdActive": True}
  cs.cam_ascm_2cb_counter_ts_nanos = 1
  cs.cam_ascm_2cb_counter_updated = True
  cs.cam_ascm_2cb_counter = 0
  return cs


def trailblazer_cc(resume=True):
  cc = structs.CarControl(enabled=True, longActive=True)
  cc.cruiseControl.resume = resume
  cc.actuators.longControlState = "stopping"
  cc.actuators.accel = -1.
  return cc


def test_real_controller_res_burst_after_brake_release(runtime):
  cp = build_cp(runtime, candidate=CAR.CHEVROLET_TRAILBLAZER)
  assert cp.openpilotLongitudinalControl
  controller = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAILBLAZER], cp)
  cs = trailblazer_cs()
  cc = trailblazer_cc(resume=True)

  # Stopped, hold on, planner wants to go: no burst yet (the spam may fire
  # while stopping, but nothing may go out once the car creeps in pid).
  _, frame = drive(controller, cs, cc, 2, 0)
  # Gas tap: the hold releases in this command.
  cs.out.gasPressed = True
  _, frame = drive(controller, cs, cc, 1, frame)
  # Creeping: pid, not stopping/starting, so the old spam is off. Only the
  # brake-release burst may still send RES here.
  cs.out.standstill = False
  cs.out.vEgo = 0.5
  cs.out.gasPressed = False
  cc.actuators.longControlState = "pid"
  cc.cruiseControl.resume = False
  creep_res, _ = drive(controller, cs, cc, 4, frame)
  assert 2 in creep_res, creep_res
  assert creep_res.count(2) <= BURST_SENDS


def test_real_controller_no_burst_without_resume(runtime):
  cp = build_cp(runtime, candidate=CAR.CHEVROLET_TRAILBLAZER)
  controller = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAILBLAZER], cp)
  cs = trailblazer_cs()
  cc = trailblazer_cc(resume=False)

  drive(controller, cs, cc, 2, 0)
  cs.out.gasPressed = True
  _, frame = drive(controller, cs, cc, 1, 20)
  cs.out.standstill = False
  cs.out.vEgo = 0.5
  cs.out.gasPressed = False
  cc.actuators.longControlState = "pid"
  creep_res, _ = drive(controller, cs, cc, 4, frame)
  assert 2 not in creep_res, creep_res


def test_real_controller_no_burst_when_already_reengaged(runtime):
  cp = build_cp(runtime, candidate=CAR.CHEVROLET_TRAILBLAZER)
  controller = runtime.controller.CarController(DBC[CAR.CHEVROLET_TRAILBLAZER], cp)
  cs = trailblazer_cs()
  cs.pcm_acc_status = AccState.ACTIVE  # driver already pressed RES
  cc = trailblazer_cc(resume=True)

  drive(controller, cs, cc, 2, 0)
  cs.out.gasPressed = True
  _, frame = drive(controller, cs, cc, 1, 20)
  cs.out.standstill = False
  cs.out.vEgo = 0.5
  cs.out.gasPressed = False
  cc.actuators.longControlState = "pid"
  cc.cruiseControl.resume = False
  creep_res, _ = drive(controller, cs, cc, 4, frame)
  assert 2 not in creep_res, creep_res
