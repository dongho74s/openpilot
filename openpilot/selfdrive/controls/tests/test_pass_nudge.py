"""Integrated mirror check -> model -> fake OBD -> model. No pub sockets, vehicle or real adapter."""
import pytest
from openpilot.cereal import log
from openpilot.selfdrive.carrot.tests.test_obd_control import turn_rig, oc
from openpilot.selfdrive.controls.lib.desire_lib.pass_nudge import PassNudge
from openpilot.selfdrive.carrot.pass_conditions import pass_link_status
from openpilot.selfdrive.controls.tests import test_desire_helper_bsm_abort as lane
from openpilot.selfdrive.selfdrived.tests.test_pass_advisory import Scene, pa


class Drive:
  def __init__(self, tmp_path, side):
    self.side = side
    self.sign = 1 if side == "left" else -1
    self.s = s = Scene()
    if side == "left":
      s.silent(40)
    else:
      s.passed()
      s.silent(60)
    self.cs = s.cs
    self.cs.exteriorLamps.valid = True
    self.md = s["modelV2"]
    self.md.laneLineProbs = [.9] * 4
    for line, y in zip(self.md.init("laneLines", 4), (-5., -1.75, 1.75, 5.), strict=True):
      line.y = [y]
    self.ss = s["selfdriveState"] = log.SelfdriveState.new_message()
    self.ss.enabled = self.ss.active = True
    self.ss.state = "enabled"
    s.valid["selfdriveState"] = s.alive["selfdriveState"] = True
    self.r = turn_rig(tmp_path, params={"TraversePassNudge": True, "LaneChangeBsmAbort": True})
    self.r.t = 100. + s.t / 10
    self.r.step(0.)
    s.advisory.link_status = lambda now: pass_link_status(now, self.r.ctl.status_path)
    self.fixture = lane.TestBsmAbort()
    self.fixture.setup_method()
    self.dh = h = self.fixture.h
    h.laneChangeBsd = 1
    self.frame = 0
    self.now = 0
    self.gate = h.pass_nudge = PassNudge(s, self.r.params, clock=lambda: self.now, path=self.r.ctl.status_path)
    self.gate.model_valid = True

  def step(self, force=0, prob=.5, fresh=True):
    s, cs, h, meta = self.s, self.cs, self.dh, self.md.meta
    cs.steeringPressed, cs.steeringTorque = bool(force), float(force * self.sign)
    alert = s.tick(self.frame * 5)
    self.ss.passCheckStartMonoTime = 0
    self.ss.passCheckDirection = "none"
    s.advisory.publish_check(self.ss, alert)
    self.now = s.logMonoTime["carState"]
    self.r.t = self.now / 1e9
    h.update(cs, self.md, True, prob, self.fixture.carrot_man, s.radar, stock_sample_fresh=fresh)
    meta.laneChangeState, meta.laneChangeDirection = h.lane_change_state, h.lane_change_direction
    meta.desire, meta.laneChangeBlinkerHold = h.desire, h.blinker_hold_direction
    self.gate.write_meta(meta)
    self.r.step(0., self.md, cs)
    self.frame += 1
    return str(meta.laneChangeState)

  def ready(self):
    for _ in range(10):
      assert self.step() == "off"
      assert self.md.meta.desire == "none"
      assert str(self.md.meta.laneChangeBlinkerHold) == self.side
    assert self.gate.ack
    assert self.r.sent.count(oc.TURN_ON[self.side]) == 1
    assert not self.cs.leftBlinker and not self.cs.rightBlinker

  def push(self):
    assert [self.step(1) for _ in range(3)] == ["off"] * 3

  def signal(self, on=True):
    setattr(self.cs, self.side + "Blinker", on)

  def confirm_signal(self):
    self.signal()
    assert self.step() == "off"
    assert oc.END_CONTROL in self.r.sent and not self.r.turn_held
    assert self.step() == "off"
    assert self.step() == "laneChangeStarting"


@pytest.fixture(params=["left", "right"])
def drive(request, tmp_path, monkeypatch):
  monkeypatch.setattr(pa, "stock_lane_sample_fresh", lambda cs: True)
  return Drive(tmp_path, request.param)


def test_lamps_first_then_fresh_nudge(drive):
  drive.ready()
  token = drive.gate.pending
  drive.push()
  assert drive.step() == "laneChangeStarting"
  assert drive.md.meta.passNudgeAccepted == token
  assert not drive.md.meta.passSignalStartMonoTime
  assert str(drive.md.meta.laneChangeDirection) == drive.side
  assert drive.r.turn_held
  assert not drive.cs.leftBlinker and not drive.cs.rightBlinker
  assert drive.step() == "laneChangeStarting"
  if drive.side == "left":
    assert drive.s.advisory.phase == "changing"
  assert drive.step(-1) == "off"


@pytest.mark.parametrize("fault", ["road", "stale", "disconnect", "heartbeat", "hold_off", "mispaired"])
@pytest.mark.parametrize("signal", [True, False])
def test_lost_current_link_cancels_before_confirmation(drive, signal, fault):
  d = drive
  d.ready()
  if signal:
    d.signal()
    assert d.step() == "off"
  else:
    d.push()
  if fault == "road":
    d.s.highway = False
    d.s["carrotMan"].currentHighwayMonoTime = 0
  elif fault == "stale":
    d.s.highway = False
    d.s["carrotMan"].currentHighwayMonoTime = d.now - 2_500_000_000
  elif fault == "heartbeat":
    d.gate.path = "/dev/null"
  elif fault == "hold_off":
    d.r.params.put_bool("ObdTurnSignalHold", False)
  else:
    if fault == "disconnect":
      d.r.ctl.link.closed = True
    else:
      d.r.ctl.saved_addr = "another"
    assert not d.r.ctl._publish()["pass_ready"]
  assert all(d.step() == "off" for _ in range(20))
  assert not d.gate.pending and not d.gate.accepted


def test_disconnected_dongle_prevents_initial_event_and_flash(drive):
  d = drive
  d.r.ctl.link.closed = True
  d.r.ctl._publish()
  assert d.step() == "off" and not d.ss.passCheckStartMonoTime
  assert d.s.advisory.notice is None and not d.gate.pending
  assert oc.TURN_ON[d.side] not in d.r.sent


def test_obd_independently_rechecks_road_before_flash(drive):
  d = drive
  assert d.step() == "off" and d.gate.pending
  d.s["carrotMan"].currentHighwayMonoTime = 0
  md, cs = oc.fresh_inputs(d.s, now=lambda: d.now / 1e9, now_ns=lambda: d.now)
  assert md is None and cs is not None
  d.r.step(.05, md, cs)
  assert oc.TURN_ON[d.side] not in d.r.sent


def test_two_seconds_never_start_motion(drive):
  assert all(drive.step() == "off" for _ in range(50))
  assert drive.r.sent.count(oc.TURN_ON[drive.side]) == 3
  assert oc.END_CONTROL in drive.r.sent and not drive.r.turn_held
  drive.push()
  assert drive.step() == "off"


def test_already_holding_never_arms(drive):
  assert drive.step(1) == "off"
  assert all(drive.step() == "off" for _ in range(45))
  assert oc.TURN_ON[drive.side] not in drive.r.sent


@pytest.mark.parametrize("fault", [
  "blind", "object", "brake", "hazard", "wrong", "stale", "echo", "held", "glitch", "attention",
  "line", "old_line", "link", "invalid", "model", "off", "delay", "can", "trailer", "steering_limit",
])
def test_inhibit_until_next_distinct_proposal(drive, fault):
  d, cs = drive, drive.cs
  d.ready()
  if fault == "glitch":
    assert d.step(1) == "off"
  elif fault == "wrong":
    assert d.step(-1) == "off"
  elif fault == "held":
    assert all(d.step(1) == "off" for _ in range(15))
  else:
    d.push()
  if fault == "blind":
    setattr(cs, d.side + "Blindspot", True)
  elif fault == "object":
    getattr(d.dh, d.side).side_object_detected = True
  elif fault == "brake":
    cs.brakePressed = True
  elif fault == "hazard":
    cs.hazardLights = True
  elif fault == "stale":
    d.s.alive["radarState"] = False
  elif fault == "echo":
    setattr(cs, d.side + "Blinker", True)
  elif fault == "attention":
    d.s["driverMonitoringState"].visionPolicyState.isDistracted = True
  elif fault == "line":
    setattr(cs.stockLaneMarkings, d.side, 1)
  elif fault == "link":
    d.gate.path = "/dev/null"
  elif fault == "invalid":
    d.gate.model_valid = False
  elif fault == "model":
    d.dh.bsm_abort_supported = False
  elif fault == "off":
    d.r.params.put_bool("TraversePassNudge", False)
  elif fault == "delay":
    d.dh.laneChangeDelay = 1.5
  elif fault == "can":
    cs.canValid = False
  elif fault == "trailer":
    cs.trailerConnected = True
  elif fault == "steering_limit":
    d.dh.desire_disable_count = 10
  assert d.step(fresh=fault != "old_line") == "off"
  assert all(d.step() == "off" for _ in range(35))
  assert not d.r.turn_held and not d.gate.pending
  assert not d.md.meta.passNudgeAccepted


def test_flash_without_ack_is_not_a_confirmation(drive):
  d = drive
  d.r.answers[oc.TURN_ON[d.side]] = "none"
  assert all(d.step() == "off" for _ in range(10))
  assert not d.gate.ack
  d.push()
  assert d.step() == "off"
  assert not d.r.turn_held


@pytest.mark.parametrize("signal_first,signal_return", [(False, False), (True, False), (False, True), (True, True)])
def test_two_distinct_confirmations(tmp_path, monkeypatch, signal_first, signal_return):
  monkeypatch.setattr(pa, "stock_lane_sample_fresh", lambda cs: True)
  d = Drive(tmp_path, "left")
  d.ready()
  if signal_first:
    d.confirm_signal()
    d.signal(False)
  else:
    d.push()
    assert d.step() == "laneChangeStarting"
  first = d.md.meta.passNudgeAccepted
  assert first and d.dh.bsm_abort_enabled and d.dh.bsm_abort_armed
  for _ in range(50):
    if d.step(prob=0.) == "off":
      break
  assert d.md.meta.laneChangeState == "off"
  d.s.plan.longitudinalPlanSource = "cruise"
  d.s.radar.leadOne.status = False
  assert d.step() == "off" and d.s.advisory.phase == "passing"
  obj = d.s.radar.init("leadsRight", 1)[0]
  obj.status = obj.radar = True
  obj.radarTrackId, obj.dRel, obj.vRel = 12, 10., -3.
  assert d.step() == "off"
  d.s.radar.init("leadsRight", 0)
  side = d.cs.blindspotApproach.right
  side.lit, side.state, side.approachKph = True, "receding", -8.
  assert d.step() == "off"
  side.lit, side.state, side.approachKph = False, "none", 0.
  for _ in range(120):
    assert d.step() == "off"
    assert not d.md.meta.passSignalStartMonoTime
  d.side, d.sign = "right", -1
  d.ready()
  assert d.gate.pending > first and d.md.meta.passNudgeAccepted == 0
  if signal_return:
    d.confirm_signal()
    d.signal(False)
  else:
    d.push()
    assert d.step() == "laneChangeStarting"
  assert d.md.meta.laneChangeDirection == "right" and d.md.meta.passNudgeAccepted > first
  assert not d.cs.leftBlinker and not d.cs.rightBlinker


def test_only_traverse_and_disabled_notice_cannot_be_armed_midway(drive):
  d = drive
  assert PassNudge.for_car(d.s.driver.CP, d.s, d.r.params) is not None
  d.r.params.put_bool("TraversePassNudge", False)
  assert d.step() == "off" and d.ss.passCheckStartMonoTime
  assert not d.gate.pending and not d.gate.cancelled
  d.r.params.put_bool("TraversePassNudge", True)
  assert all(d.step() == "off" for _ in range(15))
  assert not d.gate.pending and oc.TURN_ON[d.side] not in d.r.sent
  d.s.driver.CP.carFingerprint = "OTHER"
  assert PassNudge.for_car(d.s.driver.CP, d.s, d.r.params) is None


def test_disabled_does_not_intercept_normal_stalk_change(drive):
  d = drive
  d.r.params.put_bool("TraversePassNudge", False)
  assert d.step() == "off"
  d.signal()
  assert d.step() == "preLaneChange"
  assert d.step() == "laneChangeStarting"
  assert not d.gate.inhibit and not d.md.meta.passNudgeAccepted
  assert not d.r.sent.count(oc.TURN_ON[d.side])


def test_switch_on_after_startup_and_nudge_in_torque_mode(drive):
  d = drive
  d.r.params.put_bool("TraversePassNudge", False)
  d.gate = d.dh.pass_nudge = PassNudge.for_car(d.s.driver.CP, d.s, d.r.params)
  d.gate.clock, d.gate.path = lambda: d.now, d.r.ctl.status_path
  d.gate.model_valid = True
  d.r.params.put_bool("TraversePassNudge", True)
  d.dh.laneChangeNeedTorque = 1
  d.ready()
  d.push()
  assert d.step() == "laneChangeStarting"


@pytest.mark.parametrize("frames", [1, 2, 3, 39])
def test_signal_before_ack_or_neutral_or_too_late_cannot_start(drive, frames):
  d = drive
  assert all(d.step() == "off" for _ in range(frames))
  d.signal()
  assert all(d.step() == "off" for _ in range(45))
  assert not d.gate.pending and not d.gate.accepted and not d.r.turn_held


def test_held_signal_after_change_does_not_queue_another_lane(drive):
  d = drive
  d.ready()
  d.confirm_signal()
  for _ in range(70):
    if d.step(prob=0.) == "off":
      break
  assert d.md.meta.laneChangeState == "off"
  assert all(d.step() == "off" for _ in range(30))
  assert d.gate.inhibit and not d.dh.queued_lane_change


@pytest.mark.parametrize("obd_first", [True, False])
def test_same_side_signal_after_flash_ack_is_one_confirmation(drive, obd_first):
  d = drive
  d.ready()
  token = d.gate.pending
  if obd_first:
    d.signal()
    d.r.step(.02, d.md, d.cs)
  d.confirm_signal()
  assert d.md.meta.passNudgeAccepted == token
  assert str(d.md.meta.laneChangeDirection) == d.side
  assert d.dh.bsm_abort_armed and not d.r.turn_held
  assert d.step(-1) == "off"
  assert all(d.step() == "off" for _ in range(50))
  assert not d.gate.pending and not d.dh.queued_lane_change
  d.signal(False)
  assert d.step() == "off" and not d.gate.inhibit


@pytest.mark.parametrize("obstacle", [False, True])
def test_confirmation_with_full_lane_geometry_and_radar_processing(drive, obstacle):
  d, h = drive, drive.dh
  # Restore the actual geometry, lane marking, radar and maneuver checks
  # that the isolated BSM fixture normally stubs out.
  del h._process_sides, h._check_desire_state
  h.laneLineCheck = 1
  for line in d.md.laneLines:
    line.y = [line.y[0]] * 33
  for edge, y in zip(d.md.init("roadEdges", 2), (-6., 6.), strict=True):
    edge.y = [y] * 33
  d.md.meta.desireState = [0.] * 8
  d.md.orientationRate.z = [0.] * 33
  for _ in range(20):
    h._process_sides(d.cs, d.md, d.s.radar, stock_codes=(0, 0))
  d.ready()
  d.signal()
  assert d.step() == "off"
  if obstacle:
    obj = getattr(d.s.radar, "lead" + d.side.capitalize())
    obj.status, obj.dRel, obj.vLead = True, 6., d.cs.vEgo
    assert all(d.step() == "off" for _ in range(10))
    assert getattr(h, d.side).side_object_detected and not d.gate.pending
  else:
    assert d.step() == "off" and d.step() == "laneChangeStarting"
    assert h.bsm_abort_armed and d.md.meta.passNudgeAccepted


@pytest.mark.parametrize("fault", [
  "opposite", "both", "hazard", "atc", "torque", "pulse", "switch", "bsd", "no_release", "torque_required",
  "stale", "wrong_id", "wrong_side", "held", "old_ack", "timeout", "no_marker", "lost_lamps", "delay", "line", "brake", "blind",
])
def test_signal_never_falls_through_to_ordinary_lane_change(drive, fault):
  import json
  from pathlib import Path
  d = drive
  d.ready()
  d.signal()
  if fault in ("opposite", "both"):
    d.signal(fault == "both")
    setattr(d.cs, "rightBlinker" if d.side == "left" else "leftBlinker", True)
  elif fault == "hazard":
    d.cs.hazardLights = True
  elif fault == "atc":
    d.fixture.carrot_man.atcType = "atc " + d.side
  elif fault == "no_release":
    d.r.answers[oc.END_CONTROL] = "refused"
  elif fault == "torque_required":
    d.dh.laneChangeNeedTorque = 1
  assert d.step(int(fault == "torque")) == "off"
  if fault == "pulse":
    d.signal(False)
  elif fault == "switch":
    d.r.params.put_bool("TraversePassNudge", False)
  elif fault == "bsd":
    setattr(d.cs, d.side + "Blindspot", True)
  elif fault == "lost_lamps":
    d.cs.exteriorLamps.valid = False
  elif fault == "delay":
    d.dh.laneChangeDelay = 1.5
  elif fault == "line":
    setattr(d.cs.stockLaneMarkings, d.side, 1)
  elif fault == "brake":
    d.cs.brakePressed = True
  elif fault == "blind":
    getattr(d.cs.blindspotApproach, d.side).lit = True
  elif fault in ("stale", "wrong_id", "wrong_side", "held", "old_ack", "timeout", "no_marker"):
    path = Path(d.gate.path)
    status = json.loads(path.read_text())
    assert status["pass_handoff"] == d.gate.pending
    if fault == "stale":
      status["mono"] -= 2.
    elif fault == "wrong_id":
      status["pass_handoff"] -= 1
    elif fault == "wrong_side":
      status["pass_side"] = "right" if d.side == "left" else "left"
    elif fault == "held":
      status["turn_held"] = True
    elif fault == "old_ack":
      status["mono"] -= .2
    elif fault == "timeout":
      status.update(pass_signal=d.gate.pending, pass_ack=d.gate.pending, turn=d.side, turn_held=True)
      del status["pass_handoff"]
    else:
      del status["pass_handoff"]
    path.write_text(json.dumps(status))
  assert all(d.step() == "off" for _ in range(50))
  assert not d.gate.pending and not d.md.meta.passNudgeAccepted
  assert not d.dh.queued_lane_change


@pytest.mark.parametrize("fault", ["stale_ack", "wrong_side", "missing_file", "no_line", "near_line", "opposite",
                                   "stale_sensors", "old_id", "disconnect", "token_drop", "duplicate_sample"])
def test_recheck_on_release(drive, fault, monkeypatch):
  import json
  from pathlib import Path
  d = drive
  d.ready()
  d.push()
  path = Path(d.gate.path)
  if fault in ("stale_ack", "wrong_side", "old_id"):
    status = json.loads(path.read_text())
    if fault == "stale_ack":
      status["mono"] -= 2.
    elif fault == "wrong_side":
      status["turn"] = "right" if d.side == "left" else "left"
    else:
      status["pass_ack"] -= 1
    path.write_text(json.dumps(status))
  elif fault == "missing_file":
    path.unlink()
  elif fault == "no_line":
    d.md.laneLineProbs = [0.] * 4
  elif fault == "near_line":
    d.md.laneLines[1 if d.side == "left" else 2].y = [.1]
  elif fault == "opposite":
    assert d.step(-1) == "off"
  elif fault == "stale_sensors":
    d.s.valid["carControl"] = False
  elif fault == "disconnect":
    d.r.raise_on.add(oc.TURN_ON[d.side])
    assert all(d.step(1) == "off" for _ in range(7))
  elif fault == "token_drop":
    monkeypatch.setattr(d.s.advisory, "publish_check", lambda *args: None)
  elif fault == "duplicate_sample":
    d.gate.last_sample += 50_000_000
  assert d.step() == "off"
  assert not d.md.meta.passNudgeAccepted
  assert all(d.step() == "off" for _ in range(55))
  assert not d.r.turn_held


@pytest.mark.parametrize("fault", ["switch", "timeout", "future", "disabled_abort"])
def test_obd_rechecks_before_blinking(drive, fault):
  d = drive
  assert d.step() == "off"
  token = d.md.meta.passSignalStartMonoTime
  assert token != 0
  if fault == "switch":
    d.r.params.put_bool("TraversePassNudge", False)
  elif fault == "disabled_abort":
    d.r.params.put_bool("LaneChangeBsmAbort", False)
  elif fault == "timeout":
    d.md.meta.passSignalStartMonoTime = token - 2_000_000_000
  elif fault == "future":
    d.md.meta.passSignalStartMonoTime = token + 1_000_000_000
  for _ in range(5):
    d.r.step(.05, d.md, d.cs)
  assert not d.r.turn_held and oc.TURN_ON[d.side] not in d.r.sent


def test_new_blindspot_after_confirmation_keeps_existing_abort(drive):
  d = drive
  d.ready()
  d.push()
  assert d.step() == "laneChangeStarting"
  setattr(d.cs, d.side + "Blindspot", True)
  for _ in range(lane.CONFIRM):
    d.step()
  assert d.dh.bsm_aborted
  d.dh.bsm_abort_commit()
  assert d.dh.desire == log.Desire.none and d.dh.lane_change_state == lane.LCS.off
