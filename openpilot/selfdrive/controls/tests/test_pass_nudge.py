"""Integrated mirror check -> model -> fake OBD -> model. No pub sockets, vehicle or real adapter."""
import pytest
from openpilot.cereal import log
from openpilot.selfdrive.carrot.tests.test_obd_control import turn_rig, oc
from openpilot.selfdrive.controls.lib.desire_lib.pass_nudge import PassNudge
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
    self.r.step()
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


def test_two_distinct_confirmations_without_stalk(tmp_path, monkeypatch):
  monkeypatch.setattr(pa, "stock_lane_sample_fresh", lambda cs: True)
  d = Drive(tmp_path, "left")
  d.ready()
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
  d.push()
  assert d.step() == "laneChangeStarting"
  assert d.md.meta.laneChangeDirection == "right" and d.md.meta.passNudgeAccepted > first
  assert not d.cs.leftBlinker and not d.cs.rightBlinker


def test_only_traverse_with_distinct_opt_in(drive):
  d = drive
  assert PassNudge.for_car(d.s.driver.CP, d.s, d.r.params) is not None
  d.r.params.put_bool("TraversePassNudge", False)
  assert PassNudge.for_car(d.s.driver.CP, d.s, d.r.params) is None
  d.r.params.put_bool("TraversePassNudge", True)
  d.s.driver.CP.carFingerprint = "OTHER"
  assert PassNudge.for_car(d.s.driver.CP, d.s, d.r.params) is None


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
