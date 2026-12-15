"""One mirror check, one driver confirmation. Only the normal lane-change FSM can start a change."""
import json
import math
import time

from openpilot.common.params import UnknownKeyName
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_LEFT, BLINKER_RIGHT, LaneChangeState

_OBD_STATUS = "/dev/shm/obd-control.json"
_WINDOW_NS = 2_000_000_000
_DIRECTIONS = {"left": BLINKER_LEFT, "right": BLINKER_RIGHT}


class PassNudge:
  """After a matching flash ACK and neutral, accept a new nudge or a confirmed BCM takeover."""

  @classmethod
  def for_car(cls, cp, sm, params):
    # Sample the web opt-in once per new check, then recheck while pending.
    # No polling in ordinary driving and no re-arming a check mid-notice.
    return cls(sm, params) if cp.carFingerprint == "CHEVROLET_TRAVERSE" else None

  def _enabled(self):
    try:
      return self.params.get_bool("TraversePassNudge")
    except (UnknownKeyName, OSError):
      return False

  def __init__(self, sm, params, clock=time.monotonic_ns, path=_OBD_STATUS):
    self.sm, self.params, self.clock, self.path = sm, params, clock, path
    self.last_token = self.pending = self.cancelled = self.accepted = 0
    self.side = None
    self.neutral = self.push = self.push_samples = self.last_sample = self.last_tick = 0
    self.signal_since = self.handoff = 0
    self.ack = False
    self.inhibit = False
    self.quiet_until = 0
    self.model_valid = False

  @property
  def hold(self):
    return _DIRECTIONS[self.side] if self.pending and not self.signal_since else 0

  def cancel(self):
    if self.pending:
      self.quiet_until = self.clock() + 500_000_000
      self.cancelled = self.pending
      self.pending = 0
    return 0

  def settle(self, started):
    if started:
      self.accepted, self.pending = self.pending, 0
    else:
      self.cancel()

  def write_meta(self, meta):
    meta.passSignalStartMonoTime = self.pending
    meta.passNudgeAccepted = self.accepted
    meta.passNudgeCancelled = self.cancelled

  def _check_link(self, now):
    # This file is atomically replaced by obd_control at each edge. A flash marker
    # alone is not evidence: it is also set while an unanswered ON needs recovery.
    try:
      with open(self.path, encoding="utf-8") as f:
        s = json.loads(f.read(4096))
      if not isinstance(s, dict):
        return False
      if s.get("connected") is not True or s.get("error") != "":
        return False
      stamp = int(s["mono"] * 1e9) if type(s.get("mono")) in (float, int) else 0
      if self.signal_since and s.get("pass_handoff") == self.pending:
        if (not self.ack or s.get("pass_side") != self.side or s.get("turn_held") is not False or
            s.get("turn_lit") is not False or s.get("turn") is not None or s.get("pass_signal") or
            not self.pending <= stamp <= now or now - stamp > 550_000_000 or
            (not self.handoff and stamp < self.last_sample)):
          return False
        self.handoff = stamp
        return True
      if self.handoff:
        return False
      if s.get("pass_signal") != self.pending:
        return not self.ack and now - self.pending < 500_000_000
      if (not self.pending <= stamp <= now or now - stamp > 550_000_000 or
          s.get("turn") != self.side or s.get("turn_held") is not True):
        return False
      if s.get("pass_ack") != self.pending:
        return not self.ack and now - self.pending < 500_000_000
      self.ack = True
      return True
    except (OSError, ValueError, TypeError, OverflowError, RecursionError):
      return False

  def _fresh(self, now):
    sm = self.sm
    for name, limit in (("selfdriveState", 150), ("carState", 100), ("carControl", 150),
                        ("driverMonitoringState", 250), ("radarState", 250)):
      if not sm.valid[name] or not sm.alive[name] or not 0 <= now - sm.logMonoTime[name] <= limit * 1_000_000:
        return False
    ss, cc, dm = sm["selfdriveState"], sm["carControl"], sm["driverMonitoringState"]
    radar = sm["radarState"]
    err = radar.radarErrors
    if (not 0 <= now - radar.liveTracksMonoTime <= 300_000_000 or radar.leadCutInRisk.status or
        err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary):
      return False
    return (ss.enabled and ss.active and ss.state == "enabled" and cc.latActive and cc.longActive and
            dm.visionPolicyState.faceDetected and not (dm.visionPolicyState.isDistracted or dm.cameraUnavailable or
            dm.dm2Disabled or dm.lockout or dm.alwaysOnLockout or dm.noResponseForceDecel))

  def update(self, dh, cs, model, conflict, fresh_lines):
    self.accepted = 0
    # A competing blinker can also have removed the check upstream on this
    # very frame. Latch it before inspecting the new token, until release.
    signal = cs.leftBlinker or cs.rightBlinker
    self.inhibit = (conflict or signal) and (self.inhibit or bool(self.pending) or self.clock() < self.quiet_until)
    ss = self.sm["selfdriveState"]
    token = ss.passCheckStartMonoTime
    if not token or (token <= self.last_token and token != self.pending):
      return self.cancel()
    now = self.clock()
    side = str(ss.passCheckDirection)
    if not self.pending:
      self.last_token = token
      if not self._enabled():
        return 0
      self.pending = token
      self.inhibit = bool(signal or conflict)
      self.side, self.ack = side, False
      self.neutral = self.push = self.push_samples = self.last_sample = 0
      self.signal_since = self.handoff = 0
      self.last_tick = now
      # A restart during a notice must not create a second proposal.
      if not 0 <= now - token < 200_000_000:
        return self.cancel()
    if conflict or (signal and (cs.leftBlinker == cs.rightBlinker or cs.leftBlinker != (side == "left"))):
      self.inhibit = True
      return self.cancel()
    if (token != self.pending or side != self.side or side not in _DIRECTIONS or
        not 0 <= now - token < _WINDOW_NS or not 0 <= now - self.last_tick <= 150_000_000 or
        not self.model_valid or not fresh_lines or not self._fresh(now)):
      return self.cancel()
    self.last_tick = now
    target = dh.left if side == "left" else dh.right
    stock = cs.stockLaneMarkings
    if not dh.nudge_start_visible(model, side == "left") or dh._oem_blindspot(cs, side == "left"):
      return self.cancel()
    if (dh.lane_change_state != LaneChangeState.off or dh.desire_disable_count or dh.laneChangeNeedTorque < 0 or
        not dh.laneChangeBsmAbort or not dh.bsm_abort_supported or dh.laneChangeBsd != 1 or
        not cs.canValid or cs.canTimeout or not cs.exteriorLamps.valid or cs.trailerConnected or
        cs.hazardLights or cs.brakePressed or cs.gasPressed or
        cs.gearShifter != "drive" or not 70 <= cs.vEgo * 3.6 <= 145 or not stock.supported or
        getattr(stock, side) != 0 or cs.leftBlindspot or cs.rightBlindspot or not cs.blindspotApproach.valid or
        getattr(cs.blindspotApproach, side).lit or not target.lane_available or not target.lane_change_available or
        not target.lane_change_available_geom or target.side_object_detected or target.bsd_hold_counter or
        target.bsd_detected_now or target.lane_line_info_mod not in (0, 5)):
      return self.cancel()
    try:
      allowed = all(self.params.get_bool(k) for k in ("TraversePassNudge", "ObdControl", "ObdTurnSignalHold", "LaneChangeBsmAbort"))
    except (UnknownKeyName, OSError):
      allowed = False
    if not allowed:
      return self.cancel()
    sample = self.sm.logMonoTime["carState"]
    if sample <= self.last_sample or not math.isfinite(cs.steeringTorque):
      return self.cancel()
    if signal:
      # Traverse left/rightBlinker come from BCM 0x140. An OBD hold,
      # lamp phase, ATC command or pre-existing signal is never an edge.
      if (not self.ack or not self.neutral or sample - self.neutral < 100_000_000 or
          self.push or cs.steeringPressed or dh.laneChangeNeedTorque != 0):
        return self.cancel()
      self.signal_since = self.signal_since or sample
    elif self.signal_since:
      return self.cancel()
    if not self._check_link(now):
      return self.cancel()
    self.last_sample = sample
    if self.signal_since:
      # Both loops can see the edge first. Require a later car sample
      # still indicating that side after the BCM has taken control back.
      if sample - self.signal_since > 500_000_000:
        return self.cancel()
      if not self.handoff or sample <= self.handoff or sample - self.signal_since < 100_000_000:
        return 0
      if not 0 <= dh.laneChangeDelay <= (now - token) * 1e-9:
        return self.cancel()
      return _DIRECTIONS[side]
    if not self.ack:
      return self.cancel() if cs.steeringPressed else 0
    if cs.steeringPressed:
      toward = cs.steeringTorque > 0 if side == "left" else cs.steeringTorque < 0
      if not toward or not self.neutral or sample - self.neutral < 100_000_000:
        return self.cancel()
      self.push = self.push or sample
      self.push_samples += 1
      if sample - self.push > 600_000_000:
        return self.cancel()
    elif self.push:
      # A fresh release ends the driver's nudge. Do not start on a timer,
      # on a sustained steering input, or later when a different block clears.
      if (self.push_samples < 2 or not 100_000_000 <= sample - self.push <= 600_000_000 or
          not 0 <= dh.laneChangeDelay <= (now - token) * 1e-9):
        return self.cancel()
      return _DIRECTIONS[side]
    else:
      self.neutral = self.neutral or sample
    return 0
