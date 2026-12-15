"""Traverse mirror-check reminders. Read-only UI state, with no vehicle command or lane-clear verdict."""
import math

from openpilot.selfdrive.car.stock_lane_markings import stock_lane_sample_fresh
from openpilot.selfdrive.carrot.deceleration_display import deceleration_pick

NOTICE_S = 2.0
FOLLOW_S = 4.0
RETURN_WAIT_S = 6.0
COOLDOWN_S = 60.0
SOURCES = ("carState", "selfdriveState", "carControl", "radarState", "longitudinalPlan",
           "modelV2", "driverMonitoringState", "carrotMan")


def _eligible(sm, session, now):
  if not sm.seen.get("carParams") or not sm.valid["carParams"] or sm["carParams"].carFingerprint != "CHEVROLET_TRAVERSE":
    return False
  if not all(sm.valid[s] and sm.alive[s] and sm.recv_frame[s] >= session and
             0 <= now - sm.recv_time[s] <= .3 and 0 <= now - sm.logMonoTime[s] / 1e9 <= .3 for s in SOURCES):
    return False
  plan, cs = sm["longitudinalPlan"], sm["carState"]
  if not cs.canValid or cs.canTimeout or not cs.blindspotApproach.valid:
    return False
  ss, cc, nav = sm["selfdriveState"], sm["carControl"], sm["carrotMan"]
  # The phone bridge can publish a verified speed limit without a road class. Use it only for a
  # mirror reminder, paired with positive camera evidence of our lane in _side_objection.
  if not (nav.externalNavigationActive and nav.roadLimitSpeedValid and 90 <= nav.nRoadLimitSpeed <= 120):
    return False
  if not plan.signalDetectionSuspended and nav.externalNavigationSource != "navdy":
    return False
  if not (ss.enabled and cc.latActive and cc.longActive and cs.gearShifter == "drive" and
          cs.stockLaneMarkings.supported and stock_lane_sample_fresh(cs) and cs.brakeLightsValid):
    return False
  if (cs.gasPressed or cs.brakePressed or cs.hazardLights or cs.rightBlinker or plan.fcw or plan.shouldStop or
      plan.cutInEarlyCut > 0 or sm["modelV2"].meta.laneChangeBsmAbort != "none" or ss.alertStatus == "critical"):
    return False
  dm = sm["driverMonitoringState"]
  if (dm.dm2Disabled or dm.lockout or dm.alwaysOnLockout or dm.cameraUnavailable or dm.noResponseForceDecel or
      dm.visionPolicyState.isDistracted or not dm.visionPolicyState.faceDetected):
    return False
  radar = sm["radarState"]
  err = radar.radarErrors
  if (err.canError or err.radarFault or err.wrongConfig or err.radarUnavailableTemporary or
      not 0 <= now - radar.liveTracksMonoTime / 1e9 <= .3 or radar.leadCutInRisk.status):
    return False
  if not (70 <= cs.vEgo * 3.6 <= 145 and 70 <= cs.vCruise <= 160 and cs.vCruise - 1 <= plan.cruiseTarget <= 160
          and cs.vCruise - 1 <= nav.desiredSpeed <= 250):
    return False
  if 0 < nav.xDistToTurn <= 1000 or 0 < nav.xSpdDist <= 1000 or 0 < nav.sdiDist <= 1000:
    return False
  pick = deceleration_pick(cs, ss, cc, plan, nav)
  return pick is None or (pick.state.phase == "complete" and pick.target_kph >= cs.vCruise)


def _target(sm):
  return min(sm["carState"].vCruise, sm["carrotMan"].nRoadLimitSpeed)


def _side_objection(sm, left):
  """A quiet side is only a prerequisite for asking the driver to look."""
  cs, meta, radar = sm["carState"], sm["modelV2"].meta, sm["radarState"]
  lanes = sm["carrotMan"].laneEstimate
  if lanes.agreement < 0:
    return True
  if not sm["longitudinalPlan"].signalDetectionSuspended and (lanes.leftSource != "camera" or lanes.laneFromLeft != (2 if left else 1)):
    return True
  if left:
    if (cs.stockLaneMarkings.left != 0 or cs.leftBlindspot or cs.blindspotApproach.left.lit or
        not meta.laneChangeAvailableLeft or meta.laneChangeObstacleLeft or not 2.7 <= meta.laneWidthLeft <= 4.7):
      return True
    objects = (radar.leadLeft, *radar.leadsLeft)
  else:
    if (cs.stockLaneMarkings.right != 0 or cs.rightBlindspot or cs.blindspotApproach.right.lit or
        not meta.laneChangeAvailableRight or meta.laneChangeObstacleRight or not 2.7 <= meta.laneWidthRight <= 4.7):
      return True
    objects = (radar.leadRight, *radar.leadsRight)
  for obj in objects:
    if obj.status and (not math.isfinite(obj.vLead) or not math.isfinite(obj.dRel) or
                       obj.dRel < 2.5 * cs.vEgo or obj.vLead * 3.6 < _target(sm) - 3):
      return True
  return False


def _slower_lead(sm):
  plan, cs = sm["longitudinalPlan"], sm["carState"]
  lead = sm["radarState"].leadOne
  if (plan.longitudinalPlanSource == "lead0" and plan.hasLead and lead.status and lead.radar and
      lead.radarTrackId >= 0 and 1.1 * cs.vEgo < lead.dRel < 3.5 * cs.vEgo and
      0 < lead.vLead * 3.6 <= _target(sm) - 10 and abs(lead.vLead - cs.vEgo) < 2 and
      cs.vEgo * 3.6 <= _target(sm) - 8 and not _side_objection(sm, True)):
    return lead.radarTrackId
  return None


class PassAdvisory:
  """Two-second notices expire silently. Observe a separate left signal and model change before considering return."""
  def __init__(self):
    self.session = None
    self.last_time = None
    self.cooldown = 0.
    self._cancel()

  def _cancel(self):
    self.phase = "idle"
    self.track = None
    self.since = None
    self.deadline = 0.
    self.right_seen = None

  def update(self, sm, session, now, obscured=False):
    if session != self.session or self.last_time is None or now < self.last_time:
      self.session, self.cooldown = session, 0.
      self._cancel()
    elif now - self.last_time > .35:
      self._cancel()
    self.last_time = now
    if self.phase == "idle" and now < self.cooldown:
      return None
    if (self.phase != "idle" and now >= self.deadline) or not _eligible(sm, session, now):
      self._cancel()
      return None
    cs, meta = sm["carState"], sm["modelV2"].meta
    blocked = obscured or sm["selfdriveState"].alertSize != "none"
    state = str(meta.laneChangeState)
    if self.phase == "left" and cs.leftBlinker:
      self.phase, self.deadline = "signal", now + 12.
    if self.phase == "signal" and state == "laneChangeStarting" and meta.laneChangeDirection == "left":
      self.phase = "changing"
    if self.phase == "changing" and state == "laneChangeFinishing" and meta.laneChangeDirection == "left":
      self.phase = "finishing"
    if self.phase == "finishing" and state == "off":
      self.phase, self.deadline, self.since = "passing", now + 60., None
    if self.phase in ("signal", "changing", "finishing"):
      if meta.laneChangeDirection == "right" or (self.phase != "signal" and state == "off"):
        self._cancel()
      return None

    if state != "off" or cs.leftBlinker or meta.desire != "none":
      self._cancel()
      return None
    if self.phase == "left":
      if blocked or _slower_lead(sm) != self.track:
        self._cancel()
        return None
      return "left" if now < self.since + NOTICE_S else None
    if self.phase == "idle":
      track = None if blocked else _slower_lead(sm)
      if track is None or track != self.track:
        self.track, self.since = track, now
      elif now - self.since >= FOLLOW_S:
        self.phase, self.since, self.deadline = "left", now, now + 10.
        self.cooldown = now + COOLDOWN_S
        return "left"
      return None

    # Seeing the old lead in front on the right, then a receding BSM report, is stronger evidence than
    # a missing radar track. Neither identifies the rear gap. Never turn a timeout into permission.
    if self.phase == "passing":
      if self.right_seen is not None and now - self.right_seen >= 5:
        self._cancel()
        return None
      for obj in sm["radarState"].leadsRight:
        if obj.status and obj.radar and obj.radarTrackId == self.track and 0 < obj.dRel < 20 and obj.vRel < -1:
          self.right_seen = now
      side = cs.blindspotApproach.right
      if self.right_seen is not None and side.lit and side.state == "receding" and side.approachKph < 0:
        self.phase = "passed"
      return None
    if blocked or _side_objection(sm, False):
      if self.phase == "right":
        self._cancel()
      self.since = None
      return None
    if self.phase == "passed":
      if self.since is None:
        self.since = now
      if now - self.since < RETURN_WAIT_S:
        return None
      self.phase, self.deadline = "right", now + NOTICE_S
      self.cooldown = now + COOLDOWN_S
    return "right"
