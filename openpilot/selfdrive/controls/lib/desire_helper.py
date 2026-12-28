import math

import numpy as np


from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.common.filter_simple import MyMovingAverage
from openpilot.common.realtime import DT_MDL
from openpilot.common.params import Params
from openpilot.selfdrive.car.stock_lane_markings import UNKNOWN_LANES, stock_lane_codes
from openpilot.selfdrive.carrot.bluetooth.model import WEB_RUNTIME, CommandReader

from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  LaneChangeState, LaneChangeDirection, TurnDirection,
  LANE_CHANGE_SPEED_MIN, LANE_CHANGE_TIME_MAX,
  ATC_RETRY_COOLDOWN_S, ATC_RETRY_MAX, ATC_OFF_OTHER_S,
  ATC_TOLLGATE_WINDOW_M, ATC_LAST_START_S, ATC_GUIDANCE_GAP_S,
  ATC_NEW_GUIDANCE_DIST_JUMP_M, ATC_REQUEST_TYPES,
  ATC_ABANDON_S, ATC_ABANDON_RELEASE_S,
  ATC_ARRIVAL_SETTLE_S,
  ATC_MAX_CURVE_LAT_ACCEL, ATC_CURVE_WINDOW_N,
  ATC_MIN_LEAD_DIST_M, ATC_MIN_LEAD_TTC_S, ATC_CLEAR_CONFIRM_S,
  ATC_EVT_KEEP, ATC_EVT_TTL_S,
  BLINKER_NONE, BLINKER_LEFT, BLINKER_RIGHT,
  DESIRES, TURN_DESIRES
)
from openpilot.selfdrive.controls.lib.desire_lib.side_state import SideState
from openpilot.selfdrive.controls.lib.desire_lib.maneuver_classifier import classify_maneuver_type
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_REQUEST_WAIT_S, LaneCrossing, LeverForcedTurn, LeverRequestWait, lever_maneuver
from openpilot.selfdrive.controls.lib.desire_lib.merge_assist import MergeAssist, TollgatePassed
from openpilot.selfdrive.controls.lib.desire_lib.web_lane import WebLaneRequest

# Without a model-detected crossing, a lever press this early in laneChangeFinishing is still the driver
# re-lighting the lamp of the change that just crossed, not a request for the next one.
STALK_QUEUE_GUARD_S = 0.3
# LaneChangeBsmAbort (see _bsm_abort). The model plans back to the lane the car centre is in once its desire history is
# cleared (modeld clears it on bsm_aborted): an open-loop replay of the stock model on Traverse lane changes, 2026-12-14.
# It turns a change back only this early: the model's line crossing misses some crossings (4 of 24 comma changes on the
# 2026-10~12 Traverse logs; the change-side line probability drops to ~0.1 during a change), and changes started from the
# lane centre crossed 2.06-4.16 s after the start (28 changes). Camera time (modelV2.timestampEof), so a dropped frame
# never stretches it.
BSM_ABORT_MAX_S = 1.8
# ... and never once a change-side line (any confidence) shows the car centre this close to it or past it, in case the
# model relabels the lines late
BSM_ABORT_CROSS_M = 0.1
# ... and never for a change that started with the car centre this close to the change-side line (already on its way
# over, e.g. the driver steering it: those crossed 0.35-1.95 s after the start, or before it), when that line is seen.
BSM_ABORT_MIN_START_Y = 1.0
BSM_ABORT_START_LINE_PROB = 0.3
# the signal must stay on this long (camera time, and at least 2 model frames): two 10 Hz samples of GM 0x142 at least,
# so one stray sample never steers the car back
BSM_ABORT_CONFIRM_S = 0.15
# modelV2.meta.laneChangeBsmAbort (the alert, the side turned back from) stays on this long after a turn-back, unless
# a new lane change or turn starts
BSM_ABORT_ALERT_S = 3.0
# after a turn-back no lane change or turn that way starts until nothing (driver lamp, lever, ATC, a remote or carrot
# command) has asked for it this long
BSM_ABORT_RELEASE_S = 0.5

# ── Auto overtake (automatic left-lane overtake) ──────────────────────────
# When the lead car is this much slower than the cruise set speed, start an
# automatic overtake to the left lane: announce with the existing lane-change
# notification (left blinker + HUD), wait OVERTAKE_ANNOUNCE_S, then start the
# lane change through the normal auto-lane-change path. A solid centre line
# (left lane_change_available false) blocks the overtake entirely — it is
# never even announced. So does a car within OVERTAKE_LEFT_BOX_M ahead or
# behind in the left lane (model box, checked at the trigger).
OVERTAKE_SPEED_DIFF_KPH = 20.0
OVERTAKE_ANNOUNCE_S = 2.0
OVERTAKE_ARMED_TIMEOUT_S = 3.0
OVERTAKE_MIN_SPEED_KPH = 60.0
OVERTAKE_MAX_LEAD_DIST_M = 150.0
# Minimum lead distance to START an overtake (user report 2026-12-26: the
# lane change began too close behind the lead). The trigger used to have
# only the 150 m upper bound, so if the left lane cleared late the change
# could start right behind the lead. The minimum grows with ego speed
# (headway) and with closing speed (time-to-collision), so the announce
# time is spent far behind the lead, not closing on it:
#   100 km/h vs 80 -> 50 m, 100 vs 70 -> 58 m, 110 vs 70 -> 78 m.
# If the gap is already smaller, the overtake does not start (and an
# announcement in progress cancels); it can start once the gap opens up.
OVERTAKE_MIN_LEAD_DIST_M = 40.0
OVERTAKE_MIN_LEAD_HEADWAY_S = 1.8
OVERTAKE_MIN_LEAD_TTC_S = 7.0
# Explicit left-lane box (user request): no car within this distance ahead
# or behind in the left lane when the overtake triggers. The model only
# sees forward and this car has no rear sensor, so "behind" is covered as
# far as the model reports it (x < 0) plus the existing left BSD hook in
# lane_change_available; the driver is the rear sensor until the
# low-speed CAN sniffer feeds 0x142.
OVERTAKE_LEFT_BOX_M = 10.0
# Signal-stop guard: when the model plans to stop, a planned stop point this
# close to the lead car counts as stopping FOR the lead (lead following),
# not for a signal. The same 2 m boundary the signal-stop logic already uses
# (lead_in_stop_range) to tell a lead stop from a signal stop.
OVERTAKE_SIGNAL_STOP_LEAD_GAP_M = 2.0

# ── Auto overtake return (return to the original lane after an overtake) ───
# Simple rules (user request, 2026-12-08): after the left lane change,
# wait OVERTAKE_RETURN_WAIT_S in the left lane, then return when the right
# lane is clear OVERTAKE_RETURN_BOX_M ahead and behind; if a car is inside
# that box, stay left. The pass is NOT dead-reckoned any more (the old
# B/C/D estimate is gone): the 7 s wait at a 20 km/h speed difference
# already opens ~39 m to the overtaken car, so the 10 m box is a safety
# net, not the pass measurement.
#
# Rear-side check (user request: keep the code in place even though the
# signal is empty today): the return checks carstate.rightBlindspot, the
# right SideState BSD hold and side-object flag every frame. Today all three
# are always clear on this car, so they only bite when the model/radar sees
# something on the right. When the low-speed CAN sniffer feeds 0x142 into
# carstate.rightBlindspot, the same code starts working with no change here
# (carstate is the single funnel: opendbc/car/gm/carstate.py reads
# BCMBlindSpotMonitor into left/rightBlindspot).
#
# One more stay-left rule (safe-overtake review): if a slower car is ahead
# in the right lane, returning would put us behind it and force another
# overtake right away — stay left instead.
OVERTAKE_RETURN_ANNOUNCE_S = 5.0
OVERTAKE_RETURN_ARMED_TIMEOUT_S = 3.0
OVERTAKE_RETURN_WAIT_S = 10.0
OVERTAKE_RETURN_TIMEOUT_S = 30.0
OVERTAKE_RETURN_COOLDOWN_S = 30.0
OVERTAKE_RETURN_BOX_M = 15.0
OVERTAKE_RETURN_BOX_MIN_PROB = 0.5
OVERTAKE_RETURN_AHEAD_SLOW_MAX_M = 50.0
OVERTAKE_RETURN_AHEAD_SLOW_MARGIN_MS = 1.0
# DRAFT (for review): extra geometric 'fully passed' guard for the return.
# This car gives no stock rear BSM and no radar side leads, so the camera
# model is the only sensor and it misses a car right beside you -> the return
# could start before the overtaken car was fully passed. Independently of any
# sensor, require that ego has pulled ahead by the entry gap plus two car
# lengths + buffer before confirming the return.
OVERTAKE_PASS_MARGIN_M = 15.0


def preparation_blinker_hold(lane_change_state, lane_change_direction, overtake_state, return_state):
  """Side whose turn lamps to flash while an automatic lane change is only being prepared.

  The lamp used to start when the change itself started (desire laneChangeLeft/Right), so an ATC /
  auto-overtake change waited in preLaneChange with no signal at all (user report 2026-12-26).
  Flash from the preparation on: the whole preLaneChange wait, and the auto-overtake / return
  announcement that precedes it. Returns BLINKER_LEFT / BLINKER_RIGHT / BLINKER_NONE; the caller
  only uses it when no explicit request (lever wait, web button, pass nudge, queued press) holds
  a side, and obd_control still leaves the lamps to the driver while his lever flashes them.
  """
  if overtake_state in ("announcing", "armed"):
    return BLINKER_LEFT
  if return_state in ("announcing_right", "armed_right"):
    return BLINKER_RIGHT
  if lane_change_state == LaneChangeState.preLaneChange:
    return {LaneChangeDirection.left: BLINKER_LEFT,
            LaneChangeDirection.right: BLINKER_RIGHT}.get(lane_change_direction, BLINKER_NONE)
  return BLINKER_NONE


class DesireHelper:
  def __init__(self):
    self.params = Params()
    self.pass_nudge = None
    self.nudged_change = False
    self.bluetooth_commands = CommandReader('lane')
    self.web_commands = CommandReader('lane', root=WEB_RUNTIME)
    self.web_lane = WebLaneRequest()   # a Carrot web lane-change button press (desire_lib/web_lane.py)
    self.web_change = False            # the change under way started from it: its side stays for the counter-steer cancel
    self.merge_assist = MergeAssist()  # left change out of a motorway entry lane (desire_lib/merge_assist.py)
    self.merge_assist_enabled = False
    self.merge_change = False          # the change under way started from it (counter-steer cancels it)
    self.params_read = False           # no web request before the lane-change settings were read once
    self.frame = 0

    # FSM core
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.lane_change_timer = 0.0
    self.lane_change_ll_prob = 1.0
    self.lane_change_delay = 0.0
    self.maneuver_type = "none"  # "none" / "turn" / "lane_change"

    self.desire = log.Desire.none
    self.turn_direction = TurnDirection.none
    self.enable_turn_desires = True
    self.turn_desire_state = False
    self.desire_disable_count = 0
    self.turn_disable_count = 0

    # per-side states
    self.left = SideState("left")
    self.right = SideState("right")
    self.previous_stock_lane_codes: tuple[int, int] | None = None

    # blinker/ATC state (원본 변수들 유지)
    self.blinker_ignore = False
    self.driver_blinker_state = BLINKER_NONE
    self.carrot_blinker_state = BLINKER_NONE
    self.carrot_lane_change_count = 0
    self.carrot_cmd_index_last = 0
    self.atc_type = ""
    self.atc_active = 0  # 0: 없음, 1: ATC 동작, 2: 충돌

    # auto lane change
    self.auto_lane_change_enable = False
    self.next_lane_change = False
    self.atc_tollgate = TollgatePassed()
    self.atc_tollgate_left_m = 0.0   # of the stretch after a toll gate in which ATC may cross more than one lane
    self._atc_push_side = BLINKER_NONE  # a request that ended while its next change waited for the driver's push
    self._atc_push_dist = self._atc_push_age = 0.0

    # ATC auto lane-change retry control (3번: 실패/재시도).
    # Cooldown (5 s) after a failure, at most 2 retries per guidance.
    # The counter binds to one guidance: it resets when the ATC request
    # ends (type leaves fork/atc) or a new guidance appears (xDistToTurn
    # jumps up). The cooldown timer is NOT reset by a guidance change.
    # Driver blinker changes never go through this gate.
    self.atc_retry_count = 0
    self.atc_cooldown_timer = 0.0
    self.atc_no_retry_guidance = False  # driver cancelled: no auto retry for this guidance
    self.atc_failure_reason = ""  # "", "timeout", "driver_cancel" (logging hook; window_closed is log-only, never counted)
    self.atc_abandoned = False  # give-up latch: too little time left for a retry
    self.atc_remaining_s = -1.0  # xDistToTurn / max(v_ego, 5); -1 when no request
    self._atc_retry_disabled = False  # kill switch (AtcRetryDisabled, Params, ~1 s read): True turns the retry control off, logging continues
    self._atc_attempt_active = False  # an ATC lane change is in Starting/Finishing
    self._atc_reset_during_attempt = False  # guidance reset mid-attempt; the change may still finish
    self._trailer_blocked_prev = False  # edge-trigger for the trailer event
    self._atc_prev_x_dist_to_turn = 0.0
    self._atc_off_duration = 0.0  # how long the FSM has been off with the wait still active (for the "other" close)

    # ATC retry logging (transition events, once per transition).
    # desireLog is composed from the per-frame ATC status line plus a
    # queue of recent events. Each event gets a monotonic sequence number
    # (#n) so post-processing can dedupe the 20 Hz repeats and tell two
    # identical events apart; the queue keeps the last 5 and expires
    # after 5 s, so a stale event never reads as "in progress".
    self._desire_log_atc = ""  # "ATC:RETRY=...CD=...R=...AB=...REM=..."
    self._evt_seq = 0  # monotonic event sequence number
    self._evt_queue = []  # [(seq, msg, t_s)] recent events
    self._evt_clock_s = 0.0  # accumulated time for event expiry
    self._atc_pre_active = False  # waiting in preLaneChange under an ATC-only request
    self._atc_pre_entry_rem = -1.0  # remaining time at preLaneChange entry
    self._atc_pre_wait_s = 0.0  # time spent waiting (preLaneChange + settle)
    self._atc_clear_side = ""  # side name the clear-confirm timer below belongs to
    self._atc_clear_timer = 0.0  # continuous fully-clear time under an ATC-only request

    # auto overtake (left-lane overtake when the lead is much slower than the
    # cruise set speed). States: "off" -> "announcing" (left blinker on, the
    # existing lane-change notification) -> "armed" (auto-lane-change path
    # armed, waiting for the FSM to start the change) -> "off" once the lane
    # change starts or the arming times out. A solid centre line blocks the
    # overtake before it is even announced. Disabled entirely when the
    # AutoOvertake setting is off (default on).
    self._overtake_state = "off"
    self._overtake_timer = 0.0
    self.auto_overtake_enabled = True
    # Per-road-type auto-overtake suppression (AutoOvertakeNo* toggles).
    # True = do not auto-overtake on that nav road class (roadCategory):
    # 0 expressway, 1 urban expressway, 2 national road. Defaults match
    # the registered param defaults: only the national road is suppressed.
    self.overtake_no_expressway = False
    self.overtake_no_urban_expressway = False
    self.overtake_no_national_road = True
    # Signal-stop guard for the auto overtake: moving averages matching
    # CarrotPlanner's stop detection (vFilter window 10, xStop median 3).
    self._signal_v_filter = MyMovingAverage(10)
    self._signal_stop_x_filter = MyMovingAverage(3)

    # auto overtake return (return to the original lane after an overtake).
    # States: "off" -> "overtaking" (left lane, waiting OVERTAKE_RETURN_WAIT_S
    # and watching the right lane) -> "announcing_right" (right blinker, 5 s)
    # -> "armed_right" (auto-lane-change path armed, up to 3 s) -> "off"
    # once the FSM starts the right lane change. Same AutoOvertake toggle as
    # the overtake; no separate setting. One return per overtake; after a
    # return the overtake is paused for OVERTAKE_RETURN_COOLDOWN_S so it
    # does not immediately re-overtake the same slow lead.
    self._return_state = "off"
    self._return_timer = 0.0
    self._return_pending = False
    self._return_change_started = False
    self._return_left_lane_timer = 0.0
    self._return_cooldown_timer = 0.0
    self._overtake_pass_gap0 = 0.0   # entry gap (m) to the overtaken lead, latched at trigger
    self._overtake_lead_v = 0.0      # overtaken lead speed (m/s) latched at trigger
    self._overtake_rel_adv = 0.0     # relative distance (m) ego has pulled ahead since entering the left lane


    # turn-signal lever presses (carState.*BlinkerStalkCount): an explicit request for the next lane change
    self.stalk_counts = None
    self.queued_lane_change = BLINKER_NONE
    self.finishing_timer = 0.0
    self._arrival_settle_timer = 0.0  # (2번) time the arrival signal has held continuously in Finishing
    self.queued_wait = 0.0
    self.lever_wait = LeverRequestWait()
    self.lever_forced_turn = LeverForcedTurn()
    self.crossing = LaneCrossing()
    self.blinker_hold_direction = LaneChangeDirection.none  # modelV2.meta.laneChangeBlinkerHold
    self.lever_turn = False  # modelV2.meta.leverTurn: the turn desire comes from a latched lever
    # modelV2.meta.laneChangeAutoRequest: an automatic request (ATC,
    # auto-overtake/return, remote, web button) is asking for a lane
    # change this frame, as opposed to the driver's lever alone.
    self.lane_change_auto_request = False

    # keep pulse
    self.keep_pulse_timer = 0.0

    # params
    self.laneChangeNeedTorque = 0
    self.laneChangeBsd = 0
    self.laneLineCheck = 0
    self.laneChangeDelay = 0.0
    self.laneChangeMinSpeed = self._read_min_speed()  # m/s, 0 = no minimum; from the first frame on, not 5 s later
    self.blinkerLatchedTurn = 0.0  # m/s, 0 = off
    self.laneChangeLeverWait = False
    self.laneChangeBsmAbort = False

    # LaneChangeBsmAbort
    self.bsm_abort_supported = False  # set by modeld each frame: the model now driving has a desire history it can clear
    self.bsm_abort_enabled = False    # decided when this laneChangeStarting began (setting, model, start position)
    self.bsm_abort_armed = False      # the change side's signal was off at the start, or seen off since
    self.bsm_abort_on_frames = 0
    self.bsm_abort_on_since = None    # camera time (s) the signal came on, this run of frames
    self.bsm_abort_start_t = None     # camera time (s) of the start transition
    self.bsm_abort_crossed = False    # a change-side line put the car centre at or past it during this change
    self.bsm_aborted = False          # this update wants the change turned back: modeld clears the model's desire
                                      # history, then bsm_abort_commit() (or bsm_abort_clear_failed()) settles it
    self.bsm_abort_pending_dir = LaneChangeDirection.none
    self.bsm_abort_alert_frames = 0  # model frames the turn-back alert has left, this one included
    self.bsm_abort_alert_side = LaneChangeDirection.none
    self.bsm_abort_alert = LaneChangeDirection.none   # modelV2.meta.laneChangeBsmAbort: the side turned back from
    # per side: frames nothing has asked for that side since a turn-back from it (None: not blocked)
    self.bsm_abort_blocks = {BLINKER_LEFT: None, BLINKER_RIGHT: None}

    # misc
    self.prev_desire_enabled = False
    self.desireLog = ""

    # externally readable flags
    self.lane_change_available_left = False
    self.lane_change_available_right = False
    self.lane_change_obstacle_left = False
    self.lane_change_obstacle_right = False

  # ─────────────────────────────────────────────
  # params/model
  # ─────────────────────────────────────────────
  def _update_params_periodic(self):
    if self.frame % 100 == 0:
      self.laneChangeNeedTorque = self.params.get_int("LaneChangeNeedTorque")
      self.laneChangeBsd = self.params.get_int("LaneChangeBsd")
      self.laneLineCheck = self.params.get_int("LaneLineCheck")
      self.laneChangeDelay = self.params.get_float("LaneChangeDelay") * 0.1
      self.laneChangeMinSpeed = self._read_min_speed()
      self.blinkerLatchedTurn = self.params.get_int("BlinkerLatchedTurn") * CV.KPH_TO_MS
      self.laneChangeLeverWait = self.params.get_bool("LaneChangeLeverWait")
      self.auto_overtake_enabled = self.params.get_bool("AutoOvertake")
      try:
        self.merge_assist_enabled = self.params.get_bool("HighwayMergeAssist")
      except Exception:   # Python updated without a rebuild: the key is not registered yet
        self.merge_assist_enabled = False
      # Per-road-type overtake toggles. A device whose Python was pulled
      # without a rebuild has no registered key and get_bool raises (same
      # as AtcRetryDisabled below): keep the defaults then, i.e. suppress
      # only on national roads, matching the behaviour before the toggles.
      try:
        self.overtake_no_expressway = self.params.get_bool("AutoOvertakeNoExpressway")
        self.overtake_no_urban_expressway = self.params.get_bool("AutoOvertakeNoUrbanExpressway")
        self.overtake_no_national_road = self.params.get_bool("AutoOvertakeNoNationalRoad")
      except Exception:
        self.overtake_no_expressway = False
        self.overtake_no_urban_expressway = False
        self.overtake_no_national_road = True
    # ATC retry kill switch (AtcRetryDisabled): read at ~1 s intervals
    # (20 frames), not every frame. Inverted name: the key missing
    # (get_bool False) means the retry control is ON (the default);
    # True turns the whole retry control off while logging continues.
    # The key lives in the compiled params table: on a device where only
    # the Python was updated (git pull, no rebuild) the key is not
    # registered and get_bool raises — so an exception also means ON.
    if self.frame % 20 == 0:
      try:
        disabled = self.params.get_bool("AtcRetryDisabled")
      except Exception:
        disabled = False
      if self._atc_retry_disabled and not disabled:
        # Switch turned back ON (Disabled True -> False): the retry
        # control was off, so a stale cooldown / cap / ban from before
        # could still be set — reset the retry state for a clean start.
        # (The wait/attempt state is about the current maneuver and is
        # left alone.)
        self.atc_retry_count = 0
        self.atc_cooldown_timer = 0.0
        self.atc_no_retry_guidance = False
        self.atc_abandoned = False
        self.atc_failure_reason = ""
      self._atc_retry_disabled = disabled
      self.laneChangeBsmAbort = self.params.get_bool("LaneChangeBsmAbort")
      self.params_read = True

  def _read_min_speed(self):
    """LaneChangeMinSpeed (km/h) in m/s. Never written, a Params table that predates it, or below 0: the default, not 0
    (as Navdy reads it, policy.read_lane_change_min_kph)."""
    try:
      value = int(self.params.get("LaneChangeMinSpeed"))
    except Exception:
      value = -1
    return LANE_CHANGE_SPEED_MIN if value < 0 else min(value, 200) * CV.KPH_TO_MS

  def _check_desire_state(self, modeldata, carstate, maneuver_type):
    desire_state = modeldata.meta.desireState
    orientation_rate = abs(modeldata.orientationRate.z[5])
    orientation_rate_future = abs(modeldata.orientationRate.z[15])

    self.turn_desire_state = (desire_state[1] + desire_state[2]) > 0.1

    if maneuver_type == "turn" and abs(carstate.steeringAngleDeg) > 80 and orientation_rate_future < orientation_rate:
      self.turn_disable_count = int(10.0 / DT_MDL)
    else:
      self.turn_disable_count = max(0, self.turn_disable_count - 1)

  # ─────────────────────────────────────────────
  # blinkers/ATC (원본 로직 유지, side 계산은 별개)
  # ─────────────────────────────────────────────
  def _update_driver_blinker(self, carstate):
    st = carstate.leftBlinker * 1 + carstate.rightBlinker * 2
    changed = st != self.driver_blinker_state
    self.driver_blinker_state = st

    enabled = st in (BLINKER_LEFT, BLINKER_RIGHT)
    if self.laneChangeNeedTorque < 0:
      enabled = False
    return st, changed, enabled

  def _update_stalk(self, carstate) -> int:
    """Side of a turn-signal lever press since the last update (BLINKER_LEFT/RIGHT), else BLINKER_NONE.

    The lamp-based blinker cannot show a press while the lamp is already flashing (one press flashes
    for ~4 s); the lever counters can, and a counter never misses a press between 20 Hz updates.
    """
    counts = (getattr(carstate, "leftBlinkerStalkCount", None), getattr(carstate, "rightBlinkerStalkCount", None))
    if counts[0] is None or counts[1] is None:
      return BLINKER_NONE
    last, self.stalk_counts = self.stalk_counts, counts
    if last is None:
      return BLINKER_NONE
    if counts[0] != last[0]:
      return BLINKER_LEFT
    if counts[1] != last[1]:
      return BLINKER_RIGHT
    return BLINKER_NONE

  def _drop_web_lane(self, why):
    """End the web request. Waiting in preLaneChange on it, the FSM goes back to off so whatever asks next (the
    driver's lever, say) starts afresh, with its own delay instead of the time this one already waited."""
    if self.web_lane.confirmed and not self.web_change and self.lane_change_state == LaneChangeState.preLaneChange:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.prev_desire_enabled = False
    self.web_lane.drop(why)

  def _web_buttons_on(self):
    """ObdTurnButtons, read every frame while a web request lives (a few seconds): turning it off ends the request at
    once rather than at the next periodic read."""
    try:
      return bool(self.params.get_bool("ObdTurnButtons"))
    except Exception:
      return False

  @staticmethod
  def _against(carstate, side):
    """The driver steers against that side (positive torque is to the left)."""
    return bool(carstate.steeringPressed) and (
      (carstate.steeringTorque < 0 and side == BLINKER_LEFT) or (carstate.steeringTorque > 0 and side == BLINKER_RIGHT))

  @staticmethod
  def _web_line_ok(carstate, stock_sample_fresh, blinker_state):
    """The line to cross is not known to be solid: the car's camera (Traverse stockLaneMarkings, fresh) where it has
    one, else the lane-line type (mod 0 or 5, as LaneLineCheck reads it). The FSM alone does not check lines with
    LaneLineCheck 0. A car that reports no line type (every GM but the Traverse: leftLaneLine/rightLaneLine are never set
    and read 0) changes lanes over any line: the owner's choice on 2026-12-16, when the OBD buttons opened to every GM."""
    i = 0 if blinker_state == BLINKER_LEFT else 1
    codes = stock_lane_codes(carstate)
    if codes is not None:
      if not stock_sample_fresh or not carstate.canValid or getattr(carstate, "canTimeout", False):
        return False
      return codes[i] == 0
    code = carstate.leftLaneLine if i == 0 else carstate.rightLaneLine
    return int(code) % 10 in (0, 5)

  def _update_atc_blinker(self, carrotMan, driver_blinker_state, remote=None, suppress_atc_blinker=False):
    atc_type = carrotMan.atcType
    atc_blinker_state = BLINKER_NONE

    # 유지 카운트는 DesireHelper에서 관리
    if self.carrot_lane_change_count > 0:
      atc_blinker_state = self.carrot_blinker_state
    elif remote in ('laneLeft', 'laneRight'):
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if remote == 'laneLeft' else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif carrotMan.carrotCmdIndex != self.carrot_cmd_index_last and carrotMan.carrotCmd == "LANECHANGE":
      self.carrot_cmd_index_last = carrotMan.carrotCmdIndex
      self.carrot_lane_change_count = int(0.2 / DT_MDL)
      self.carrot_blinker_state = BLINKER_LEFT if carrotMan.carrotArg == "LEFT" else BLINKER_RIGHT
      atc_blinker_state = self.carrot_blinker_state
    elif atc_type in ("turn left", "turn right"):
      if self.atc_active != 2:
        atc_blinker_state = BLINKER_LEFT if atc_type == "turn left" else BLINKER_RIGHT
        self.atc_active = 1
        self.blinker_ignore = False
    elif atc_type in ("fork left", "fork right", "atc left", "atc right"):
      # Nav-driven ATC lane-change blinker only: suppressed while a lane
      # change is not allowed (see update()). Remote/return blinkers above
      # and the turn blinker are never suppressed here.
      if self.atc_active != 2 and not suppress_atc_blinker:
        atc_blinker_state = BLINKER_LEFT if atc_type in ("fork left", "atc left") else BLINKER_RIGHT
        self.atc_active = 1
    else:
      self.atc_active = 0

    # 충돌 시 ATC 무효
    if driver_blinker_state != BLINKER_NONE and atc_blinker_state != BLINKER_NONE and driver_blinker_state != atc_blinker_state:
      atc_blinker_state = BLINKER_NONE
      self.atc_active = 2

    atc_desire_enabled = atc_blinker_state in (BLINKER_LEFT, BLINKER_RIGHT)

    # blinker_ignore
    if driver_blinker_state == BLINKER_NONE:
      self.blinker_ignore = False
    if self.blinker_ignore:
      atc_blinker_state = BLINKER_NONE
      atc_desire_enabled = False

    # 타입 변경 1프레임 무시
    if self.atc_type != atc_type:
      atc_desire_enabled = False
    self.atc_type = atc_type

    return atc_blinker_state, atc_desire_enabled

  # ─────────────────────────────────────────────
  # per-side processing (핵심: 좌/우 모두 매 프레임 계산)
  # ─────────────────────────────────────────────
  def _process_sides(self, carstate, modeldata, radarState, stock_codes=None):
    # geometry (좌/우)
    # left: outer laneLines[0], current laneLines[1], edge[0], cur_prob laneLineProbs[1]
    self.left.update_lane_geometry(
      modeldata.laneLines[0], modeldata.laneLineProbs[0],
      modeldata.laneLines[1],
      modeldata.roadEdges[0],
      cur_prob=modeldata.laneLineProbs[1],
    )
    # right: outer laneLines[3], current laneLines[2], edge[1], cur_prob laneLineProbs[2]
    self.right.update_lane_geometry(
      modeldata.laneLines[3], modeldata.laneLineProbs[3],
      modeldata.laneLines[2],
      modeldata.roadEdges[1],
      cur_prob=modeldata.laneLineProbs[2],
    )

    # Leave the legacy fields untouched for HUD and other vehicle ports.
    left_code, right_code = stock_codes if stock_codes is not None else (carstate.leftLaneLine, carstate.rightLaneLine)
    self.left.update_lane_line_info(left_code)
    self.right.update_lane_line_info(right_code)
    if stock_codes is not None:
      # An OEM marking transition is a classification, not a maneuver request.
      self.left.lane_line_info_edge_detect = self.right.lane_line_info_edge_detect = False

    # BSD 설정
    ignore_bsd = (self.laneChangeBsd < 0)

    # obstacles
    v_ego = carstate.vEgo
    self.left.update_obstacles(v_ego, radarState.leadLeft, carstate.leftBlindspot, ignore_bsd,
                               bsd_hold_sec=2.0, radar_objects=radarState.leadsLeft)
    self.right.update_obstacles(v_ego, radarState.leadRight, carstate.rightBlindspot, ignore_bsd,
                                bsd_hold_sec=2.0, radar_objects=radarState.leadsRight)

    # compute available (include BSD+object)
    if stock_codes is not None:
      left_line_ok, right_line_ok = (left_code == 0, right_code == 0)
    elif self.laneLineCheck >= 1:
      left_line_ok = self.left.lane_line_info_mod in (0, 5)
      right_line_ok = self.right.lane_line_info_mod in (0, 5)
    else:
      # Hyundai lane color: 0 none, 1 white, 2 yellow, 3 blue. Only yellow blocks a lane change.
      left_line_ok = self.left.lane_line_info_raw // 10 != 2
      right_line_ok = self.right.lane_line_info_raw // 10 != 2
    self.left.compute_lane_change_available(lane_line_info_lt_20=left_line_ok, ignore_bsd=ignore_bsd)
    self.right.compute_lane_change_available(lane_line_info_lt_20=right_line_ok, ignore_bsd=ignore_bsd)
    if stock_codes is not None:
      # Keep radar/BSM release handling on a stable dashed marking, but don't
      # generate that trigger when only the marking becomes usable again.
      for side, previous in zip((self.left, self.right), self.previous_stock_lane_codes or UNKNOWN_LANES, strict=True):
        if previous != 0:
          side.lane_change_available_released = False
    self.previous_stock_lane_codes = stock_codes

    self.left.update_triggers()
    self.right.update_triggers()

    # externally readable
    self.lane_change_available_left = self.left.lane_change_available
    self.lane_change_available_right = self.right.lane_change_available
    # Display only (Navdy lane-change icon): what this helper treats as a car on each side, before any LaneChangeBsd
    # ignore, so a car the driver chose to ignore is still shown.
    self.lane_change_obstacle_left = self._side_obstacle(self.left)
    self.lane_change_obstacle_right = self._side_obstacle(self.right)

  @staticmethod
  def _side_obstacle(side: SideState) -> bool:
    return bool(side.bsd_detected_now or side.bsd_hold_counter > 0 or side.side_object_detected)

  @staticmethod
  def _change_line_distance(modeldata, left: bool):
    """Distance from the car centre to the change-side lane line now (m), or None when that line is not seen (the model
    fills line coordinates whatever its confidence)."""
    lines = getattr(modeldata, "laneLines", None)
    probs = getattr(modeldata, "laneLineProbs", None)
    i = 1 if left else 2
    if lines is None or probs is None or len(lines) < 3 or len(probs) < 3 or not len(getattr(lines[i], "y", None) or ()):
      return None
    if probs[i] < BSM_ABORT_START_LINE_PROB:
      return None
    return abs(float(lines[i].y[0]))

  @staticmethod
  def _change_line_signed(modeldata, left: bool):
    """How far the change-side lane line still is toward the change side (m; 0 or less once the car centre reached it),
    whatever its confidence, or None without lines. Model y is to the right: the left line is negative."""
    lines = getattr(modeldata, "laneLines", None)
    i = 1 if left else 2
    if lines is None or len(lines) < 3 or not len(getattr(lines[i], "y", None) or ()):
      return None
    y = float(lines[i].y[0])
    return -y if left else y

  @staticmethod
  def _camera_time(modeldata):
    """modelV2.timestampEof in seconds, or None when not filled in."""
    t = getattr(modeldata, "timestampEof", 0) or 0
    return t * 1e-9 if t > 0 else None

  @staticmethod
  def _oem_blindspot(carstate, left: bool) -> bool:
    """The vehicle's own blind-spot signal, without a camera (ONNX/Xiaoge) detection merged into carState.*Blindspot."""
    if getattr(carstate, "blindspotSplitSourcesValid", False):
      return bool(getattr(carstate, "leftBlindspotOem" if left else "rightBlindspotOem", False))
    return bool(getattr(carstate, "leftBlindspot" if left else "rightBlindspot", False))

  def nudge_start_visible(self, modeldata, left):
    # Require the turn-back window to be available at the start of a proposed change.
    line = self._change_line_signed(modeldata, left)
    return (line is not None and BSM_ABORT_MIN_START_Y <= line <= 3.0 and
            self._change_line_distance(modeldata, left) is not None and
            BSM_ABORT_START_LINE_PROB <= modeldata.laneLineProbs[1 if left else 2] <= 1.)

  def _bsm_abort_start(self, carstate, modeldata) -> None:
    """The first laneChangeStarting frame: whether this change may be turned back, and whether the change side's signal
    was off as it started (a signal already on means the driver pushed the change on against it)."""
    self.bsm_abort_enabled = False
    self.bsm_abort_on_frames = 0
    self.bsm_abort_on_since = None
    self.bsm_abort_crossed = False
    self.bsm_abort_start_t = self._camera_time(modeldata)
    if not (self.laneChangeBsmAbort and self.bsm_abort_supported and self.laneChangeBsd >= 0 and
            self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right)):
      return
    left = self.lane_change_direction == LaneChangeDirection.left
    start_y = self._change_line_distance(modeldata, left)
    line = self._change_line_signed(modeldata, left)
    self.bsm_abort_crossed = line is not None and line <= BSM_ABORT_CROSS_M
    self.bsm_abort_enabled = start_y is None or start_y >= BSM_ABORT_MIN_START_Y
    # armed only by a signal read off on valid CAN
    self.bsm_abort_armed = bool(carstate.canValid) and not self._oem_blindspot(carstate, left)

  def _bsm_abort(self, carstate, modeldata, since_crossing: float) -> bool:
    """LaneChangeBsmAbort: turn a change back when the vehicle's blind-spot signal on the change side comes on before
    the car centre crossed the line, and stays on BSM_ABORT_CONFIRM_S.

    Only for a change it was enabled for at the start (setting on, LaneChangeBsd not -1, a model whose desire history
    modeld can clear, not started near the line), while the setting still allows it and that model still drives, and
    only in the first BSM_ABORT_MAX_S. Only a signal that comes on during the change counts: one on at the start, one
    the driver pushes the wheel on against, or one seen while another model drove, counts only after it has gone off.
    Never once the model saw the crossing or a line put the centre at it, and nothing counts on invalid CAN."""
    if not (self.bsm_abort_enabled and self.laneChangeBsmAbort and self.laneChangeBsd >= 0):
      return False
    if not self.bsm_abort_supported:
      self.bsm_abort_armed = False   # another model drives: its own history, and the run of frames breaks
      self.bsm_abort_on_frames = 0
      return False
    if not carstate.canValid:
      self.bsm_abort_on_frames = 0   # an invalid frame neither confirms nor re-arms
      return False
    left = self.lane_change_direction == LaneChangeDirection.left
    line = self._change_line_signed(modeldata, left)
    if line is not None and line <= BSM_ABORT_CROSS_M:
      self.bsm_abort_crossed = True
    if not self._oem_blindspot(carstate, left):
      self.bsm_abort_armed = True
      self.bsm_abort_on_frames = 0
      return False
    toward = carstate.steeringTorque > 0 if left else carstate.steeringTorque < 0
    if carstate.steeringPressed and toward:
      self.bsm_abort_armed = False   # the driver carries on with the signal on: their call until it goes off
      self.bsm_abort_on_frames = 0
      return False
    if not self.bsm_abort_armed:
      self.bsm_abort_on_frames = 0
      return False
    now = self._camera_time(modeldata)
    elapsed = self.lane_change_timer
    if now is not None and self.bsm_abort_start_t is not None:
      elapsed = max(elapsed, now - self.bsm_abort_start_t)
    if since_crossing >= 0.0 or self.bsm_abort_crossed or elapsed > BSM_ABORT_MAX_S:
      return False   # possibly over the line already: carrying on is the safer side
    if self.bsm_abort_on_frames == 0:
      self.bsm_abort_on_since = now
    self.bsm_abort_on_frames += 1
    if now is not None and self.bsm_abort_on_since is not None:
      span = now - self.bsm_abort_on_since
    else:
      span = (self.bsm_abort_on_frames - 1) * DT_MDL
    return self.bsm_abort_on_frames >= 2 and span >= BSM_ABORT_CONFIRM_S - 1e-6

  def bsm_abort_commit(self) -> None:
    """modeld cleared the model's desire history (bsm_aborted): the model plans back to the lane the car centre is still
    in. End the change as a steering cancel does, and let nothing that way start again until the request is gone
    (bsm_abort_blocks), so a lamp still on never retries on its own. Runs after update(), before modelV2 is filled."""
    side = self.bsm_abort_pending_dir
    self.bsm_abort_blocks[BLINKER_LEFT if side == LaneChangeDirection.left else BLINKER_RIGHT] = 0
    self.bsm_abort_alert_side = side
    self.bsm_abort_alert_frames = round(BSM_ABORT_ALERT_S / DT_MDL)
    self.bsm_abort_alert = side
    self.bsm_abort_enabled = False
    self.queued_lane_change = BLINKER_NONE
    self.next_lane_change = False
    self.lane_change_state = LaneChangeState.off
    self.lane_change_direction = LaneChangeDirection.none
    self.turn_direction = TurnDirection.none
    self.lane_change_timer = 0.0
    self.keep_pulse_timer = 0.0
    self.crossing = LaneCrossing()
    self.blinker_ignore = True
    self.blinker_hold_direction = LaneChangeDirection.none
    self.desire = log.Desire.none
    self.desireLog = "BSM:ABORT"

  def bsm_abort_clear_failed(self) -> None:
    """modeld could not clear the model's desire history: the model carries on with the change, so the change carries
    on here too (as with the setting off) and is never turned back."""
    self.bsm_abort_enabled = False
    self.desireLog = "BSM:ABORT_NOT_CLEARED"

  @staticmethod
  def _atc_side(atc_type: str) -> int:
    if atc_type in ("turn left", "fork left", "atc left"):
      return BLINKER_LEFT
    if atc_type in ("turn right", "fork right", "atc right"):
      return BLINKER_RIGHT
    return BLINKER_NONE

  def _bsm_abort_blocked(self, requested: set) -> set:
    """Sides still blocked after a turn-back: a side unblocks once nothing asked for it for BSM_ABORT_RELEASE_S. Any
    request counts, also one this frame would not act on (an ATC type change, a lamp the setting ignores)."""
    release = int(BSM_ABORT_RELEASE_S / DT_MDL)
    for side, quiet in self.bsm_abort_blocks.items():
      if quiet is None:
        continue
      quiet = 0 if side in requested else quiet + 1
      self.bsm_abort_blocks[side] = None if quiet >= release else quiet
    return {side for side, quiet in self.bsm_abort_blocks.items() if quiet is not None}

  def _get_selected_side(self, blinker_state: int) -> SideState:
    return self.left if blinker_state == BLINKER_LEFT else self.right

  @staticmethod
  def _is_last_lane(side: SideState) -> bool:
    return side.lane_exist_count.counter <= 0 and not side.lane_change_available_geom

  def _model_signal_stop(self, modeldata, carstate, radarState):
    """True when the driving model plans to stop for a signal (red or solid
    yellow light, stop line) ahead, as opposed to stopping behind the lead
    car. Port of CarrotPlanner.check_model_stopping + lead_in_stop_range
    (openpilot/selfdrive/carrot/carrot_functions.py); keep the thresholds in
    sync with that code. Two deliberate differences from the port source:
    the firm-decel suppression is left out (the guard needs the stop intent
    during the whole approach, not only once the car is nearly stopped), and
    a missing or malformed plan returns False, so a bad model frame never
    blocks an overtake. The camera signal pipeline has no yellow class
    (red/green only), so a solid yellow light is covered here through the
    model's stop plan, the same way the car stops at yellow today.
    """
    try:
      x = modeldata.position.x
      y = modeldata.position.y
      v = modeldata.velocity.x
      if len(x) < 32 or len(v) < 1 or len(y) < 1:
        return False
      v_ego_kph = float(carstate.vEgo) * CV.MS_TO_KPH
      v0 = float(v[0])
      model_v = self._signal_v_filter.process(float(v[-1]))
      model_x = float(x[-1])
      y_end = float(y[-1])
    except (AttributeError, TypeError, ValueError, IndexError):
      return False
    lead = getattr(radarState, "leadOne", None)
    lead_ok = bool(lead is not None and getattr(lead, "status", False))
    lead_dist = float(getattr(lead, "dRel", 0.0) or 0.0) if lead_ok else 1000.0
    # Planned stop point (same index CarrotPlanner uses for xStop).
    stop_x = self._signal_stop_x_filter.process(float(x[31]), median=True)
    # The planned stop is for the lead car, not for a signal: the stop point
    # sits within 2 m of the lead. A stopped lead on the open road must
    # still be overtaken; only a stop well before the lead is a signal stop.
    if (lead_ok and lead_dist > 0 and math.isfinite(lead_dist)
            and math.isfinite(stop_x)
            and (lead_dist - stop_x) < OVERTAKE_SIGNAL_STOP_LEAD_GAP_M):
      return False
    # Does the model plan to stop? Same speed bands as check_model_stopping.
    if v_ego_kph < 1.0:
      stop_sign = model_x < 20.0 and model_v < 10.0
    elif v_ego_kph < 82.0:
      stop_sign = (
        model_x < lead_dist - 3.0
        and model_x < np.interp(v0 * CV.MS_TO_KPH, [60.0, 80.0], [120.0, 150.0])
        and ((model_v < 3.0) or (model_v < v0 * 0.7))
        and abs(y_end) < 5.0
      )
    else:
      stop_sign = False
    return bool(stop_sign)

  # ─────────────────────────────────────────────
  # auto overtake
  # ─────────────────────────────────────────────
  def _overtake_suppressed_on_road(self, road_category):
    """True when a per-road-type toggle suppresses the auto overtake on
    the current nav road class (roadCategory): 0 expressway, 1 urban
    expressway, 2 national road. An unknown/missing class (nav off)
    never suppresses — fail-open, the overtake behaves as before."""
    if road_category is None:
      return False
    return {
      0: self.overtake_no_expressway,
      1: self.overtake_no_urban_expressway,
      2: self.overtake_no_national_road,
    }.get(road_category, False)

  def _update_auto_overtake(self, carstate, modeldata, radarState, lateral_active, signal_stop=False, road_category=None):
    """Automatic left-lane overtake.

    Trigger: engaged, ego speed >= OVERTAKE_MIN_SPEED_KPH, a lead car is
    present and at least OVERTAKE_SPEED_DIFF_KPH slower than the cruise set
    speed, the left lane change is available (this already encodes the
    solid-line check via LaneLineCheck and the left-side obstacle/BSD check),
    and no car is within OVERTAKE_LEFT_BOX_M ahead or behind in the left
    lane (model box). A model-planned signal stop (red or solid yellow light,
    stop line) blocks the trigger: a stopped car at a signal is never
    overtaken, while a stopped car on the open road still is. A road class
    whose AutoOvertakeNo* toggle is on also blocks the trigger (default: only
    the national road, 국도, roadCategory 2 — the user does not want auto
    overtakes there; expressway and urban expressway are allowed unless
    their toggles are turned on). On trigger, announce with the existing
    lane-change notification (left blinker) for
    OVERTAKE_ANNOUNCE_S, then arm the normal auto-lane-change path so the
    FSM starts the change. Any loss of the trigger condition, a solid line
    appearing, the left lane becoming blocked, or driver intervention
    cancels the overtake before the lane change starts. After arming, the
    state is "armed" (not "off") until the lane change actually starts, so
    a still-slow lead cannot immediately re-trigger a new announcement; if
    the lane change has not started within OVERTAKE_ARMED_TIMEOUT_S the
    arming is withdrawn.
    """
    # Auto overtake off (AutoOvertake setting): never trigger, and drop any
    # announcement/arming already in progress.
    if not self.auto_overtake_enabled:
      if self._overtake_state != "off":
        self._overtake_state = "off"
        self._overtake_timer = 0.0
        self.carrot_lane_change_count = 0
      return
    # Cancel whenever we are not in a state to overtake.
    lane_change_busy = self.lane_change_state not in (LaneChangeState.off, LaneChangeState.preLaneChange)
    driver_blinker = carstate.leftBlinker or carstate.rightBlinker
    if (not lateral_active) or lane_change_busy or driver_blinker:
      # If the FSM just took over the overtake's own left lane change, arm
      # the return monitor (and latch the overtaken lead for the pass
      # estimate). A driver's own change (physical blinker on) never arms it.
      if lane_change_busy and lateral_active and not driver_blinker:
        self._overtake_latch_return_start()
      self._overtake_state = "off"
      self._overtake_timer = 0.0
      return

    # Lead speed (km/h) vs cruise set speed (km/h).
    lead = getattr(radarState, "leadOne", None)
    lead_ok = bool(lead is not None and getattr(lead, "status", False))
    v_cruise_kph = float(getattr(carstate, "vCruise", 0.0) or 0.0)
    v_ego_kph = float(carstate.vEgo) * CV.MS_TO_KPH
    if lead_ok:
      lead_kph = float(getattr(lead, "vLead", 0.0) or 0.0) * CV.MS_TO_KPH
      lead_dist = float(getattr(lead, "dRel", 0.0) or 0.0)
    else:
      lead_kph = 0.0
      lead_dist = 0.0
    # Far enough behind the lead to start: see OVERTAKE_MIN_LEAD_* above.
    closing_ms = max(0.0, (v_ego_kph - lead_kph) * CV.KPH_TO_MS)
    min_lead_dist = max(OVERTAKE_MIN_LEAD_DIST_M,
                        v_ego_kph * CV.KPH_TO_MS * OVERTAKE_MIN_LEAD_HEADWAY_S,
                        closing_ms * OVERTAKE_MIN_LEAD_TTC_S)

    trigger = (
      lead_ok and
      not signal_stop and
      not self._overtake_suppressed_on_road(road_category) and
      v_ego_kph >= OVERTAKE_MIN_SPEED_KPH and
      v_cruise_kph > 0.0 and
      (v_cruise_kph - lead_kph) >= OVERTAKE_SPEED_DIFF_KPH and
      min_lead_dist <= lead_dist <= OVERTAKE_MAX_LEAD_DIST_M and
      # Left lane change available: solid centre line blocks this (via
      # LaneLineCheck) and so does a blocked/occupied left lane.
      self.left.lane_change_available and
      # No car within 10 m ahead or behind in the left lane (model box).
      not self._adjacent_box_occupied(modeldata, left=True, box_m=OVERTAKE_LEFT_BOX_M)
    )

    if self._overtake_state == "off":
      # No new overtake while a return is being watched/announced/armed, or
      # during the cooldown after a return: otherwise the car would
      # immediately re-overtake the same slow lead it just returned behind.
      if trigger and self._return_state == "off" and self._return_cooldown_timer <= 0.0:
        self._overtake_state = "announcing"
        self._overtake_timer = 0.0
        # Latch the overtaken car's gap and speed for the return's pass guard.
        self._overtake_pass_gap0 = lead_dist
        self._overtake_lead_v = lead_kph * CV.KPH_TO_MS
        # Announce with the existing lane-change notification: left blinker.
        # Refresh the count every frame while announcing so it stays on.
        self.carrot_blinker_state = BLINKER_LEFT
        self.carrot_lane_change_count = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 2
    elif self._overtake_state == "announcing":
      if not trigger:
        # Condition lost (lead sped up, solid line appeared, left blocked,
        # or speed dropped): cancel before any lane change starts.
        self._overtake_state = "off"
        self._overtake_timer = 0.0
        self.carrot_lane_change_count = 0
        return
      # Keep the left blinker (the existing notification) on.
      self.carrot_blinker_state = BLINKER_LEFT
      self.carrot_lane_change_count = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 2
      self._overtake_timer += DT_MDL
      if self._overtake_timer >= OVERTAKE_ANNOUNCE_S:
        # Arm the normal auto-lane-change path; its trigger and the
        # lane_change_available gate (solid line + obstacles) still apply,
        # so a line that turned solid in the meantime still blocks the start.
        # Stay in "armed" (not "off") until the FSM actually starts the
        # lane change, so the still-slow lead cannot re-trigger a fresh
        # announcement in the next frame.
        self.auto_lane_change_enable = True
        self._overtake_state = "armed"
        self._overtake_timer = 0.0
        self._desire_log_event("OVERTAKE:announced->armed left")
    elif self._overtake_state == "armed":
      if lane_change_busy:
        # The FSM has taken over the lane change.
        self._overtake_state = "off"
        self._overtake_timer = 0.0
        return
      if not trigger:
        # Condition lost before the lane change started: withdraw the arming.
        self.auto_lane_change_enable = False
        self._overtake_state = "off"
        self._overtake_timer = 0.0
        self.carrot_lane_change_count = 0
        return
      # Keep the left blinker on while waiting for the lane change to start.
      self.carrot_blinker_state = BLINKER_LEFT
      self.carrot_lane_change_count = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 2
      self._overtake_timer += DT_MDL
      if self._overtake_timer >= OVERTAKE_ARMED_TIMEOUT_S:
        # The lane change never started (e.g. the target lane was never
        # detected): give up instead of announcing forever.
        self.auto_lane_change_enable = False
        self._overtake_state = "off"
        self._overtake_timer = 0.0
        self.carrot_lane_change_count = 0

  # ─────────────────────────────────────────────
  # auto overtake return
  # ─────────────────────────────────────────────
  def _overtake_latch_return_start(self):
    """Arm the return monitor when the FSM takes over the overtake's own left lane change.

    Called from _update_auto_overtake when the overtake is dropped because
    the FSM started a lane change. Only arms when that change is the
    overtake's own left change (direction left + the overtake's left
    announcement still on the notification). A driver's own change (physical
    blinker on) never reaches here, and an ATC navigation change is excluded
    so a return is never armed behind a route maneuver.
    """
    if self._overtake_state not in ("announcing", "armed"):
      return
    if self.lane_change_direction != LaneChangeDirection.left:
      return
    if self.carrot_blinker_state != BLINKER_LEFT:
      return
    # An ATC lane-change request owns this change, not the overtake: never
    # arm a return behind a navigation maneuver.
    if self.atc_type in ("fork left", "fork right", "atc left", "atc right"):
      return
    self._return_pending = True
    self._return_change_started = True
    self._return_left_lane_timer = 0.0
    self._desire_log_event("OVERTAKE_RETURN:armed")

  def _overtake_return_handover(self):
    """The FSM took over the return's right lane change: hand over and start
    the re-overtake cooldown so the car does not immediately re-overtake the
    same slow lead it just returned behind."""
    self._return_state = "off"
    self._return_timer = 0.0
    self._return_pending = False
    self._return_change_started = False
    self._return_cooldown_timer = OVERTAKE_RETURN_COOLDOWN_S
    self._desire_log_event("OVERTAKE_RETURN:started")

  def _overtake_return_reset(self):
    """Drop the return state machine (no return for this overtake)."""
    was_announcing = self._return_state in ("announcing_right", "armed_right")
    self._return_state = "off"
    self._return_timer = 0.0
    self._return_pending = False
    self._return_change_started = False
    self._return_left_lane_timer = 0.0
    if was_announcing and self.carrot_blinker_state == BLINKER_RIGHT:
      # The right-blinker notification was ours: take it down.
      self.carrot_lane_change_count = 0

  @staticmethod
  def _adjacent_lane_edges(modeldata, left: bool):
    """Near and far edge of the adjacent lane at the ego position, as distances (m) toward that side.

    Model y is to the right (laneLines[1], the left line, is negative), for the lane lines and leadsV3 alike. This
    used to read it as + to the left, so each side's check looked at the other side (fixed 2026-12-27).
    """
    lines = getattr(modeldata, "laneLines", None) or ()
    if len(lines) >= 4:
      try:
        near, far = (-float(lines[1].y[0]), -float(lines[0].y[0])) if left else (float(lines[2].y[0]), float(lines[3].y[0]))
        if 0.0 < near < far:
          return near, far
      except (TypeError, ValueError, IndexError, AttributeError):
        pass
    # Fallback when the lane lines are missing: one lane width to the side.
    return 1.6, 5.6

  def _adjacent_box_occupied(self, modeldata, left: bool, box_m: float) -> bool:
    """True if the model sees a car in the adjacent lane within box_m ahead
    or behind (model x, +forward).

    Same observation as the cluster's model BSD zone (cluster_route_replay
    _update_model_bsd_zone), but a live decision here rather than a display.
    The model only sees forward in practice, so the rear half of the box is
    covered as far as the model reports it (x < 0); the BSD hooks cover the
    rear once a feed exists.
    """
    leads = getattr(modeldata, "leadsV3", None) or ()
    near, far = self._adjacent_lane_edges(modeldata, left)
    for lead in leads:
      try:
        prob = float(getattr(lead, "prob", 0.0) or 0.0)
        xs = getattr(lead, "x", None)
        ys = getattr(lead, "y", None)
        if not xs or not ys:
          continue
        x = float(xs[0])
        y = float(ys[0])
      except (TypeError, ValueError, IndexError, AttributeError):
        continue
      if prob < OVERTAKE_RETURN_BOX_MIN_PROB:
        continue
      if not -box_m < x < box_m:
        continue
      if near - 0.5 <= (-y if left else y) <= far + 0.5:
        return True
    return False

  def _return_right_ahead_slow(self, modeldata, carstate) -> bool:
    """True if a slower car is ahead in the right lane within
    OVERTAKE_RETURN_AHEAD_SLOW_MAX_M: returning would put us behind it and
    force another overtake right away, so stay left instead. A lead with no
    speed reported counts as slow (conservative).
    """
    leads = getattr(modeldata, "leadsV3", None) or ()
    near, far = self._adjacent_lane_edges(modeldata, left=False)
    v_ego = float(carstate.vEgo)
    for lead in leads:
      try:
        prob = float(getattr(lead, "prob", 0.0) or 0.0)
        xs = getattr(lead, "x", None)
        ys = getattr(lead, "y", None)
        vs = getattr(lead, "v", None)
        if not xs or not ys:
          continue
        x = float(xs[0])
        y = float(ys[0])
        v_lead = float(vs[0]) if vs else None
      except (TypeError, ValueError, IndexError, AttributeError):
        continue
      if prob < OVERTAKE_RETURN_BOX_MIN_PROB:
        continue
      if not 0.2 < x < OVERTAKE_RETURN_AHEAD_SLOW_MAX_M:
        continue
      if not near - 0.5 <= y <= far + 0.5:
        continue
      if v_lead is None or v_lead < v_ego - OVERTAKE_RETURN_AHEAD_SLOW_MARGIN_MS:
        return True
    return False

  def _return_right_rear_clear(self, carstate):
    """Rear-side (blind-spot) check for the return. All three inputs must be clear.

    Today on this car they are always clear (no stock BSM 0x142 on the
    high-speed bus, no radar side leads), so they only bite when the
    model/radar sees something on the right — but the check is live: when
    the low-speed CAN sniffer feeds 0x142 into carstate.rightBlindspot, the
    same code starts working with no change here. carstate is the single
    funnel (opendbc/car/gm/carstate.py reads BCMBlindSpotMonitor into
    left/rightBlindspot; SideState folds the same bit into
    bsd_hold_counter / side_object_detected via _process_sides). The raw
    carstate bit is checked directly, even when LaneChangeBsd is set to
    ignore BSD for manual lane changes: the return is a new automatic
    maneuver, so it stays conservative.
    """
    return (not bool(getattr(carstate, "rightBlindspot", False)) and
            self.right.bsd_hold_counter == 0 and
            not self.right.side_object_detected)

  def _return_pass_confirmed(self, carstate, modeldata):
    """The return is ready when all three hold.

    WAIT. At least OVERTAKE_RETURN_WAIT_S spent in the left lane.
    BOX. No car within OVERTAKE_RETURN_BOX_M ahead or behind in the
    right lane (model box) and the rear-side BSD check is clear.
    AHEAD. No slower car ahead in the right lane that we would
    immediately have to overtake again.
    All three must hold; any doubt keeps the car in the left lane.
    """
    wait_ok = self._return_left_lane_timer >= OVERTAKE_RETURN_WAIT_S
    box_ok = (not self._adjacent_box_occupied(modeldata, left=False, box_m=OVERTAKE_RETURN_BOX_M)
              and self._return_right_rear_clear(carstate))
    ahead_ok = not self._return_right_ahead_slow(modeldata, carstate)
    # PASS (draft): ego must have pulled ahead of the overtaken car by the
    # entry gap + two car lengths + buffer, so the return never starts while
    # still alongside a car the model/radar did not report.
    pass_ok = self._overtake_rel_adv >= self._overtake_pass_gap0 + OVERTAKE_PASS_MARGIN_M
    return wait_ok and box_ok and ahead_ok and pass_ok

  def _update_overtake_return(self, carstate, modeldata, radarState, lateral_active, carrotMan):
    """Return to the original (right) lane after an automatic overtake.

    States: "off" -> "overtaking" (left lane, waiting OVERTAKE_RETURN_WAIT_S
    and watching the right lane) -> "announcing_right" (right blinker, 5 s)
    -> "armed_right" (auto-lane-change path armed, up to 3 s) -> "off" once
    the FSM starts the right lane change. The right lane change itself runs
    through the existing FSM gates — no bypass.

    Same AutoOvertake toggle as the overtake; no separate setting. One
    return per overtake; after a return the overtake is paused for
    OVERTAKE_RETURN_COOLDOWN_S. Called unconditionally from update() so it
    can cancel itself (trailer, disengage, AutoOvertake off) instead of
    freezing.
    """
    # Cooldown after a return always ticks down.
    if self._return_cooldown_timer > 0.0:
      self._return_cooldown_timer = max(0.0, self._return_cooldown_timer - DT_MDL)

    # The return is part of the overtake: same AutoOvertake toggle, no
    # separate setting. Off cancels any return in progress.
    if not self.auto_overtake_enabled:
      if self._return_state != "off" or self._return_pending:
        self._overtake_return_reset()
      return

    # Left-lane time (WAIT).
    if self._return_state in ("overtaking", "announcing_right", "armed_right"):
      self._return_left_lane_timer += DT_MDL
      # Sensor-independent 'fully passed' accumulator: integrate how far ego
      # has pulled ahead of the (assumed steady) overtaken car.
      self._overtake_rel_adv += max(0.0, float(carstate.vEgo) - self._overtake_lead_v) * DT_MDL

    if self._return_state == "off":
      if self._return_pending:
        if self.lane_change_state == LaneChangeState.off:
          # The change ended without a detected crossing (no lane lines, or
          # it was cancelled): drop the pending return.
          self._overtake_return_reset()
        elif self.lane_change_state in (LaneChangeState.laneChangeStarting,
                                        LaneChangeState.laneChangeFinishing) and \
            self.lane_change_direction == LaneChangeDirection.left and \
            self.crossing.since >= 0.0:
          # Centre crossed into the left lane: start watching the pass.
          self._return_pending = False
          self._return_state = "overtaking"
          self._return_timer = 0.0
          self._return_left_lane_timer = 0.0
          self._overtake_rel_adv = 0.0
          self._desire_log_event("OVERTAKE_RETURN:overtaking")
      return

    # --- active states: common cancels --------------------------------------
    lane_change_busy = self.lane_change_state in (LaneChangeState.laneChangeStarting,
                                                  LaneChangeState.laneChangeFinishing)
    driver_blinker = bool(carstate.leftBlinker or carstate.rightBlinker)
    # Steering against the return (right): torque > 0 is leftward.
    driver_oppose = bool(carstate.steeringPressed and carstate.steeringTorque > 0)
    atc_live = getattr(carrotMan, "atcType", "") not in ("", "none", "none prepare", "straight", "straight prepare")
    if (not lateral_active) or driver_blinker or driver_oppose or atc_live or \
        carstate.vEgo < LANE_CHANGE_SPEED_MIN or carstate.trailerConnected:
      self._overtake_return_reset()
      return

    # The FSM took over the return's own right lane change (it holds the
    # start back until the announcement is over). Hand over (do not cancel:
    # cancelling here would skip the re-overtake cooldown and the car would
    # immediately re-overtake the same slow lead).
    if self._return_state in ("announcing_right", "armed_right") and lane_change_busy and \
        self.lane_change_direction == LaneChangeDirection.right:
      self._overtake_return_handover()
      return

    # A new lane change that is not the entry change (and not the return's own
    # change, handled above) cancels the return.
    if self._return_state in ("overtaking", "announcing_right"):
      if lane_change_busy and not self._return_change_started:
        self._overtake_return_reset()
        return
      if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self._return_change_started = False

    if self._return_state == "overtaking":
      # Give up if the return cannot be confirmed within the timeout: stay left.
      if self._return_left_lane_timer >= OVERTAKE_RETURN_TIMEOUT_S:
        self._overtake_return_reset()
        return
      if self._return_pass_confirmed(carstate, modeldata):
        # 7 s waited and the right lane is clear: announce the return.
        self._return_state = "announcing_right"
        self._return_timer = 0.0
        self.carrot_blinker_state = BLINKER_RIGHT
        self.carrot_lane_change_count = int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 2
        self._desire_log_event("OVERTAKE_RETURN:passed->announcing_right")
      return

    if self._return_state == "announcing_right":
      # Right lane must stay available (solid line / obstacle / BSD blocks).
      if not self.right.lane_change_available or not self._return_right_rear_clear(carstate):
        self._overtake_return_reset()
        return
      if not self._return_pass_confirmed(carstate, modeldata):
        # Conditions broke while announcing (e.g. a car entered the right
        # lane): back to watching instead of announcing.
        self._return_state = "overtaking"
        self._return_timer = 0.0
        self.carrot_lane_change_count = 0
        return
      self.carrot_blinker_state = BLINKER_RIGHT
      self.carrot_lane_change_count = int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 2
      self._return_timer += DT_MDL
      if self._return_timer >= OVERTAKE_RETURN_ANNOUNCE_S:
        self.auto_lane_change_enable = True
        self._return_state = "armed_right"
        self._return_timer = 0.0
        self._desire_log_event("OVERTAKE_RETURN:announcing_right->armed_right")
      return

    if self._return_state == "armed_right":
      if not self.right.lane_change_available or not self._return_right_rear_clear(carstate):
        self.auto_lane_change_enable = False
        self._overtake_return_reset()
        return
      if not self._return_pass_confirmed(carstate, modeldata):
        self.auto_lane_change_enable = False
        self._return_state = "overtaking"
        self._return_timer = 0.0
        self.carrot_lane_change_count = 0
        return
      self.carrot_blinker_state = BLINKER_RIGHT
      self.carrot_lane_change_count = int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 2
      self._return_timer += DT_MDL
      if self._return_timer >= OVERTAKE_RETURN_ARMED_TIMEOUT_S:
        self.auto_lane_change_enable = False
        self._overtake_return_reset()
      return

  # ─ ATC auto lane-change retry control ─────────────────────────────
  @property
  def atc_lane_change_allowed(self):
    """One flag for the start gate and the ATC blinker: an ATC lane change
    may start (and its blinker may show) only while no retry block
    (cooldown / cap / driver cancel) and no give-up latch is active.
    Kill switch (AtcRetryDisabled): always allowed, i.e. the pre-retry-
    control behaviour — no block, no suppression."""
    if self._atc_retry_disabled:
      return True
    return not self._atc_retry_blocked() and not self.atc_abandoned

  def _atc_retry_blocked(self):
    """True while an ATC auto lane change must not start: cooldown running,
    retry cap reached, or the driver cancelled for this guidance. Driver
    blinker changes never go through this gate.
    atc_retry_count counts failures: the first attempt + ATC_RETRY_MAX
    retries = ATC_RETRY_MAX + 1 attempts, so the block engages only once
    failures exceed the retry cap."""
    return (self.atc_cooldown_timer > 0.0 or
            self.atc_retry_count > ATC_RETRY_MAX or
            self.atc_no_retry_guidance)

  def _register_atc_failure(self, reason):
    """One counted failure: +1 retry, 5 s cooldown, reason kept for the
    logging step (desireLog). Called once per failure episode, never per
    frame — the call sites are transition-based. Kill switch
    (AtcRetryDisabled): no count, no cooldown — the timeout is only
    logged, as before the retry control existed. The attempt flag is
    still cleared: without it a later driver change would log a fake
    ATC_END OK when it completes."""
    self._atc_attempt_active = False
    if self._atc_retry_disabled:
      return
    self.atc_retry_count += 1
    self.atc_cooldown_timer = ATC_RETRY_COOLDOWN_S
    self.atc_failure_reason = reason

  def _atc_retry_reset_guidance(self):
    """New/ended guidance: fresh retry budget. The cooldown timer keeps
    running (it is wall-clock, not per-guidance)."""
    self.atc_retry_count = 0
    self.atc_no_retry_guidance = False
    self.atc_failure_reason = ""
    self.atc_abandoned = False
    self.atc_remaining_s = -1.0
    self._atc_attempt_active = False
    self._atc_off_duration = 0.0
    self._atc_pre_active = False
    self._atc_pre_entry_rem = -1.0
    self._atc_pre_wait_s = 0.0
    self._atc_clear_side = ""
    self._atc_clear_timer = 0.0

  def _desire_log_event(self, msg):
    """Append one event to the recent-events queue (max 5, 5 s expiry).
    Each event gets a monotonic sequence number (#n). Called once, on
    the transition — never per frame. ATC, overtake, return and trailer
    events all share this queue, so several events in one frame are all
    preserved instead of the last one overwriting the rest."""
    self._evt_seq += 1
    self._evt_queue.append((self._evt_seq, msg, self._evt_clock_s))
    self._evt_queue = self._evt_queue[-ATC_EVT_KEEP:]

  # ─ ATC safety interlocks (4번) ────────────────────────────────────
  @staticmethod
  def _atc_curve_blocked(modeldata, v_ego):
    """True when the near road curves too sharply for an ATC lane change.

    Curvature is the model yaw rate / model speed (same as
    curve_speed.py), over the first ATC_CURVE_WINDOW_N path nodes
    (~1 s — the current road; the turn itself is 10 s away at the
    trigger, so it does not enter the window). The implied lateral
    accel at the car's speed must stay under ATC_MAX_CURVE_LAT_ACCEL.
    Missing/invalid model data does not block: a bad model frame must
    not disable ATC (same fail-open rule as _model_signal_stop)."""
    try:
      yaw_rate = modeldata.orientationRate.z
      velocity = modeldata.velocity.x
      if len(yaw_rate) < ATC_CURVE_WINDOW_N or len(velocity) < ATC_CURVE_WINDOW_N:
        return False
      max_curve = 0.0
      for i in range(ATC_CURVE_WINDOW_N):
        v = float(velocity[i])
        if v >= 3.0:  # same minimum model speed as curve_speed.py
          max_curve = max(max_curve, abs(float(yaw_rate[i])) / v)
    except (AttributeError, TypeError, ValueError, IndexError):
      return False
    return v_ego * v_ego * max_curve > ATC_MAX_CURVE_LAT_ACCEL

  @staticmethod
  def _atc_lead_blocked(radarState, v_ego):
    """True when the lead car is too close for an ATC lane change: within
    the absolute gap floor, or closing fast enough that the
    time-to-collision is under ATC_MIN_LEAD_TTC_S. No valid lead (or no
    radar data) does not block — fail-open, as with the curve check."""
    lead = getattr(radarState, "leadOne", None)
    if lead is None or not getattr(lead, "status", False):
      return False
    try:
      d_rel = float(getattr(lead, "dRel", 0.0) or 0.0)
      v_lead = float(getattr(lead, "vLead", 0.0) or 0.0)
    except (TypeError, ValueError):
      return False
    if not math.isfinite(d_rel) or not math.isfinite(v_lead):
      return False
    if d_rel < ATC_MIN_LEAD_DIST_M:
      return True
    v_rel = v_ego - v_lead  # closing speed; <= 0 means the lead pulls away
    return v_rel > 0.0 and d_rel / v_rel < ATC_MIN_LEAD_TTC_S

  def _update_merge_assist(self, carstate, modeldata, carrotMan, lateral_active, atc_safety_ok, road_category):
    """Feed MergeAssist; True while it wants the left change to start."""
    left, right = self.left, self.right
    enabled = self.merge_assist_enabled and self.laneChangeNeedTorque >= 0 and not carstate.trailerConnected
    waiting = self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange)
    if not waiting and self.lane_change_direction == LaneChangeDirection.left:
      self.merge_assist.finish()   # moved left already, whoever asked
    clear = bool(
      enabled and waiting and lateral_active and carstate.canValid and atc_safety_ok and
      # nothing else asks for a change or a turn
      not self._atc_side(carrotMan.atcType) and self.turn_direction == TurnDirection.none and
      self._overtake_state == "off" and self._return_state == "off" and not self.web_lane.active and
      (self.carrot_lane_change_count == 0 or self.merge_assist.requesting) and
      # rightmost lane, with a real lane on the left
      right.lane_exist_count.counter <= 0 and right.dist_to_edge < 4.0 and
      left.lane_exist_count.counter > 0 and left.lane_available and
      # not over a line reported solid, nothing seen beside us (whatever LaneChangeBsd ignores)
      left.lane_change_available and left.lane_line_info_mod in (0, 5) and
      not left.side_object_detected and left.bsd_hold_counter == 0 and not carstate.leftBlindspot and
      not self._adjacent_box_occupied(modeldata, left=True, box_m=OVERTAKE_LEFT_BOX_M)
    )
    self.merge_assist.update(
      enabled=enabled,
      v_ego=carstate.vEgo, category=road_category,
      turn_info=getattr(carrotMan, "xTurnInfo", -1), turn_dist=getattr(carrotMan, "xDistToTurn", 0),
      driver_cancel=(self.merge_assist.active and
                     bool(carstate.leftBlinker or carstate.rightBlinker or self._against(carstate, BLINKER_LEFT))),
      clear=clear, start_delay=self.laneChangeDelay,
    )
    return self.merge_assist.requesting

  # ─────────────────────────────────────────────
  # main update
  # ─────────────────────────────────────────────
  def update(self, carstate, modeldata, lateral_active, lane_change_prob, carrotMan, radarState, *, stock_sample_fresh=False,
             road_category=None):
    self.frame += 1
    self._update_params_periodic()

    # counts
    self.carrot_lane_change_count = max(0, self.carrot_lane_change_count - 1)
    self.lane_change_delay = max(0.0, self.lane_change_delay - DT_MDL)
    # ATC retry cooldown ticks down like the overtake-return cooldown.
    if self.atc_cooldown_timer > 0.0:
      self.atc_cooldown_timer = max(0.0, self.atc_cooldown_timer - DT_MDL)
    self._evt_clock_s += DT_MDL  # event expiry clock (5 s TTL)

    v_ego = carstate.vEgo
    below_lane_change_speed = v_ego < self.laneChangeMinSpeed
    trailer_maneuver_blocked = carstate.trailerConnected

    # ATC safety interlocks (4번): sharp curve or close lead blocks an
    # ATC start (and aborts one in progress, before crossing — see the
    # FSM abort branch). The low-speed minimum is already enforced by
    # the FSM (below_lane_change_speed), so it is not duplicated here.
    # A bad model/radar frame does not block (fail-open in the helpers).
    atc_safety_ok = (not self._atc_curve_blocked(modeldata, v_ego)
                     and not self._atc_lead_blocked(radarState, v_ego))

    prev_lane_change_state = self.lane_change_state
    lever_decided_turn = False
    self.bsm_aborted = False

    # per-side compute (좌/우 모두)
    stock_codes = stock_lane_codes(carstate) if self.laneLineCheck >= 1 else None
    if stock_codes is not None and (not stock_sample_fresh or not carstate.canValid or getattr(carstate, "canTimeout", False)):
      stock_codes = UNKNOWN_LANES
    self._process_sides(carstate, modeldata, radarState, stock_codes=stock_codes)
    if trailer_maneuver_blocked:
      self.left.lane_change_available = False
      self.right.lane_change_available = False
      self.lane_change_available_left = False
      self.lane_change_available_right = False
      self.auto_lane_change_enable = False
      self.next_lane_change = False
      # Edge-triggered: once per block, not once per frame. The event
      # queue would flood at 20 Hz and push ATC events out.
      if not self._trailer_blocked_prev:
        self._desire_log_event("TRAILER:MANEUVER_BLOCKED")
      self._trailer_blocked_prev = True
    else:
      self._trailer_blocked_prev = False

    # auto overtake (left-lane overtake when the lead is much slower than the
    # cruise set speed). Runs after _process_sides so the left lane's solid-line
    # and obstacle state is known, and before the blinker update so the
    # announcement (left blinker) is picked up in this same frame. A
    # model-planned signal stop (red / solid yellow light, stop line) blocks
    # the overtake; a stopped lead on the open road still triggers it.
    if self._update_merge_assist(carstate, modeldata, carrotMan, lateral_active, atc_safety_ok, road_category):
      # Announced and still clear: to the FSM like a remote request, renewed only while all conditions hold.
      self.carrot_blinker_state = BLINKER_LEFT
      self.carrot_lane_change_count = 1
    if not trailer_maneuver_blocked and not self.merge_assist.active:
      signal_stop = self._model_signal_stop(modeldata, carstate, radarState)
      self._update_auto_overtake(carstate, modeldata, radarState, lateral_active, signal_stop=signal_stop,
                                 road_category=road_category)
    # The return is called unconditionally: it must cancel itself when the
    # trailer connects (or lateral control drops) instead of freezing.
    self._update_overtake_return(carstate, modeldata, radarState, lateral_active, carrotMan)


    # desire state from model
    self._check_desire_state(modeldata, carstate, self.maneuver_type)

    # blinkers
    driver_st, driver_changed, driver_enabled = self._update_driver_blinker(carstate)
    stalk_press = self._update_stalk(carstate)
    lever = getattr(carstate, "blinkerLever", 0)
    forced_turn = self.lever_forced_turn.update(lever, getattr(carstate, "blinkerLamp", 0))
    if self.lever_wait.update(self.laneChangeLeverWait, stalk_press, lever, driver_st, self.lane_change_state,
                              self.laneChangeDelay):
      driver_enabled = driver_changed = False  # one-touch request timed out: ignore the lamp until it goes dark
    remote_allowed = lateral_active and carstate.canValid and not below_lane_change_speed and not trailer_maneuver_blocked
    remote = self.bluetooth_commands.read(allowed=remote_allowed)
    prev_atc_type = self.atc_type
    # ATC blinker suppression: while a lane change is not allowed, the
    # nav-driven ATC blinker stays off so the car shows no intent it will
    # not act on. The safety gate (4번: sharp curve / close lead)
    # suppresses it the same way: a blocked ATC start must not keep
    # flashing. Uses the previous frame's latch (the latch updates below,
    # after the blinker call); a 1-frame lag is invisible on the lamp.
    # The safety value is this frame's (no latch), so the lamp follows
    # the road immediately. Never suppresses a change already in
    # Starting/Finishing, never while the driver is pressing the wheel
    # toward the target lane (a torque confirmation must still be able
    # to start a change — the torque path is never gated), and never
    # while the driver has the lever on: the driver's own start goes
    # through start_gate via atc_driver_confirm, so suppressing the ATC
    # blinker there would block a driver change.
    # The torque check is directional — the same direction the FSM
    # requires to start (left change: torque > 0, right change:
    # torque < 0). Opposite torque is a cancel: it must not lift the
    # suppression, or the lamp would flash every time the driver presses
    # the wheel against the request.
    atc_target_side = (
      BLINKER_LEFT if carrotMan.atcType in ("fork left", "atc left")
      else BLINKER_RIGHT if carrotMan.atcType in ("fork right", "atc right")
      else BLINKER_NONE
    )
    torque_confirms = carstate.steeringPressed and (
      (carstate.steeringTorque > 0 and atc_target_side == BLINKER_LEFT) or
      (carstate.steeringTorque < 0 and atc_target_side == BLINKER_RIGHT)
    )
    suppress_atc_blinker = (
      (not self.atc_lane_change_allowed or not atc_safety_ok) and
      self.lane_change_state not in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) and
      not torque_confirms and
      not driver_enabled
    )
    atc_st, atc_enabled = self._update_atc_blinker(carrotMan, driver_st, remote, suppress_atc_blinker)

    # ATC retry budget binds to one guidance: reset when the request ends
    # (fork/atc -> turn/none/straight) or a new guidance appears
    # (xDistToTurn jumps up — within one guidance the distance only
    # shrinks). The cooldown timer keeps running. xDistToTurn is read
    # defensively: unit-test doubles carry only atcType (real carrotMan
    # always has the field, default 0).
    x_dist_to_turn = getattr(carrotMan, "xDistToTurn", 0)
    request_ended = prev_atc_type in ATC_REQUEST_TYPES and self.atc_type not in ATC_REQUEST_TYPES
    new_guidance = x_dist_to_turn - self._atc_prev_x_dist_to_turn > ATC_NEW_GUIDANCE_DIST_JUMP_M
    # A direction flip (left <-> right) is a different maneuver even when
    # the distance does not jump: "fork left" -> "atc left" keeps the
    # direction and does not reset.
    prev_dir = "left" if prev_atc_type in ("fork left", "atc left") else "right" if prev_atc_type in ("fork right", "atc right") else ""
    new_dir = "left" if self.atc_type in ("fork left", "atc left") else "right" if self.atc_type in ("fork right", "atc right") else ""
    direction_changed = prev_dir != "" and new_dir != "" and prev_dir != new_dir
    if request_ended or new_guidance or direction_changed:
      kinds = "+".join(
        name for name, fired in (
          ("request_ended", request_ended),
          ("new_guidance", new_guidance),
          ("direction_changed", direction_changed),
        ) if fired
      )
      # The wait ends with the guidance: log the PRE_EXIT (entry remaining
      # time + wait — the #1 trigger tuning data) before the reset clears
      # the wait state. The bookkeeping at the end of the frame cannot
      # see it: the reset already set _atc_pre_active False.
      if self._atc_pre_active:
        self._desire_log_event(
          f"ATC_PRE_EXIT {kinds} REM_ENTRY={self._atc_pre_entry_rem:.0f} WAIT={self._atc_pre_wait_s:.1f}"
        )
      # An attempt in progress ends with the guidance too: log-only END
      # (no count, no cooldown) so its elapsed time is not missing from
      # the 8 s give-up calibration data. The change itself may still
      # finish (Finishing is committed): remember it so the completion
      # is logged as OK_AFTER_RESET, not misread from the ABORT time.
      if self._atc_attempt_active:
        self._desire_log_event(
          f"ATC_END ABORT {kinds} T={self.lane_change_timer:.1f}"
        )
        self._atc_reset_during_attempt = True
      self._atc_retry_reset_guidance()
      self._desire_log_event(f"ATC_RESET {kinds}")
    self._atc_push_age += DT_MDL
    if request_ended and self.next_lane_change:
      self._atc_push_side = BLINKER_LEFT if prev_dir == "left" else BLINKER_RIGHT
      self._atc_push_dist, self._atc_push_age = self._atc_prev_x_dist_to_turn, 0.0
    if self.atc_tollgate.update(getattr(carrotMan, "xTurnInfo", -1), x_dist_to_turn):
      self.atc_tollgate_left_m = ATC_TOLLGATE_WINDOW_M
    else:
      self.atc_tollgate_left_m = max(0.0, self.atc_tollgate_left_m - v_ego * DT_MDL)
    # xDistToTurn may still be the toll gate's while ATC already steers for the maneuver after it
    atc_too_late = (getattr(carrotMan, "xTurnInfo", -1) in (1, 2, 3, 4) and
                    x_dist_to_turn < ATC_LAST_START_S * max(v_ego, 5.0))
    self._atc_prev_x_dist_to_turn = x_dist_to_turn

    # Give-up latch (포기 판정): retries only. Remaining time is
    # xDistToTurn / max(v_ego, 5 m/s); it only counts while the nav is still
    # requesting a lane change and the distance is valid. Latch on below
    # 8 s, release above 10 s (2 s hysteresis band). A first attempt is
    # never blocked, and the latch never aborts a change already in
    # Starting/Finishing — it only gates new starts (via
    # atc_lane_change_allowed) and the ATC blinker. The latch never
    # overwrites the failure reason: the reason stays the last failure
    # cause, and the latch itself is logged separately (AB flag).
    if self.atc_type in ATC_REQUEST_TYPES and x_dist_to_turn > 0:
      self.atc_remaining_s = x_dist_to_turn / max(v_ego, 5.0)
      if self.atc_retry_count >= 1 and self.atc_remaining_s < ATC_ABANDON_S and not self._atc_retry_disabled:
        self.atc_abandoned = True
      elif self.atc_remaining_s > ATC_ABANDON_RELEASE_S:
        self.atc_abandoned = False
    else:
      self.atc_remaining_s = -1.0

    # Carrot web lane-change button: only when nothing else asks for a change or a turn, and it gives way to anything
    # that does (the driver's lever either way included: that request then starts afresh, with its own delay).
    other_request = bool(driver_st or stalk_press or remote or atc_st or self._atc_side(carrotMan.atcType) or
                         self.carrot_lane_change_count or self.queued_lane_change or
                         (self.pass_nudge is not None and self.pass_nudge.pending))
    web_allowed = (remote_allowed and self.params_read and not getattr(carstate, "canTimeout", False) and
                   self.laneChangeNeedTorque >= 0 and not getattr(carstate, "hazardLights", False))
    web = self.web_commands.read(allowed=(web_allowed and not other_request and not self.web_lane.active and
                                          self.lane_change_state == LaneChangeState.off and
                                          self.turn_direction == TurnDirection.none and self.desire_disable_count == 0))
    if web in ('laneLeft', 'laneRight'):
      self.web_lane.take(web, self.laneChangeDelay)
    if self.web_lane.active:
      if other_request:
        self._drop_web_lane("another request")
      elif not web_allowed:
        self._drop_web_lane("lane changes not possible now")
      elif self._against(carstate, self.web_lane.side):
        self._drop_web_lane("the driver steers the other way")
      elif not self._web_buttons_on():
        self._drop_web_lane("the button setting was turned off")
      elif not self.web_lane.update():
        self._drop_web_lane(self.web_lane.why)
    web_st = self.web_lane.side if self.web_lane.confirmed else BLINKER_NONE
    if web_st:
      atc_st, atc_enabled = web_st, True   # confirmed: to the FSM like an automatic request

    desire_enabled = driver_enabled or atc_enabled
    blinker_state = driver_st if driver_enabled else atc_st

    # after a BSM turn-back nothing that way (the same lamp, a lever press, ATC, a turn) starts until the request is gone
    requested = {driver_st, stalk_press, atc_st, self._atc_side(carrotMan.atcType), self.web_lane.side}
    if self.carrot_lane_change_count > 0:
      requested.add(self.carrot_blinker_state)
    blocked = self._bsm_abort_blocked(requested)
    if blocked and self.web_lane.side in blocked:
      self._drop_web_lane("blind-spot turn-back")
      if web_st:
        atc_st, atc_enabled, web_st = BLINKER_NONE, False, BLINKER_NONE
        desire_enabled = driver_enabled
        blinker_state = driver_st if driver_enabled else BLINKER_NONE
    if blocked:
      if stalk_press in blocked:
        stalk_press = BLINKER_NONE
      if desire_enabled and blinker_state in blocked:
        desire_enabled = driver_enabled = driver_changed = atc_enabled = False
        blinker_state = BLINKER_NONE

    # Traverse's BCM blinker is the only driver signal eligible for this
    # check. Keep remote, ATC and queued requests separate from it.
    nudge = 0
    if self.pass_nudge is not None:
      conflict = bool(stalk_press or atc_st or self._atc_side(carrotMan.atcType) or lever or blocked or
                      self.queued_lane_change or self.carrot_lane_change_count or self.web_lane.active)
      nudge = self.pass_nudge.update(self, carstate, modeldata, conflict, stock_sample_fresh and lateral_active)
      if self.pass_nudge.inhibit:
        desire_enabled = driver_enabled = driver_changed = atc_enabled = False
        stalk_press = BLINKER_NONE
        blinker_state = BLINKER_NONE
        self.carrot_lane_change_count = 0
        if self.web_lane.active:
          self._drop_web_lane("pass check")
          web_st = BLINKER_NONE
      if nudge:
        desire_enabled, blinker_state = True, nudge

    # Automatic-request flag for the lane-change voice (selfdrived):
    # atc_enabled covers ATC, auto-overtake/return and remote requests
    # (all funnel through _update_atc_blinker) plus the confirmed web
    # button. The driver's lever and a pass nudge never set it, so a
    # purely manual change stays silent even though the stalk blinker
    # is lit; an automatic change announces even when it is.
    self.lane_change_auto_request = bool(atc_enabled and atc_st in (BLINKER_LEFT, BLINKER_RIGHT))

    # 선택된 side (FSM은 이 side만 참고)
    side = self._get_selected_side(blinker_state) if blinker_state in (BLINKER_LEFT, BLINKER_RIGHT) else None
    atc_lane_change_requested = (
      atc_enabled and
      self.atc_type in ("fork left", "fork right", "atc left", "atc right")
    )
    atc_lane_change_manual_only = (
      atc_enabled and
      not driver_enabled and
      self.atc_type in ("fork left", "atc left")
    )
    atc_lane_change_only = atc_lane_change_requested and not driver_enabled
    # ATC auto start needs the retry gate AND the safety gate (4번:
    # curvature + lead). The safety gate applies even when the retry
    # kill switch is on: the kill switch only disables the retry
    # control, never safety. Driver/remote/return starts
    # (atc_lane_change_only False) are unaffected — the safety gate is
    # ATC-only.
    atc_auto_allowed = (not atc_lane_change_only) or (self.atc_lane_change_allowed and atc_safety_ok)
    # Relaxed start: a target side that stays fully clear (geometry +
    # no side object + no BSD hold, all inside lane_change_available)
    # with safety passing for ATC_CLEAR_CONFIRM_S may start without the
    # legacy last-lane arming / lane-appeared edge (and left ATC is no
    # longer manual-only on this path). Any break resets the timer, so a
    # flickering detection never accumulates. The FSM start_gate, solid/
    # stock line gates, delay, minimum speed and retry gate still apply.
    atc_clear_confirmed = False
    if (atc_lane_change_only and side is not None and atc_auto_allowed and
        not below_lane_change_speed and side.lane_change_available and
        not side.side_object_detected and side.bsd_hold_counter == 0):
      if self._atc_clear_side != side.name:
        self._atc_clear_side = side.name
        self._atc_clear_timer = 0.0
      self._atc_clear_timer += DT_MDL
      atc_clear_confirmed = self._atc_clear_timer >= ATC_CLEAR_CONFIRM_S
    else:
      self._atc_clear_side = ""
      self._atc_clear_timer = 0.0
    # Do not treat a blocked->available retry as permission to cross solid/unknown lines.
    # Geometry-based ATC at the last lane still works when the lane/road edge opens up.
    atc_lane_change_retry_line_blocked = (
      atc_lane_change_only and
      side is not None and
      side.lane_line_info_mod not in (0, 5)
    )

    # auto lane change trigger (기존 로직 유지하되 side 기반)
    auto_lane_change_trigger = False
    web_driving = bool(web_st) and not driver_enabled and blinker_state == web_st
    if desire_enabled and side is not None and not trailer_maneuver_blocked:
      # carrot_lane_change_count>0이면 강제 허용 (웹 버튼도 같음)
      if self.carrot_lane_change_count > 0 or web_driving:
        auto_lane_change_trigger = side.lane_change_available
      else:
        # 기존 조건: edge_available + (trigger or appeared) + not side_object_detected.
        # ATC-only: the safety gate (4번) also applies here, so the
        # geometry release (atc_line_release, via atc_geometry_release)
        # cannot start an ATC change on a sharp curve or with a close
        # lead. Non-ATC auto starts are unaffected.
        auto_lane_change_trigger = (
          self.auto_lane_change_enable and
          (not atc_lane_change_manual_only) and
          (not atc_lane_change_only or atc_safety_ok) and
          side.edge_available and
          (side.lane_available_trigger or side.lane_appeared) and
          (not side.side_object_detected) and
          (side.bsd_hold_counter == 0)
        )
      self._desire_log_atc = (
        f"ATC:{side.name}:ALC={self.auto_lane_change_enable}, "
        f"RETRY={self.atc_retry_count}/{ATC_RETRY_MAX},CD={self.atc_cooldown_timer:.0f},R={self.atc_failure_reason},AB={int(self.atc_abandoned)},REM={self.atc_remaining_s:.0f}"
        #f"L={side.lane_available},E={side.edge_available}, "
        #f"T={side.lane_available_trigger},A={side.lane_appeared}, "
        #f"OBJ={side.side_object_detected},BSD={side.bsd_hold_counter>0}"
      )
    else:
      # No side selected (no blinker/request): keep the last status line.
      # The old desireLog kept its previous value here too; clearing it
      # would hide the latch/cooldown state exactly when it matters.
      self.auto_lane_change_enable = False
      self.next_lane_change = False

    # Mid-change abort (4번): an ATC change already in progress returns
    # to the original lane if the safety conditions fail (sharp curve,
    # close lead) or a side object appears on the target side — but only
    # before the car centre crossed the line (crossing.since < 0). After
    # crossing, completing is safer than returning. Without lane lines
    # the crossing never fires, so the abort stays available (the safe
    # direction). Driver/remote/return changes are not aborted here:
    # _atc_attempt_active is set only for ATC starts. No count, no
    # cooldown — the attempt just ends (like a disengage abort), and the
    # car waits in preLaneChange until it is safe again.
    atc_abort_safety = (
      self._atc_attempt_active and
      self.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) and
      self.crossing.since < 0.0 and
      (not atc_safety_ok or (side is not None and side.side_object_detected))
    )

    # The fork cue may already say "canceled" when modeld samples the
    # driver's countersteer. The live blinker side is then gone. Use the
    # executing ATC maneuver's direction, never a new lamp, for this veto.
    cancel_atc_change = False
    if self.atc_active == 1 and prev_lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      left = self.lane_change_direction == LaneChangeDirection.left
      right = self.lane_change_direction == LaneChangeDirection.right
      cancel_atc_change = (
        (left and self.atc_type == "fork left canceled") or (right and self.atc_type == "fork right canceled") or
        (carstate.steeringPressed and ((left and carstate.steeringTorque < 0) or (right and carstate.steeringTorque > 0)))
      )
    if cancel_atc_change:
      self.atc_active = 2
      self.blinker_ignore = True
      self.atc_dashed_count = 0
      self.atc_repeat_crossed = self.next_lane_change = False
      self.lane_change_ll_prob = 1.0

    # ───────────────────────── FSM ─────────────────────────
    if cancel_atc_change or not lateral_active or self.lane_change_timer > LANE_CHANGE_TIME_MAX or trailer_maneuver_blocked or atc_abort_safety:
      # (a) ATC lane change timed out mid-maneuver: cooldown + count.
      # The timer only runs in Starting/Finishing, and _atc_attempt_active
      # is set only for ATC starts, so a driver change or a plain
      # disengage never counts here. Any other abort just drops the flag.
      if self.lane_change_timer > LANE_CHANGE_TIME_MAX and self._atc_attempt_active:
        self._desire_log_event(f"ATC_END TIMEOUT T={self.lane_change_timer:.1f}")
        self._register_atc_failure("timeout")
      elif self._atc_attempt_active:
        # Attempt aborted by disengage/trailer/safety (not a timeout):
        # log-only END so the elapsed-time data is not missing at the
        # boundary. No count, no cooldown — the attempt just ends. The
        # old ternary's fall-through would mislabel a safety abort as
        # "trailer" (lateral is active and there is no trailer), so the
        # reason is picked explicitly.
        if not lateral_active:
          reason = "lateral"
        elif trailer_maneuver_blocked:
          reason = "trailer"
        else:
          reason = "safety"
        self._desire_log_event(f"ATC_END ABORT {reason} T={self.lane_change_timer:.1f}")
        self._atc_attempt_active = False
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    elif self.desire_disable_count > 0:
      self.lane_change_state = LaneChangeState.off
      self.lane_change_direction = LaneChangeDirection.none
      self.turn_direction = TurnDirection.none
      self.maneuver_type = "none"

    else:
      # classify maneuver type using selected side
      if desire_enabled and side is not None:
        new_type = classify_maneuver_type(
          blinker_state=blinker_state,
          carstate=carstate,
          side=side,
          turn_desire_state=self.turn_desire_state,
          atc_type=self.atc_type,
          old_type=self.maneuver_type,
        )
      else:
        new_type = "none"

      # BlinkerLatchedTurn: the driver's lever replaces the speed/lane-line guess (see lever_maneuver).
      lever_type, lever_undecided = (None, False)
      if driver_enabled and side is not None:
        lever_type, lever_undecided = lever_maneuver(lever, v_ego, self.blinkerLatchedTurn, forced_turn)
      if lever_type is not None:
        new_type = lever_type
      lever_decided_turn = lever_type == "turn"
      if web_driving and new_type == "turn":
        new_type = "lane_change"   # the web button asks for a lane change, never an intersection turn

      if trailer_maneuver_blocked and new_type in ("lane_change", "turn"):
        new_type = "none"
      if nudge and new_type != "lane_change":
        # A pass proposal can never be reclassified as an intersection turn.
        desire_enabled = False
        new_type = "none"

      # switching rules
      if self.maneuver_type == "lane_change" and new_type == "turn" and self.lane_change_state not in (
        LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting
      ):
        self.maneuver_type = "turn"
        self.lane_change_state = LaneChangeState.off
      elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
        self.maneuver_type = new_type

      # ─ TURN mode ─
      if desire_enabled and self.maneuver_type == "turn" and self.enable_turn_desires:
        self.lane_change_state = LaneChangeState.off
        if self.turn_disable_count > 0:
          self.turn_direction = TurnDirection.none
          self.lane_change_direction = LaneChangeDirection.none
        else:
          self.turn_direction = TurnDirection.turnLeft if blinker_state == BLINKER_LEFT else TurnDirection.turnRight
          self.lane_change_direction = self.turn_direction

      # ─ Lane change FSM ─
      else:
        self.turn_direction = TurnDirection.none

        if self.lane_change_state == LaneChangeState.off and not nudge:
          # A lever press while the lamp is still flashing has no lamp edge but is still a fresh request.
          driver_desire_started = driver_enabled and (driver_changed or stalk_press == blinker_state)
          if desire_enabled and (not self.prev_desire_enabled or driver_desire_started) and \
             not below_lane_change_speed and side is not None:
            self.lane_change_state = LaneChangeState.preLaneChange
            self.lane_change_ll_prob = 1.0
            self.lane_change_delay = self.laneChangeDelay

            # 맨 끝 차선이 아니면, ATC 자동 차선변경 비활성
            # (원본 유지: 차선 존재하거나 geom 가능하면 auto off, 아니면 on)
            self.auto_lane_change_enable = self._is_last_lane(side)
            self.next_lane_change = (atc_lane_change_only and self._atc_push_side == blinker_state and
                                     self._atc_push_age <= ATC_GUIDANCE_GAP_S and
                                     x_dist_to_turn <= self._atc_push_dist + ATC_NEW_GUIDANCE_DIST_JUMP_M)

        elif self.lane_change_state == LaneChangeState.preLaneChange or nudge:
          if side is None:
            self.lane_change_state = LaneChangeState.off
            self.lane_change_direction = LaneChangeDirection.none
          else:
            self.lane_change_direction = LaneChangeDirection.left if blinker_state == BLINKER_LEFT else LaneChangeDirection.right
            # An explicit lever press asks for this change: no steering-torque confirmation needed.
            if self.next_lane_change and driver_enabled and stalk_press == blinker_state:
              self.next_lane_change = False

            # torque direction cond
            torque_cond = (carstate.steeringTorque > 0) if blinker_state == BLINKER_LEFT else (carstate.steeringTorque < 0)
            torque_applied = carstate.steeringPressed and torque_cond

            # BSD config
            ignore_bsd = (self.laneChangeBsd < 0)
            block_lanechange_bsd = (self.laneChangeBsd == 1)
            bsd_active = (side.bsd_hold_counter > 0) and (not ignore_bsd)
            side_clear_without_line = (side.lane_available or side.edge_available) and \
                                      (not side.side_object_detected) and (not bsd_active)
            atc_driver_confirm = atc_lane_change_requested and driver_enabled
            atc_geometry_release = atc_lane_change_only and auto_lane_change_trigger and self.atc_lane_change_allowed
            atc_line_release = (atc_driver_confirm or atc_geometry_release) and side_clear_without_line

            # Arm automatic ATC only after this side has actually become the last lane.
            # Keep it latched so a newly appearing lane can start the maneuver later.
            if atc_lane_change_only and self._is_last_lane(side):
              self.auto_lane_change_enable = True

            if not desire_enabled or below_lane_change_speed:
              self.lane_change_state = LaneChangeState.off
              self.lane_change_direction = LaneChangeDirection.none
            else:
              # 차선변경 시작 조건:
              # - side.lane_change_available는 BSD+object 포함(요구사항)
              # - 하지만 BSD 중에도 torque override 허용해야 하므로, BSD 분기를 별도로 둠(원본 동작 유지)
              # LaneLineCheck=2: 실선에서도 토크 override 허용
              solid_line_blocked = (self.laneLineCheck >= 2) and (not side.lane_change_available_geom) and \
                                   (side.lane_available or side.edge_available)
              block_released = side.lane_change_available_released
              # A BSD/radar release must not start pure ATC unless ATC was armed at a last lane.
              # Driver blinkers retain the existing retry behavior.
              block_released_auto = block_released and (driver_enabled or self.auto_lane_change_enable) and \
                                    not atc_lane_change_retry_line_blocked
              start_gate = (side.lane_change_available_geom and self.lane_change_delay == 0) or \
                           side.lane_line_info_edge_detect or solid_line_blocked or block_released_auto or atc_line_release
              if stock_codes is not None:
                stock_line = stock_codes[0 if blinker_state == BLINKER_LEFT else 1]
                # Neither ATC nor an availability transition can bypass the
                # stock marking gate or the configured delay. Mode 2 retains
                # the intentional driver torque override on a known solid.
                if stock_line != 0:
                  atc_line_release = False
                  start_gate = (stock_line == 1 and solid_line_blocked and driver_enabled and
                                torque_applied and side_clear_without_line)
                start_gate = start_gate and self.lane_change_delay == 0
              if web_driving and not (self.web_lane.ready and self._web_line_ok(carstate, stock_sample_fresh, blinker_state)):
                start_gate = False   # never over a line not known to be dashed, never without its lamp seen answered
              if (self._overtake_state == "announcing" or self._return_state == "announcing_right") and not driver_enabled:
                # Signal first: the request that lights the lamp also satisfies the auto trigger, so the change used to
                # start ~0.1 s into the announcement (2026-12-27). The wait in preLaneChange keeps the voice and HUD notice.
                start_gate = False
              if atc_lane_change_only and atc_too_late and not torque_applied:
                start_gate = False
              # Right after a toll gate the way on is often two lanes over within 100-200 m (user report 2026-12-27:
              # the second change waited 7 s for a push until the fork). There a further lane that is really seen needs
              # no push; everything else that holds a first ATC change back holds this one back too.
              needs_push = self.next_lane_change and not (
                atc_lane_change_only and self.atc_tollgate_left_m > 0.0 and
                side.lane_available and side.lane_exist_count.counter > 0)
              if start_gate and not lever_undecided:
                if nudge:
                  # No torque override of a solid marking, radar obstacle or BSD.
                  if (new_type == "lane_change" and not solid_line_blocked and not bsd_active and
                      not side.side_object_detected and side.lane_change_available and self.lane_change_delay == 0):
                    self.lane_change_ll_prob = 1.0
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif solid_line_blocked:
                  if atc_line_release or (torque_applied and not (bsd_active and block_lanechange_bsd)):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif bsd_active:
                  if torque_applied and (not block_lanechange_bsd):
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif self.laneChangeNeedTorque > 0 or needs_push:
                  if torque_applied:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                elif driver_enabled:
                  # driver blinker면 바로 시작(원본 유지)
                  # 단, object/bzd 막힘은 side.lane_change_available에서 걸림
                  if side.lane_change_available or atc_line_release:
                    self.lane_change_state = LaneChangeState.laneChangeStarting
                else:
                  # The retry block gates ATC-only auto starts: a driver-,
                  # remote- or return-initiated change (atc_lane_change_only
                  # False) still starts through this clause. The safety
                  # gate (4번) gates ATC-only auto starts the same way
                  # (atc_auto_allowed): a sharp curve or a close lead
                  # must not start one through edge_detect or
                  # block_released_auto either. Driver torque override
                  # above is never gated.
                  if torque_applied or atc_clear_confirmed or ((not atc_lane_change_manual_only) and atc_auto_allowed and (
                    auto_lane_change_trigger or side.lane_line_info_edge_detect or block_released_auto
                  )):
                    # 여기서는 시작 직전 안전성 체크
                    if side.lane_change_available or atc_line_release:
                      self.lane_change_state = LaneChangeState.laneChangeStarting

        elif self.lane_change_state == LaneChangeState.laneChangeStarting:
          # A press before the car centre crossed the line re-lights this change's lamp and is ignored (never a second
          # lane at once); one after it asks for the next change. The model keeps the lane-change probability up
          # ~1.5 s past the crossing, so waiting for laneChangeFinishing missed them (2026-10-05 drive: 4/4 next-lane
          # presses came 0.1-1.1 s after the crossing, all still in laneChangeStarting).
          since_crossing = self.crossing.update(modeldata, self.lane_change_direction == LaneChangeDirection.left)
          if self._bsm_abort(carstate, modeldata, since_crossing):
            # The change carries on in this update; modeld clears the model's desire history and only then ends it
            # (bsm_abort_commit), so a failed clear leaves model and state agreeing (bsm_abort_clear_failed).
            self.bsm_aborted = True
            self.bsm_abort_pending_dir = self.lane_change_direction
          if stalk_press != BLINKER_NONE and since_crossing >= 0.0:
            self.queued_lane_change = stalk_press
          self.lane_change_ll_prob = max(self.lane_change_ll_prob - 2 * DT_MDL, 0.0)
          if lane_change_prob < 0.02 and self.lane_change_ll_prob < 0.01:
            self.lane_change_state = LaneChangeState.laneChangeFinishing
            self.finishing_timer = 0.0
            self._arrival_settle_timer = 0.0

        elif self.lane_change_state == LaneChangeState.laneChangeFinishing:
          self.finishing_timer += DT_MDL
          crossed = self.crossing.since >= 0.0  # the crossing was seen during laneChangeStarting
          if stalk_press != BLINKER_NONE and (crossed or self.finishing_timer >= STALK_QUEUE_GUARD_S):
            self.queued_lane_change = stalk_press
          # Arrival settle (2번): the model must keep saying the lane
          # change is over (lane_change_prob < 0.02, the same threshold
          # that moved the FSM here from Starting) for
          # ATC_ARRIVAL_SETTLE_S before the change counts as arrived. A
          # flicker (prob back up) restarts the settle, so an unreliable
          # model output in a bus-only lane / shoulder / ramp cannot
          # complete the change on a single low frame.
          if lane_change_prob < 0.02:
            self._arrival_settle_timer += DT_MDL
          else:
            self._arrival_settle_timer = 0.0
          self.lane_change_ll_prob = min(self.lane_change_ll_prob + DT_MDL, 1.0)
          if self.lane_change_ll_prob > 0.99 and self._arrival_settle_timer >= ATC_ARRIVAL_SETTLE_S:
            self.lane_change_direction = LaneChangeDirection.none
            if self._atc_attempt_active:
              # ATC lane change completed: fresh retry budget for the next
              # change of this guidance (the cap counts consecutive
              # failures, not successes). Timeout/driver-cancel paths
              # clear the flag where they fire, so this is success only.
              self._desire_log_event(f"ATC_END OK T={self.lane_change_timer:.1f}")
              self._atc_attempt_active = False
              self.atc_retry_count = 0
              self.atc_failure_reason = ""
            elif self._atc_reset_during_attempt:
              # The guidance reset mid-attempt but the change still
              # completed: log it separately so the ABORT T= (the reset
              # time) is not misread as the change duration.
              self._desire_log_event(f"ATC_END OK_AFTER_RESET T={self.lane_change_timer:.1f}")
              self._atc_reset_during_attempt = False
            if desire_enabled:
              self.lane_change_state = LaneChangeState.preLaneChange
              # Holding the blinker through the change still needs torque for the next one; a lever press
              # made during finishing (same side as the lamp) is an explicit request and does not.
              self.next_lane_change = not (driver_enabled and self.queued_lane_change == blinker_state)
              self.queued_wait = 0.0
              self._atc_clear_timer = 0.0   # the next lane has to be seen clear anew
            else:
              self.lane_change_state = LaneChangeState.off

    # timer
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.lane_change_timer = 0.0
    else:
      self.lane_change_timer += DT_MDL

    # commit last per-side
    self.left.commit_last()
    self.right.commit_last()

    self.prev_desire_enabled = desire_enabled
    if (atc_lane_change_only and self.lane_change_state == LaneChangeState.off and
        lateral_active and (below_lane_change_speed or atc_abort_safety)):
      # An ATC request that could not be taken up yet (slow at a toll gate, a change turned back for safety) stays a new
      # request: it used to be lost for the whole guidance once it had been seen here. Not after steering was off:
      # engaging again must not start an old change by itself.
      self.prev_desire_enabled = False

    if (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange and self.merge_assist.requesting and not driver_enabled):
      self.merge_change = True
      self.merge_assist.finish()
    elif self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.merge_change = False

    if nudge:
      self.nudged_change = self.lane_change_state == LaneChangeState.laneChangeStarting
      self.pass_nudge.settle(self.nudged_change)
      if not self.nudged_change:
        self.lane_change_direction = LaneChangeDirection.none
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.nudged_change = False
    # Preserve counter-steer cancellation when there is no stalk held.
    if self.nudged_change or (self.merge_change and not driver_enabled):
      blinker_state = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT

    # The web request is used once its change starts; the FSM leaving preLaneChange any other way (counter-steer,
    # too slow, a turn) ends it. Its change keeps the side for the counter-steer cancel, as a nudged one does.
    if web_st and self.web_lane.active:
      if (self.lane_change_state == LaneChangeState.laneChangeStarting and
          prev_lane_change_state == LaneChangeState.preLaneChange and self.turn_direction == TurnDirection.none):
        self.web_change = True
        self.web_lane.drop("started")
      elif self.lane_change_state != LaneChangeState.preLaneChange:
        self._drop_web_lane("the lane-change logic let it go")
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.web_change = False
    if self.web_change and not driver_enabled and \
       self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right):
      blinker_state = BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT

    # 반대 방향 토크로 cancel (기존 유지)
    steering_cancelled = False
    steering_pressed_cancel = carstate.steeringPressed and (
      (carstate.steeringTorque < 0 and blinker_state == BLINKER_LEFT) or
      (carstate.steeringTorque > 0 and blinker_state == BLINKER_RIGHT)
    )
    if self.web_change and self.lane_change_direction in (LaneChangeDirection.left, LaneChangeDirection.right):
      # a web change: against its own side, whatever the lever says now (the other way plus torque cancels it too)
      steering_pressed_cancel = steering_pressed_cancel or self._against(
        carstate, BLINKER_LEFT if self.lane_change_direction == LaneChangeDirection.left else BLINKER_RIGHT)
    if steering_pressed_cancel and self.lane_change_state != LaneChangeState.off:
      steering_cancelled = True
      self.lane_change_direction = LaneChangeDirection.none
      self.lane_change_state = LaneChangeState.off
      self.blinker_ignore = True
      if atc_lane_change_only or self._atc_attempt_active:
        # Driver cancelled an ATC change (waiting or in progress): no
        # count, no cooldown — but no auto retry for this guidance.
        # (blinker_ignore above only suppresses the lamp while the lever
        # is held; this flag lasts until the guidance changes.)
        # Kill switch (AtcRetryDisabled): the retry ban is part of the
        # retry control, so it is not set — the cancel is only logged,
        # as before the retry control existed.
        if self._atc_attempt_active:
          self._desire_log_event(f"ATC_END DRIVER_CANCEL T={self.lane_change_timer:.1f}")
        if not self._atc_retry_disabled:
          self.atc_no_retry_guidance = True
        self.atc_failure_reason = "driver_cancel"
        self._atc_attempt_active = False

    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.crossing = LaneCrossing()

    # ─ ATC retry bookkeeping (transition-based: once per state change) ─
    # Waiting time accumulates while an ATC wait is live (preLaneChange, or
    # off during the (b) settle).
    if self._atc_pre_active:
      self._atc_pre_wait_s += DT_MDL
    # preLaneChange entry or restart: the wait starts when the FSM enters
    # preLaneChange (off -> PRE) or when a reset clears the wait while the
    # FSM stays in preLaneChange (new guidance, same state — otherwise the
    # new guidance's wait is never tracked and the next ATC_START logs
    # REM_ENTRY=-1 WAIT=0.0). A flicker re-entry (off for 1 frame during
    # the (b) settle) keeps the first entry's REM_ENTRY/WAIT — they
    # describe the same wait, and only a START or an END resets them.
    if (self.lane_change_state == LaneChangeState.preLaneChange and
        atc_lane_change_only):
      if not self._atc_pre_active:
        self._atc_pre_active = True
        self._atc_pre_entry_rem = self.atc_remaining_s
        self._atc_pre_wait_s = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self._atc_pre_active = False
    # Attempt started: preLaneChange -> Starting under an ATC-only request.
    if (prev_lane_change_state == LaneChangeState.preLaneChange and
        self.lane_change_state == LaneChangeState.laneChangeStarting and
        atc_lane_change_only):
      self._atc_attempt_active = True
      # Entry-to-start time is trigger-tuning data: log it with the START
      # event before clearing the wait state. If the wait was just reset
      # (new guidance) and the change starts on the same frame, the entry
      # was never re-recorded: use the current remaining time and a zero
      # wait instead of the stale -1 / 0.0.
      rem_entry = self._atc_pre_entry_rem if self._atc_pre_active else self.atc_remaining_s
      wait = self._atc_pre_wait_s if self._atc_pre_active else 0.0
      self._desire_log_event(
        f"ATC_START REM={self.atc_remaining_s:.0f} V={v_ego:.0f} XDIST={x_dist_to_turn:.0f} "
        f"REM_ENTRY={rem_entry:.0f} WAIT={wait:.1f}"
      )
      self._atc_pre_active = False
    elif (prev_lane_change_state == LaneChangeState.preLaneChange and
          self.lane_change_state == LaneChangeState.laneChangeStarting):
      self._atc_pre_active = False
    # preLaneChange exit without starting: preLaneChange -> off. The reason
    # is definitive here (latch / block / driver cancel); a plain window
    # close is left to the (b) settle below, which confirms it after 1 s
    # and logs the END event there. request_ended is owned by the reset
    # block above (it runs first and clears _atc_pre_active), so it never
    # reaches this branch.
    if (prev_lane_change_state == LaneChangeState.preLaneChange and
        self.lane_change_state == LaneChangeState.off and
        self._atc_pre_active):
      if steering_cancelled:
        reason = "driver_cancel"
      elif not lateral_active:
        # Disengage while waiting: not a window failure (the (a) timeout
        # path excludes it too). Logged as lateral so the trigger-timing
        # data (REM_ENTRY/WAIT) is not mixed with disengagements.
        reason = "lateral"
      elif trailer_maneuver_blocked:
        # Trailer block: the (a) timeout path excludes it the same way
        # (ABORT trailer, no count). Not a window close.
        reason = "trailer"
      elif below_lane_change_speed:
        # Speed too low for a lane change: the FSM's minimum-speed guard,
        # not the nav window closing. Logged separately so traffic-jam
        # speed drops do not pollute the trigger-tuning REM_ENTRY/WAIT
        # distribution (the window itself may still be open).
        reason = "slow"
      elif self.atc_abandoned:
        reason = "latch"
      elif not self.atc_lane_change_allowed:
        reason = "blocked"
      elif not atc_safety_ok:
        # Sharp curve / close lead ended the wait: logged separately so
        # safety-ended waits do not pollute the trigger-tuning
        # REM_ENTRY/WAIT distribution (the window itself may still be
        # open — the car just cannot use it right now).
        reason = "safety"
      else:
        reason = None  # no definitive reason (e.g. a type-change flicker):
        # keep the wait — if off persists, the "other" close below ends it.
      if reason is not None:
        self._desire_log_event(
          f"ATC_PRE_EXIT {reason} REM_ENTRY={self._atc_pre_entry_rem:.0f} WAIT={self._atc_pre_wait_s:.1f}"
        )
        self._atc_pre_active = False
        self._atc_pre_entry_rem = -1.0
        self._atc_pre_wait_s = 0.0
    # Wait abandoned: the state is off with the wait still marked active
    # (no definitive reason was logged above — e.g. a driver blinker came
    # in while off and made atc_lane_change_only False). Close the wait
    # so the wait time stops accumulating and the next entry records
    # fresh values. The close needs off to persist for ATC_OFF_OTHER_S
    # (0.5 s): a type-change flicker is only 1 frame off and re-enters
    # preLaneChange before that, and even a multi-frame flicker stays
    # under 0.5 s. Window-close data is already covered by the PRE_EXIT
    # request_ended above (REM_ENTRY/WAIT), so nothing is lost by
    # dropping the (b) settle.
    if self.lane_change_state == LaneChangeState.off and self._atc_pre_active:
      self._atc_off_duration += DT_MDL
      if self._atc_off_duration >= ATC_OFF_OTHER_S:
        self._desire_log_event(
          f"ATC_PRE_EXIT other REM_ENTRY={self._atc_pre_entry_rem:.0f} WAIT={self._atc_pre_wait_s:.1f}"
        )
        self._atc_pre_active = False
        self._atc_pre_entry_rem = -1.0
        self._atc_pre_wait_s = 0.0
        self._atc_off_duration = 0.0
    else:
      self._atc_off_duration = 0.0
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self.bsm_abort_enabled = False
    elif self.lane_change_state == LaneChangeState.laneChangeStarting and \
         prev_lane_change_state != LaneChangeState.laneChangeStarting:
      self._bsm_abort_start(carstate, modeldata)
    # A queued request lives until the next change starts; waiting in preLaneChange (blocked) it gets the same
    # 5 flashes as a one-touch press, and it ends if the lamp side changes or everything goes off.
    if self.lane_change_state == LaneChangeState.preLaneChange and self.queued_lane_change != BLINKER_NONE:
      self.queued_wait += DT_MDL
    if self.lane_change_state == LaneChangeState.off or        (self.lane_change_state == LaneChangeState.laneChangeStarting and
        prev_lane_change_state == LaneChangeState.preLaneChange) or        (self.lane_change_state == LaneChangeState.preLaneChange and
        (self.queued_wait >= LEVER_REQUEST_WAIT_S or self.queued_lane_change != blinker_state)):
      self.queued_lane_change = BLINKER_NONE

    hold = self.lever_wait.update_hold(self.lane_change_state, blinker_state)
    if self.web_lane.active:
      hold = self.web_lane.side   # flash that side from the press on, as for a one-touch press
    if self.pass_nudge is not None and self.pass_nudge.hold:
      hold = self.pass_nudge.hold
    if self.queued_lane_change != BLINKER_NONE:
      # The lamp of a press made during a change may stop before that change ends (2026-10-05: ~2.5 s after the
      # press), which would drop the request just as it becomes due: keep it lit until the queued change starts.
      hold = self.queued_lane_change
    if hold == BLINKER_NONE and self.merge_assist.active:
      hold = BLINKER_LEFT
    if hold == BLINKER_NONE:
      # No explicit request: an automatic change (ATC, auto-overtake/return) still signals from its
      # preparation on, not only once it starts moving. Through obd_control like every other hold,
      # so the outside lamps and the cluster indicator flash together.
      hold = preparation_blinker_hold(self.lane_change_state, self.lane_change_direction,
                                      self._overtake_state, self._return_state)
    self.blinker_hold_direction = {BLINKER_LEFT: LaneChangeDirection.left,
                                   BLINKER_RIGHT: LaneChangeDirection.right}.get(hold, LaneChangeDirection.none)

    # final desire
    if self.turn_direction != TurnDirection.none:
      self.desire = TURN_DESIRES[self.turn_direction]
      self.lane_change_direction = self.turn_direction
    else:
      self.desire = DESIRES[self.lane_change_direction][self.lane_change_state]
    self.lever_turn = lever_decided_turn and self.turn_direction != TurnDirection.none

    # keep pulse
    if self.lane_change_state in (LaneChangeState.off, LaneChangeState.laneChangeStarting):
      self.keep_pulse_timer = 0.0
    elif self.lane_change_state == LaneChangeState.preLaneChange:
      self.keep_pulse_timer += DT_MDL
      if self.keep_pulse_timer > 1.0:
        self.keep_pulse_timer = 0.0
      elif self.desire in (log.Desire.keepLeft, log.Desire.keepRight):
        self.desire = log.Desire.none

    # The reset-during-attempt flag is only meaningful while a change is
    # in progress (Starting/Finishing). Once the FSM leaves those states
    # the attempt is over — completed (the Finishing hook logs
    # OK_AFTER_RESET and clears it) or aborted (driver cancel, lateral
    # drop, timeout) — so clear it here, in one place. Without this, a
    # leaked flag makes a later driver change log a fake OK_AFTER_RESET.
    if self.lane_change_state not in (
        LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing):
      self._atc_reset_during_attempt = False

    # Expire old events, then compose desireLog from the per-frame ATC
    # status plus the recent-events queue (each event with its sequence
    # number, so several events in one frame and two identical events
    # are both distinguishable in the rlog).
    self._evt_queue = [
      e for e in self._evt_queue if self._evt_clock_s - e[2] < ATC_EVT_TTL_S
    ]
    evt_part = " | ".join(f"#{seq} {msg}" for seq, msg, _ in self._evt_queue)
    self.desireLog = " | ".join(
      part for part in (self._desire_log_atc, evt_part) if part
    )
    # the turn-back notice ends with anything new: a lane change (waiting too) or a turn
    if self.lane_change_state != LaneChangeState.off or self.desire != log.Desire.none:
      self.bsm_abort_alert_frames = 0
    self.bsm_abort_alert_frames = max(0, self.bsm_abort_alert_frames - 1)
    self.bsm_abort_alert = self.bsm_abort_alert_side if self.bsm_abort_alert_frames > 0 else LaneChangeDirection.none

    return self.desire
