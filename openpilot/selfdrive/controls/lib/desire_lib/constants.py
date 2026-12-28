from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 30 * CV.KPH_TO_MS  # LaneChangeMinSpeed default
LANE_CHANGE_TIME_MAX = 10.0

# ATC auto lane-change retry control (3번: 실패/재시도).
# Cooldown after a failure (failure only, not on success), at most 2 retries
# per guidance. The give-up latch (remaining-time based) is below.
ATC_RETRY_COOLDOWN_S = 5.0
ATC_RETRY_MAX = 2
# A preLaneChange -> off flicker must not close the wait: the type-change
# 1-frame desire drop in _update_atc_blinker already flickers through off
# on every atc_type change, so the wait is only closed as "other" after
# 0.5 s continuously off (a flicker re-enters preLaneChange before that).
ATC_OFF_OTHER_S = 0.5
# A new guidance shows up as xDistToTurn jumping up (the car drives towards
# the turn, so the distance only shrinks within one guidance). 50 m is far
# above GPS/phone snapshot noise.
ATC_NEW_GUIDANCE_DIST_JUMP_M = 50.0
# atc_types that request an ATC lane change (same set as
# atc_lane_change_requested in DesireHelper.update).
ATC_REQUEST_TYPES = ("fork left", "fork right", "atc left", "atc right")

# Give-up latch (포기 판정): only for retries (atc_retry_count >= 1).
# Remaining time = xDistToTurn / max(v_ego, 5 m/s). Latch on below 8 s,
# release above 10 s (2 s hysteresis band). Never blocks a first attempt,
# and never aborts a change already in Starting/Finishing.
ATC_ABANDON_S = 8.0
ATC_ABANDON_RELEASE_S = 10.0

# Start trigger (1번: 시간 기준 시작). One lane change takes ~5-8 s
# (wait + execution), so start it when the remaining time to the turn is
# 25 s (8 s + 17 s margin). A fixed distance means very different times
# per speed (350 m is ~12 s at 100 km/h but ~42 s at 30 km/h). The nav
# data has no lane count, so time alone decides. Speed floor matches the
# give-up latch above (xDistToTurn / max(v_ego, 5 m/s)). 25 s per user
# request 2026-12-11: a lane change started at 15 s was still too late
# when a lane disappeared ahead (dangerous); start 10 s earlier.
ATC_TRIGGER_TIME_S = 25.0
ATC_MIN_SPEED_MPS = 5.0
# After a toll gate (carrot_serv._update_tollgate): for this stretch a turn or fork starts at least START_M ahead, as
# 25 s at the speed out of a gate is only ~200 m.
ATC_TOLLGATE_WINDOW_M = 1000.0
ATC_TOLLGATE_START_M = 400.0
# An ATC change takes ~5 s: with less than this left to the split or turn (or past it) none is started any more
# (2026-12-27 drives: four began between 43 m before a fork and 10 m past it). Steering that way still starts one.
ATC_LAST_START_S = 3.0
# The navigation drops its guidance for a moment and shows the same one again (0.1-2.9 s, some 40 times in those two
# drives). Within this it is still the same request: one that was waiting for the driver's push goes on waiting.
ATC_GUIDANCE_GAP_S = 3.0

# Arrival determination (2번: 도착 판정). A lane change only counts as
# arrived once the model keeps saying the change is over
# (lane_change_prob < 0.02, the same threshold that moves the FSM from
# Starting to Finishing) continuously for this long. A flicker restarts
# the settle: in a bus-only lane / shoulder / ramp the model output is
# unreliable, so one low frame must not complete the change. If arrival
# is never confirmed the FSM stays in Finishing until the 10 s timeout,
# and the existing retry/give-up logic (3번) takes over.
ATC_ARRIVAL_SETTLE_S = 1.0

# Safety interlocks (4번: 안전 조건). An ATC lane change must not start —
# and aborts before crossing if it already started — when the road curves
# too sharply or the lead is too close. The low-speed minimum is already
# enforced by the FSM (below_lane_change_speed drops preLaneChange to off
# and blocks entry), so it is not duplicated here. BSM (0x142) is not
# available on this car, so it is not a condition either; the radar side
# object (side_object_detected) is the mid-change abort signal instead.
# Curvature: model yaw rate / model speed (same as curve_speed.py), over
# the first ATC_CURVE_WINDOW_N path nodes (~1 s — the current road; the
# turn itself is 10 s away at the trigger, so it does not enter the
# window). The implied lateral accel at the car's speed must stay under
# ATC_MAX_CURVE_LAT_ACCEL (the car's lateral limit is ~3.8 m/s^2): at
# 100 km/h that is a ~260 m radius, at 60 km/h ~90 m — tight ramp curves
# block, ordinary highway curves pass. Missing/invalid model data does
# not block (fail-open: a bad model frame must not disable ATC).
ATC_MAX_CURVE_LAT_ACCEL = 3.0
ATC_CURVE_WINDOW_N = 10
# Lead: the absolute gap floor, plus a time-to-collision with a closing
# lead. A lead at the same speed only needs the floor; a much slower lead
# close ahead blocks (braking while changing lanes). Normal following
# (same speed, 2 s gap) passes easily. No valid lead does not block.
ATC_MIN_LEAD_DIST_M = 10.0
ATC_MIN_LEAD_TTC_S = 3.0

# Relaxed ATC start (2026-12-21): the legacy auto start also required a
# last-lane arming plus a lane-appeared/trigger edge, and left ATC never
# auto-started at all, so a steady clear adjacent lane could wait in
# preLaneChange for ~10 s or until the guidance ended. If the target side
# stays fully clear (lane_change_available, which already includes the
# side-object and BSD holds) with the safety interlocks above passing for
# this long, the ATC change may start without that arming/edge. All safety
# conditions (side object, BSD, curve, lead, minimum speed, solid/stock
# line gates, retry gate) still apply unchanged.
ATC_CLEAR_CONFIRM_S = 1.0

# Event queue (desireLog): keep the last 5 events, expire after 5 s.
ATC_EVT_KEEP = 5
ATC_EVT_TTL_S = 5.0

BLINKER_NONE = 0
BLINKER_LEFT = 1
BLINKER_RIGHT = 2
BLINKER_BOTH = 3

DESIRES = {
  LaneChangeDirection.none: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.none,
    LaneChangeState.laneChangeFinishing: log.Desire.none,
  },
  LaneChangeDirection.left: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeLeft,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeLeft,
  },
  LaneChangeDirection.right: {
    LaneChangeState.off: log.Desire.none,
    LaneChangeState.preLaneChange: log.Desire.none,
    LaneChangeState.laneChangeStarting: log.Desire.laneChangeRight,
    LaneChangeState.laneChangeFinishing: log.Desire.laneChangeRight,
  },
}

TURN_DESIRES = {
  TurnDirection.none: log.Desire.none,
  TurnDirection.turnLeft: log.Desire.turnLeft,
  TurnDirection.turnRight: log.Desire.turnRight,
}
