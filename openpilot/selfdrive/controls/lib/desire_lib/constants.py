from openpilot.cereal import log
from openpilot.common.constants import CV

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
TurnDirection = log.Desire

LANE_CHANGE_SPEED_MIN = 30 * CV.KPH_TO_MS
LANE_CHANGE_TIME_MAX = 10.0

# ATC auto lane-change retry control (3번: 실패/재시도).
# Cooldown after a failure (failure only, not on success), at most 2 retries
# per guidance. The give-up latch (remaining-time based) is below.
ATC_RETRY_COOLDOWN_S = 5.0
ATC_RETRY_MAX = 2
# A preLaneChange -> off flicker must not count: the type-change 1-frame
# desire drop in _update_atc_blinker already flickers through off on every
# atc_type change, so a (b) candidate only counts after 1 s continuously off.
ATC_OFF_SETTLE_S = 1.0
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
