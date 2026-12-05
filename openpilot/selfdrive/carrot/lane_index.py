"""Current-lane estimate for logs (carrotMan.laneEstimate). Never an input to control, planning or display.

Inputs:
- GM camera lines: carState.stockLaneMarkings (own left/right: 1 solid, 0 dashed, -1 unknown) and
  carState.laneContext second lines (0x354 left / 0x355 right: 0 none, 1 solid, 2 dashed, 6 barrier or edge).
- Radar road edges: carState.laneContext (0x47E right, negative metres).
- TMAP lane guidance from the Navdy-edition TMAP (LaneExport, guidance keys laneExport / lane / aheadLanes) that the
  Navdy HUD passes to the comma verbatim.

Rules from the 2026-11-27 Traverse log study:
- Left: own left solid + second-left dashed or barrier (quality 127) -> lane 1 from the left; own left dashed +
  second-left solid (quality 127) -> lane 2. With camera/radar object positions added this was right 24/24 on day
  drives. Only the lines are used here, so the precision of this version has to be measured from these logs.
- Right: lanes to the right of ours from the radar right edge: < 4 m 0, < 7.5 m 1, < 10.5 m 2, otherwise 3 or more
  (26/31). The left edge of an undivided road lies beyond the oncoming lanes, so it is not used.
- TMAP: N lanes with R lanes to our right puts us in lane N - R from the left. TMAP's lane data describes its next
  lane guidance point (often an intersection approach with added turn lanes), so it is only combined near that point.
Single frames flicker (several times a minute even after a 3 s vote), so each source is a 3 s majority vote with one
vote per CAN observation, and it is unknown again 1 s after its last vote. TMAP is only used while its lane guidance
is visible, within 300 m, and consistent with what the sensors see; a conflict is logged as agreement -1.
"""
from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass
import math

MAX_LANES = 16
MAX_AHEAD = 4
VOTE_WINDOW_S = 3.0
VOTE_HOLD_S = 1.0          # no new vote for this long: unknown again
VOTE_MIN_SAMPLES = 5
VOTE_MIN_SHARE = 0.6
SECOND_LINE_QUALITY = 127
EDGE_LANE_LIMITS_M = (4.0, 7.5, 10.5)
NAVI_NEAR_M = 300
INT32 = (-2**31, 2**31 - 1)


@dataclass(frozen=True)
class NaviLane:
  count: int
  distance_m: int = -1
  current_lane: int | None = None   # TMAP nCurrentLane as sent; its meaning is not verified
  turn_code: int = -1
  road_category: int = -1
  visible: bool = False
  lane_play: bool = False
  available: tuple = ()
  turn_info: tuple = ()
  etc_info: tuple = ()


@dataclass(frozen=True)
class NaviLaneState:
  current: NaviLane | None
  ahead: tuple = ()
  age_s: float = 0.0


@dataclass(frozen=True)
class LaneEstimate:
  lane_from_left: int = 0
  lane_from_right: int = 0
  lane_count: int = 0
  left_source: str = ''
  right_source: str = ''
  agreement: int = 0
  camera_left_lane: int = 0
  edge_right_lanes: int = -1
  navi_export: bool = False
  navi: NaviLaneState | None = None


def _int(value, minimum, maximum):
  return value if type(value) is int and minimum <= value <= maximum else None


def _int_list(value, count):
  if not isinstance(value, list) or len(value) > count:
    return ()
  items = tuple(item for item in value if _int(item, *INT32) is not None)
  return items if len(items) == len(value) else ()


def parse_navi_lane(value) -> NaviLane | None:
  if not isinstance(value, dict):
    return None
  count = _int(value.get('count'), 1, MAX_LANES)
  if count is None:
    return None
  distance = _int(value.get('distanceM'), 0, 100000)
  turn_code = _int(value.get('turnCode'), *INT32)
  road_category = _int(value.get('roadCategory'), *INT32)
  return NaviLane(count, -1 if distance is None else distance, _int(value.get('currentLane'), *INT32),
                  -1 if turn_code is None else turn_code, -1 if road_category is None else road_category,
                  value.get('visible') is True, value.get('lanePlay') is True,
                  _int_list(value.get('available'), count), _int_list(value.get('turnInfo'), count),
                  _int_list(value.get('etcInfo'), count))


def navi_lane_state(guidance, age_s: float = 0.0) -> NaviLaneState | None:
  """TMAP lane guidance from Navdy's laneFeedback lanes, or None when this TMAP build does not export lanes."""
  if not isinstance(guidance, dict) or guidance.get('laneExport') != 1 or type(guidance.get('laneExport')) is not int:
    return None
  ahead = guidance.get('aheadLanes')
  items = ahead[:MAX_AHEAD] if isinstance(ahead, list) else []
  parsed = tuple(lane for lane in (parse_navi_lane(item) for item in items) if lane is not None)
  return NaviLaneState(parse_navi_lane(guidance.get('lane')), parsed, max(0.0, float(age_s)))


def camera_left_lane(own_left: int, second_type: int, second_quality: int) -> int:
  """1 or 2 (lane from the left) from the camera line rule, 0 when it does not apply."""
  if second_quality != SECOND_LINE_QUALITY:
    return 0
  if own_left == 1 and second_type in (2, 6):
    return 1
  if own_left == 0 and second_type == 1:
    return 2
  return 0


def edge_right_lanes(valid: bool, edge_m: float) -> int:
  """Lanes to the right of ours from the radar right road edge: 0..2, 3 for three or more, -1 unknown."""
  if not valid or not math.isfinite(edge_m) or edge_m >= 0:
    return -1
  distance = -edge_m
  return next((lanes for lanes, limit in enumerate(EDGE_LANE_LIMITS_M) if distance < limit), len(EDGE_LANE_LIMITS_M))


class _Vote:
  """Majority over the last VOTE_WINDOW_S, one vote per CAN observation (keyed by its receive time)."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.samples = deque()
    self.last_key = 0

  def add(self, now: float, key: int, value: int | None) -> int | None:
    if self.samples and now - self.samples[-1][0] > VOTE_HOLD_S:
      self.samples.clear()   # unknown again: a new observation starts a new vote, it does not revive old ones
    if key > 0 and key != self.last_key:
      self.last_key = key
      if value is not None:
        self.samples.append((now, value))
    while self.samples and not 0 <= now - self.samples[0][0] <= VOTE_WINDOW_S:
      self.samples.popleft()
    if len(self.samples) < VOTE_MIN_SAMPLES or now - self.samples[-1][0] > VOTE_HOLD_S:
      return None
    winner, votes = Counter(value for _, value in self.samples).most_common(1)[0]
    return winner if votes >= VOTE_MIN_SHARE * len(self.samples) else None


class LaneIndexEstimator:
  def __init__(self):
    self.left = _Vote()
    self.right = _Vote()

  def update(self, now: float, car_state, navi: NaviLaneState | None) -> LaneEstimate:
    """navi is None when the TMAP build does not export lanes (or Navdy guidance is not fresh)."""
    markings = getattr(car_state, 'stockLaneMarkings', None)
    context = getattr(car_state, 'laneContext', None)
    if not getattr(context, 'valid', False):
      # Unsupported car, no carState or invalid CAN: nothing seen before counts any more.
      self.left.reset()
      self.right.reset()
      left = right = None
      camera, edge = 0, -1
    else:
      own_left = markings.left if getattr(markings, 'supported', False) else -1
      camera = camera_left_lane(own_left, context.secondLeftType, context.secondLeftQuality)
      edge = edge_right_lanes(context.rightRoadEdgeValid, context.rightRoadEdgeM)
      left = self.left.add(now, context.secondLeftMonoTime, camera or None)
      right = self.right.add(now, context.rightRoadEdgeMonoTime, edge if edge >= 0 else None)

    lane = navi.current if navi is not None else None
    count = lane.count if lane is not None and lane.visible and 0 <= lane.distance_m <= NAVI_NEAR_M else None
    exact_right = right is not None and right < len(EDGE_LANE_LIMITS_M)

    # Each sensor alone has to fit in TMAP's count; both together have to make it (or reach it for "3 or more").
    conflict = False
    if count is not None:
      conflict = (left is not None and left > count) or (right is not None and right + 1 > count)
      if left is not None and right is not None:
        conflict = conflict or (left + right != count if exact_right else left + right > count)
    agreement = -1 if conflict else 1 if count is not None and left is not None and right is not None else 0
    navi_ok = count is not None and not conflict

    lane_from_left, left_source = (left, 'camera') if left is not None else (0, '')
    if not lane_from_left and navi_ok and exact_right:
      lane_from_left, left_source = count - right, 'navi+edge'
    lane_from_right, right_source = (right + 1, 'edge') if exact_right else (0, '')
    if not lane_from_right and navi_ok and left is not None:
      lane_from_right, right_source = count - left + 1, 'navi+camera'
    if left is not None and exact_right:
      total = left + right
    else:
      total = count if navi_ok else 0
    return LaneEstimate(lane_from_left, lane_from_right, total, left_source, right_source, agreement, camera, edge,
                        navi is not None, navi)


def _fill_navi_lane(builder, lane: NaviLane) -> None:
  builder.count = lane.count
  builder.distanceM = lane.distance_m
  builder.hasCurrentLane = lane.current_lane is not None
  builder.currentLane = lane.current_lane if lane.current_lane is not None else 0
  builder.turnCode = lane.turn_code
  builder.roadCategory = lane.road_category
  builder.visible = lane.visible
  builder.lanePlay = lane.lane_play
  builder.available = list(lane.available)
  builder.turnInfo = list(lane.turn_info)
  builder.etcInfo = list(lane.etc_info)


def fill_lane_estimate(builder, estimate: LaneEstimate | None) -> None:
  if estimate is None:
    builder.edgeRightLanes = -1
    return
  builder.laneFromLeft = estimate.lane_from_left
  builder.laneFromRight = estimate.lane_from_right
  builder.laneCount = estimate.lane_count
  builder.leftSource = estimate.left_source
  builder.rightSource = estimate.right_source
  builder.agreement = estimate.agreement
  builder.cameraLeftLane = estimate.camera_left_lane
  builder.edgeRightLanes = estimate.edge_right_lanes
  builder.naviExport = estimate.navi_export
  navi = estimate.navi
  builder.naviPresent = navi is not None and navi.current is not None
  if navi is not None and navi.current is not None:
    _fill_navi_lane(builder.navi, navi.current)
  if navi is not None and navi.ahead:
    ahead = builder.init('naviAhead', len(navi.ahead))
    for index, lane in enumerate(navi.ahead):
      _fill_navi_lane(ahead[index], lane)
