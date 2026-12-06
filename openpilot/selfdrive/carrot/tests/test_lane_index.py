from itertools import count as counter
from pathlib import Path
from types import SimpleNamespace

import capnp
import pytest

from openpilot.selfdrive.carrot.lane_index import (
  LaneIndexEstimator, NaviLane, NaviLaneState, camera_left_lane, edge_right_lanes, fill_lane_estimate,
  navi_lane_state, parse_navi_lane, through_lanes,
)

# What tmap-1184-navdy12-lane3 (LaneExport) adds to the Navdy guidance JSON.
GUIDANCE = {
  'active': True, 'primaryType': 12, 'laneExport': 1,
  'lane': {'count': 3, 'distanceM': 240, 'currentLane': 2, 'turnCode': 12, 'roadCategory': 6, 'visible': True,
           'lanePlay': False, 'available': [0, 1, 1], 'turnInfo': [1, 1, 4]},
  'aheadLanes': [{'count': 4, 'distanceM': 610, 'turnCode': 12, 'roadCategory': 6, 'visible': True,
                  'lanePlay': False, 'available': [1, 1, 0, 0], 'turnInfo': [1, 1, 4, 4]}],
}
KEYS = counter(1)


def navi(count=3, distance=240, visible=True):
  return navi_lane_state(dict(GUIDANCE, lane=dict(GUIDANCE['lane'], count=count, distanceM=distance, visible=visible,
                                                  available=[1] * count, turnInfo=[1] * count)))


LEFT_POCKET, RIGHT_POCKET = 1 << 12, 2 << 12


def naver(etc_info, distance=180):
  """What the Navdy-edition Naver Map sends (no currentLane, aheadLanes; its pockets in etcInfo)."""
  count = len(etc_info)
  return navi_lane_state({'active': True, 'laneExport': 1,
                          'lane': {'count': count, 'distanceM': distance, 'turnCode': 2, 'roadCategory': 0,
                                   'visible': True, 'lanePlay': False, 'available': [0] * count,
                                   'turnInfo': [1] * count, 'etcInfo': list(etc_info), 'provider': 'naver'}})


def car_state(own_left=1, second_left=(2, 127), right_edge=-6.1, valid=True, new=True):
  """carState as card fills it; new=False repeats the previous CAN observation (same receive times)."""
  key = next(KEYS) if new else 0
  markings = SimpleNamespace(supported=True, left=own_left, right=0)
  context = SimpleNamespace(valid=valid, secondLeftType=second_left[0], secondLeftQuality=second_left[1],
                            rightRoadEdgeValid=right_edge is not None,
                            rightRoadEdgeM=right_edge if right_edge is not None else 0.0,
                            secondLeftMonoTime=key, rightRoadEdgeMonoTime=key)
  return SimpleNamespace(stockLaneMarkings=markings, laneContext=context)


def run(estimator, navi_state=None, seconds=1.0, start=0.0, **state):
  """20 Hz like carrot_serv, a new CAN observation every tick."""
  result = None
  for step in range(round(seconds * 20)):
    result = estimator.update(start + step * 0.05, car_state(**state), navi_state)
  return result


def test_parse_lane_export():
  state = navi_lane_state(GUIDANCE, 0.4)
  assert state.current == NaviLane(3, 240, 2, 12, 6, True, False, (0, 1, 1), (1, 1, 4), ())
  assert [lane.count for lane in state.ahead] == [4] and state.ahead[0].current_lane is None
  assert state.age_s == 0.4


@pytest.mark.parametrize('guidance', [
  {'active': True},                                    # TMAP build without lane export
  {'active': True, 'laneExport': True, 'lane': None},  # bool is not the version
  {'active': True, 'laneExport': 2, 'lane': None},     # unknown version
  None,
])
def test_no_export(guidance):
  assert navi_lane_state(guidance) is None


@pytest.mark.parametrize('lane', [
  None, {}, {'count': 0}, {'count': 17}, {'count': True}, {'count': 2.0}, [], 'x',
])
def test_bad_lane_is_none(lane):
  assert parse_navi_lane(lane) is None
  assert navi_lane_state({'laneExport': 1, 'lane': lane}).current is None


def test_raw_values_are_kept_and_bad_optional_fields_dropped():
  lane = parse_navi_lane({'count': 2, 'distanceM': -1, 'currentLane': 8, 'available': [1, 'x'],
                          'turnInfo': [1, 2, 3], 'visible': 1, 'etcInfo': [True, 1], 'turnCode': -2**31})
  assert lane == NaviLane(2, -1, 8, -2**31, -1, False, False, (), (), ())
  assert parse_navi_lane({'count': 3, 'available': [-2**31, 1, 1]}).available == (-2**31, 1, 1)
  assert parse_navi_lane({'count': 3, 'currentLane': 2**31}).current_lane is None


@pytest.mark.parametrize('own_left,second,expected', [
  (1, (2, 127), 1), (1, (6, 127), 1), (0, (1, 127), 2),
  (1, (2, 42), 0), (1, (1, 127), 0), (0, (2, 127), 0), (-1, (2, 127), 0), (1, (5, 127), 0),
])
def test_camera_rule(own_left, second, expected):
  assert camera_left_lane(own_left, *second) == expected


@pytest.mark.parametrize('edge_m,expected', [
  (-1.7, 0), (-3.99, 0), (-4.0, 1), (-7.4, 1), (-7.5, 2), (-10.4, 2), (-10.5, 3), (-12.8, 3), (0.5, -1),
  (float('nan'), -1),
])
def test_edge_rule(edge_m, expected):
  assert edge_right_lanes(True, edge_m) == expected
  assert edge_right_lanes(False, edge_m) == -1


def test_camera_edge_and_tmap_agree():
  result = run(LaneIndexEstimator(), navi(), own_left=1, second_left=(2, 127), right_edge=-8.0)
  assert (result.lane_from_left, result.left_source) == (1, 'camera')
  assert (result.lane_from_right, result.right_source) == (3, 'edge')
  assert result.lane_count == 3 and result.agreement == 1
  assert (result.camera_left_lane, result.edge_right_lanes) == (1, 2)
  assert result.navi_export and result.navi.current.count == 3


def test_both_sensors_against_tmap():
  result = run(LaneIndexEstimator(), navi(), own_left=1, right_edge=-5.0)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (1, 2, 2, -1)


def test_tmap_fills_the_side_the_car_cannot_see():
  edge_only = run(LaneIndexEstimator(), navi(), own_left=-1, right_edge=-5.0)
  assert (edge_only.lane_from_left, edge_only.left_source) == (2, 'navi+edge')
  assert (edge_only.lane_from_right, edge_only.lane_count, edge_only.agreement) == (2, 3, 0)
  camera_only = run(LaneIndexEstimator(), navi(), own_left=0, second_left=(1, 127), right_edge=None)
  assert (camera_only.lane_from_left, camera_only.lane_from_right, camera_only.right_source) == (2, 2, 'navi+camera')


def test_one_sensor_against_tmap_is_a_conflict():
  # Camera lane 2 from the left but TMAP says one lane: nothing is filled from TMAP, nothing counted.
  result = run(LaneIndexEstimator(), navi(count=1, distance=130), own_left=0, second_left=(1, 127), right_edge=None)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (2, 0, 0, -1)
  # Two lanes to our right but TMAP says two lanes in all.
  result = run(LaneIndexEstimator(), navi(count=2, distance=130), own_left=-1, right_edge=-8.0)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (0, 3, 0, -1)


def test_three_or_more_lanes_right_is_a_lower_bound():
  # Camera lane 2 and "3 or more" to the right needs at least 5 lanes; TMAP's 3 conflicts and is not counted.
  result = run(LaneIndexEstimator(), navi(count=3, distance=130), own_left=0, second_left=(1, 127), right_edge=-11.0)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (2, 0, 0, -1)
  assert result.edge_right_lanes == 3
  result = run(LaneIndexEstimator(), navi(count=5), own_left=1, right_edge=-11.0)
  assert (result.lane_from_right, result.right_source, result.lane_count, result.agreement) == (5, 'navi+camera', 5, 1)
  assert run(LaneIndexEstimator(), own_left=1, right_edge=-11.0).lane_from_right == 0   # no TMAP


@pytest.mark.parametrize('state', [navi(distance=900), navi(visible=False), navi(distance=99), navi(distance=0)])
def test_tmap_far_hidden_or_too_close_is_not_combined(state):
  # Closer than 100 m the turn pockets open and the car may be in one (12/06 drive)
  result = run(LaneIndexEstimator(), state, own_left=-1, right_edge=-5.0)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (0, 2, 0, 0)
  assert result.navi.current.count == 3 and result.navi_through_lanes == 0


@pytest.mark.parametrize('distance, combined', [(100, True), (300, True), (301, False)])
def test_navi_is_combined_100_to_300_m_before_its_point(distance, combined):
  result = run(LaneIndexEstimator(), navi(distance=distance), own_left=-1, right_edge=-5.0)
  assert (result.left_source == 'navi+edge') == combined
  assert result.navi_through_lanes == (3 if combined else 0)


def test_naver_provider_and_pockets_are_read():
  state = naver([LEFT_POCKET, 0, 0, 2 | RIGHT_POCKET])
  assert state.current.provider == 'naver' and state.current.current_lane is None
  assert state.current.etc_info == (LEFT_POCKET, 0, 0, 2 | RIGHT_POCKET)
  assert navi_lane_state(GUIDANCE).current.provider == ''   # TMAP lane4 sends none


@pytest.mark.parametrize('provider', ['NAVER', 'naver!', 'x' * 17, '', 5, None, ['naver']])
def test_a_bad_provider_is_dropped(provider):
  assert parse_navi_lane({'count': 2, 'provider': provider}).provider == ''


@pytest.mark.parametrize('etc_info, through', [
  ((0, 0, 0), 3),
  ((LEFT_POCKET, LEFT_POCKET, 0, 0, RIGHT_POCKET), 2),   # 12/06: two left-turn pockets and a right-turn pocket
  ((0, LEFT_POCKET, 0), 3),                             # a pocket in the middle is not taken off
  ((RIGHT_POCKET, 0, LEFT_POCKET), 3),                  # nor one on the wrong side
  ((2, LEFT_POCKET, 0, 0), 4),                          # a bus lane before the pocket: as sent
  ((LEFT_POCKET, RIGHT_POCKET), 0),                     # nothing goes through: navi is not combined
  ((LEFT_POCKET | 128, 1 | (7 << 12), 0), 2),           # other bits do not matter
])
def test_naver_through_lanes(etc_info, through):
  assert through_lanes(naver(etc_info).current) == through


def test_through_lanes_are_naver_only():
  pockets = (LEFT_POCKET, 0, 0)
  assert through_lanes(NaviLane(3, etc_info=pockets)) == 3                       # TMAP's etcInfo means something else
  assert through_lanes(NaviLane(3, etc_info=pockets[:2], provider='naver')) == 3  # not one per lane


def test_naver_pockets_are_not_lanes_the_car_is_between():
  # 12/06 drive: camera lane 1, one lane to the right, Naver 4 lanes with a left- and a right-turn pocket at the
  # intersection 180 m ahead. The full count conflicted with the sensors; the 2 through lanes agree.
  result = run(LaneIndexEstimator(), naver([LEFT_POCKET, 0, 0, RIGHT_POCKET]), own_left=1, right_edge=-5.0)
  assert (result.lane_from_left, result.lane_from_right, result.lane_count, result.agreement) == (1, 2, 2, 1)
  assert result.navi_through_lanes == 2
  # The side the camera cannot see is filled from the through lanes, not the full count
  result = run(LaneIndexEstimator(), naver([LEFT_POCKET, LEFT_POCKET, 0, 0, 0]), own_left=-1, right_edge=-5.0)
  assert (result.lane_from_left, result.left_source, result.lane_count) == (2, 'navi+edge', 3)
  result = run(LaneIndexEstimator(), naver([LEFT_POCKET, RIGHT_POCKET]), own_left=-1, right_edge=-5.0)
  assert (result.left_source, result.lane_count, result.navi_through_lanes) == ('', 0, 0)


def test_vote_needs_observations_and_a_majority():
  estimator = LaneIndexEstimator()
  assert run(estimator, seconds=0.2, right_edge=-5.0).lane_from_right == 0   # 4 observations
  assert run(estimator, seconds=0.05, start=0.2, right_edge=-5.0).lane_from_right == 2
  # One frame of a different value does not flip it; a lasting change does.
  assert estimator.update(0.3, car_state(right_edge=-8.0), None).lane_from_right == 2
  assert run(estimator, seconds=3.0, start=0.35, right_edge=-8.0).lane_from_right == 3


def test_one_observation_is_one_vote():
  estimator = LaneIndexEstimator()
  estimator.update(0.0, car_state(right_edge=-5.0), None)
  # card keeps publishing the same 0x47E sample for a while: still one vote.
  assert run(estimator, seconds=0.4, start=0.05, right_edge=-5.0, new=False).lane_from_right == 0


def test_votes_stop_counting_without_new_observations():
  estimator = LaneIndexEstimator()
  assert run(estimator, seconds=1.0, own_left=1, right_edge=-5.0).lane_from_right == 2
  # Frames stop (stale values keep the old receive time): unknown 1 s after the last vote.
  assert estimator.update(1.9, car_state(own_left=1, right_edge=-5.0, new=False), None).lane_from_right == 2
  stale = estimator.update(2.1, car_state(own_left=1, right_edge=-5.0, new=False), navi())
  assert (stale.lane_from_left, stale.lane_from_right, stale.agreement) == (0, 0, 0)
  # Observations that no longer give a value also run out.
  estimator = LaneIndexEstimator()
  run(estimator, seconds=1.0, right_edge=-5.0)
  assert run(estimator, seconds=1.1, start=1.0, right_edge=None).lane_from_right == 0


def test_expired_votes_do_not_come_back():
  estimator = LaneIndexEstimator()
  run(estimator, seconds=0.25, start=1.0, own_left=1, right_edge=-5.0)   # 5 observations: lane 1, 1 to the right
  assert estimator.update(2.3, car_state(own_left=1, right_edge=-5.0, new=False), None).lane_from_right == 0
  # One new, different observation must not bring back the old majority.
  result = estimator.update(2.35, car_state(own_left=0, second_left=(1, 127), right_edge=-8.0), None)
  assert (result.lane_from_left, result.lane_from_right) == (0, 0)
  result = run(estimator, seconds=0.25, start=2.4, own_left=0, second_left=(1, 127), right_edge=-8.0)
  assert (result.lane_from_left, result.lane_from_right) == (2, 3)


def test_invalid_or_missing_car_state_forgets_votes_at_once():
  estimator = LaneIndexEstimator()
  run(estimator, seconds=1.0, own_left=1, right_edge=-5.0)
  result = estimator.update(1.0, None, navi(count=2))
  assert (result.lane_from_left, result.lane_from_right, result.agreement, result.lane_count) == (0, 0, 0, 2)
  assert run(estimator, seconds=0.2, start=1.05, own_left=1, right_edge=-5.0).lane_from_right == 0   # starts over
  run(estimator, seconds=1.0, start=1.25, own_left=1, right_edge=-5.0)
  result = estimator.update(2.3, car_state(valid=False), None)
  assert (result.lane_from_left, result.lane_from_right, result.camera_left_lane, result.edge_right_lanes) == (0, 0, 0, -1)
  assert not result.navi_export


@pytest.fixture(scope='module')
def custom():
  base = Path(__file__).resolve().parents[3] / 'cereal'
  # Own parser: another test module may already hold these schema ids in the global loader.
  return capnp.SchemaParser().load(str(base / 'custom.capnp'), imports=[str(base), str(base / 'include')])


def test_fill_carrot_man(custom):
  message = custom.CarrotMan.new_message()
  assert message.laneEstimate.edgeRightLanes == -1
  fill_lane_estimate(message.laneEstimate, run(LaneIndexEstimator(), navi(), own_left=1, right_edge=-8.0))
  value = message.as_reader().laneEstimate
  assert (value.laneFromLeft, value.laneFromRight, value.laneCount, value.agreement) == (1, 3, 3, 1)
  assert (value.leftSource, value.rightSource, value.cameraLeftLane, value.edgeRightLanes) == ('camera', 'edge', 1, 2)
  assert value.naviExport and value.naviPresent
  assert (value.navi.count, value.navi.distanceM, value.navi.currentLane, value.navi.hasCurrentLane) == (3, 240, 2, True)
  assert list(value.navi.available) == [1, 1, 1] and list(value.navi.turnInfo) == [1, 1, 1]
  assert [(lane.count, lane.hasCurrentLane) for lane in value.naviAhead] == [(4, False)]
  assert value.navi.provider == '' and value.naviThroughLanes == 3

  message = custom.CarrotMan.new_message()
  fill_lane_estimate(message.laneEstimate, run(LaneIndexEstimator(), naver([LEFT_POCKET, 0, 0]), own_left=1,
                                               right_edge=-5.0))
  value = message.as_reader().laneEstimate
  assert (value.navi.provider, value.navi.count, value.naviThroughLanes, value.navi.hasCurrentLane) == ('naver', 3, 2, False)

  empty = custom.CarrotMan.new_message()
  fill_lane_estimate(empty.laneEstimate, run(LaneIndexEstimator(), NaviLaneState(None)))
  value = empty.as_reader().laneEstimate
  assert value.naviExport and not value.naviPresent and len(value.naviAhead) == 0
  fill_lane_estimate(empty.laneEstimate, None)
  assert empty.laneEstimate.edgeRightLanes == -1


def test_reinit_clears_a_half_written_estimate(custom):
  # carrot_serv calls init('laneEstimate') when filling fails part way.
  message = custom.CarrotMan.new_message()
  message.laneEstimate.laneFromLeft = 2
  message.laneEstimate.leftSource = 'camera'
  message.init('laneEstimate')
  value = message.as_reader().laneEstimate
  assert (value.laneFromLeft, value.leftSource, value.edgeRightLanes) == (0, '', -1)
