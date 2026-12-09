"""GuidanceState against the HUD's own NavigationFeedbackTest (v157) and LaneFeedbackTests (v194) cases."""
import json
import re

from openpilot.selfdrive.navdy.phone_hud import GuidanceState

WALL = 1_790_000_000_000


def guidance(**extra):
  root = {'active': True, 'primaryType': 12, 'primaryDistanceMeters': 0, 'secondaryType': 0,
          'secondaryDistanceMeters': 0, 'remainingDistanceMeters': 0, 'remainingTimeSeconds': 0,
          'roadName': 'Road "A" \\ \t 한글 🚗', 'opaque': {'keep': 'unchanged'}}
  root.update(extra)
  return root


def text(value):
  return json.dumps(value, ensure_ascii=False)


def signal(remain, observed, lamp, extra):
  return text(guidance(extra=extra, trafficSignal={'visible': True, 'red': lamp == 0, 'left': lamp == 1,
                                                   'green': lamp == 2, 'remainingSeconds': remain,
                                                   'observedAtMs': observed}))


def feedback(state, now):
  value = state.feedback(now)
  assert value is not None, f'expected feedback at {now}'
  assert type(value['validForMs']) is int and 0 <= value['validForMs'] <= 4000
  return value


def test_freshness_sequence_and_ttl():
  state = GuidanceState()
  assert state.feedback(0) is None
  payload = ' ' + text(guidance()) + ' '
  state.accept(payload, 1000, WALL)
  first = feedback(state, 1000)
  assert first['version'] == 1 and first['sequence'] == 1
  assert re.fullmatch(r'[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}', first['session'])
  assert first['guidance'] == guidance()
  for i in range(0, 4001, 100):
    value = feedback(state, 1000 + i)
    assert (value['ageMs'], value['validForMs'], value['sequence']) == (i, 4000 - i, 1)
  state.accept(payload, 4999, WALL + 3999)
  assert feedback(state, 5000)['ageMs'] == 4000, 'a duplicate does not renew the age'
  assert feedback(state, 5000)['validForMs'] == 0
  assert state.feedback(5001) is None
  state.accept(payload, 6000, WALL + 5000)
  assert state.feedback(6000) is None, 'an expired duplicate cannot come back'
  state.accept(text(guidance(roadName='new')), 7000, WALL + 6000)
  assert feedback(state, 7000)['sequence'] == 2
  state.accept('{"active":false,"provider":""}', 7100, WALL + 6100)
  clear = feedback(state, 7100)
  assert clear['guidance']['active'] is False and clear['sequence'] == 3 and clear['validForMs'] == 4000
  assert state.feedback(7099) is None, 'a clock running backwards expires the snapshot'
  assert state.feedback(7101) is None
  restarted = GuidanceState()
  restarted.accept(payload, 1, WALL)
  assert feedback(restarted, 1)['session'] != first['session']


def test_signal_age_bounds_the_snapshot():
  for lamp in range(3):
    state = GuidanceState()
    state.accept(signal(20, WALL - 1000, lamp, 'first'), 1000, WALL)
    assert feedback(state, 1000)['validForMs'] == 1500
    assert feedback(state, 2500)['guidance']['trafficSignal']['observedAtMs'] == WALL - 1000
    assert state.feedback(2501) is None
  state = GuidanceState()
  state.accept(signal(20, WALL - 2501, 0, 'old'), 100, WALL)
  assert state.feedback(100) is None
  state.accept(signal(20, WALL + 2001, 0, 'future'), 200, WALL)
  assert state.feedback(200) is None
  state = GuidanceState()
  state.accept(signal(20, WALL + 2000, 0, 'skew'), 100, WALL)
  assert feedback(state, 100)['validForMs'] == 2500
  assert state.feedback(2600) is not None and state.feedback(2601) is None

  state = GuidanceState()
  state.accept(signal(20, WALL, 0, 'a'), 1000, WALL)
  state.accept(signal(20, WALL + 2400, 0, 'b'), 3400, WALL + 2400)
  assert feedback(state, 3400)['ageMs'] == 0 and feedback(state, 3400)['validForMs'] == 100, 'frozen countdown'
  assert state.feedback(3500) is not None and state.feedback(3501) is None
  state.accept(signal(19, WALL + 2600, 0, 'c'), 3600, WALL + 2600)
  assert state.feedback(3600) is not None
  state.accept(signal(18, WALL + 2600, 0, 'd'), 5000, WALL + 1000)
  assert state.feedback(6100) is not None and state.feedback(6101) is None, 'same stamp keeps its monotonic age'
  state.accept('{"active":false,"trafficSignal":{"observedAtMs":1}}', 6200, WALL)
  assert feedback(state, 6200)['guidance']['active'] is False
  state.accept(text(guidance()), 6300, WALL)
  assert state.feedback(10300) is not None


def test_malformed_input_clears_only_the_relay():
  state = GuidanceState()
  state.accept(text(guidance()), 1000, WALL)
  for bad in ('{"active":true}', '{"active":"yes"}', '[1]', '{"active":true,"active":false}', 'x',
              text(guidance(primaryType=1.5)), text(guidance(roadName=7)), text(guidance(remainingTimeSeconds=-1)),
              '{"active":false}\n', '{"active":false,"v":NaN}', '{"active":false,"p":"' + 'x' * 16400 + '"}'):
    state.accept(text(guidance()), 1000, WALL)
    state.last_payload = None
    state.accept(text(guidance()), 1000, WALL)
    assert state.feedback(1000) is not None
    state.accept(bad, 1001, WALL)
    assert state.feedback(1001) is None, bad[:40]
  inactive = GuidanceState()
  inactive.accept('{"active":false}', 1, WALL)
  assert feedback(inactive, 1)['guidance'] == {'active': False}


def test_lanes_leave_the_guidance_with_their_own_sequence():
  state = GuidanceState()
  lanes = {'laneExport': {'count': 3, 'recommended': [1]}, 'lane': [0, 1, 0], 'aheadLanes': []}
  state.accept(text({**guidance(), **lanes}), 1000, WALL)
  value = feedback(state, 1000)
  assert value['guidance'] == guidance(), 'the guidance is exactly what it is without lanes'
  lane = state.lane_feedback(1000)
  assert lane['sequence'] == 1 and lane['lanes'] == {**lanes, 'active': True} and lane['session'] == value['session']
  # Only the lanes change: a new lane observation, not a new guidance observation.
  state.accept(text({**guidance(), **lanes, 'lane': [1, 1, 0]}), 1500, WALL + 500)
  assert feedback(state, 1500)['sequence'] == 1 and feedback(state, 1500)['ageMs'] == 500
  assert state.lane_feedback(1500)['sequence'] == 2 and state.lane_feedback(1500)['ageMs'] == 0
  # The same lanes again change nothing.
  state.accept(text({**guidance(), **lanes, 'lane': [1, 1, 0]}), 1600, WALL + 600)
  assert state.lane_feedback(1600)['sequence'] == 2
  # Guidance without lanes drops them.
  state.accept(text(guidance(roadName='next')), 1700, WALL + 700)
  assert state.lane_feedback(1700) is None and feedback(state, 1700)['sequence'] == 2
  # Lanes deeper than 8 levels are dropped, the guidance stays.
  deep = {'lane': [[[[[[[[[1]]]]]]]]]}
  state.accept(text({**guidance(roadName='deep'), **deep}), 1800, WALL + 800)
  assert state.lane_feedback(1800) is None and feedback(state, 1800)['sequence'] == 3
  assert state.lane_feedback(5801) is None
