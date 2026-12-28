from copy import deepcopy

import pytest

from openpilot.selfdrive.navdy.navigation import FeedbackTracker
from openpilot.selfdrive.navdy.tests.test_navigation import packet


def section_packet(sequence=1, **fields):
  value = packet(sequence)
  value['navigationFeedback']['validForMs'] = 4000
  value['navigationFeedback']['guidance']['section'] = {
    'version': 1, 'session': 'phone-section', 'sequence': sequence, 'ageMs': 0,
    'active': True, 'limitKph': 110, 'distanceM': 7899, 'offRoute': False, 'suspended': False, **fields,
  }
  return value


def test_section_and_point_camera_survive_independently():
  tracker = FeedbackTracker()
  for i, kind in enumerate(('section', 'mobile', 'fixed', 'mobile')):
    value = section_packet(i + 1)
    value['cameraType'] = kind
    assert tracker.accept(value, 10 + i * .2, 10 + i * .2)
    state = tracker.snapshot(10 + i * .2)
    assert state.speed.section_active
    assert (state.speed.section_speed_limit_kph, state.speed.section_remaining_distance_m) == (110, 7899)
    assert state.speed.sdi_present == (kind != 'section')


def test_new_observations_renew_lifetime_but_not_distance_sequence():
  tracker = FeedbackTracker()
  for i in range(40):
    tracker.accept(section_packet(i + 1), 10 + i, 10 + i)
    state = tracker.snapshot(10 + i)
    assert state.speed.section_active
    assert state.speed.sequence == 1


def test_source_and_relay_age_are_added_and_duplicates_cannot_renew():
  tracker = FeedbackTracker()
  value = section_packet(ageMs=2000)
  value['navigationFeedback']['ageMs'] = 1000
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10.99).speed.section_active
  for now in (10.5, 11, 11.5):
    replay = section_packet(sequence=1)
    replay['navigationFeedback']['sequence'] = int(now * 100)
    tracker.accept(replay, now, now)
  assert not tracker.snapshot(11.5).speed.section_active


@pytest.mark.parametrize('age,active', [(3999, True), (4000, False), (4001, False)])
def test_source_age_boundary(age, active):
  tracker = FeedbackTracker()
  tracker.accept(section_packet(ageMs=age), 10, 10)
  assert tracker.snapshot(10).speed.section_active == active


@pytest.mark.parametrize('change', [
  {'active': False}, {'active': 1}, {'suspended': True}, {'offRoute': True}, {'distanceM': 0},
  {'distanceM': -1}, {'distanceM': True}, {'distanceM': 100001}, {'distanceM': float('nan')},
  {'limitKph': 0}, {'limitKph': True}, {'limitKph': 141}, {'limitKph': '110'}, {'limitKph': 110.0}, {'distanceM': 7899.0},
  {'version': True}, {'sequence': True}, {'ageMs': -1}, {'ageMs': float('inf')}, {'session': ''},
])
def test_bad_or_inactive_source_clears_without_legacy_revival(change):
  tracker = FeedbackTracker()
  value = section_packet()
  value['cameraType'] = 'section'
  tracker.accept(value, 10, 10)
  assert tracker.snapshot(10).speed.section_active
  value = section_packet(2)
  value['navigationFeedback']['guidance']['section'].update(change)
  value['cameraType'] = 'section'
  tracker.accept(value, 10.5, 10.5)
  state = tracker.snapshot(10.5)
  assert not state.speed.section_active and not state.speed.sdi_present


@pytest.mark.parametrize('clear', ['null', 'missing', 'guidance_stop', 'guidance_expiry', 'link_expiry', 'relay_restart'])
def test_clear_propagates_to_speed_sequence_and_cannot_replay(clear):
  tracker = FeedbackTracker()
  value = section_packet()
  value['cameraType'] = 'section'
  tracker.accept(value, 10, 10)
  sequence = tracker.snapshot(10).speed.sequence
  newer = deepcopy(value)
  newer['navigationFeedback']['sequence'] += 1
  if clear == 'null':
    newer['navigationFeedback']['guidance']['section'] = None
  elif clear == 'missing':
    newer['navigationFeedback']['guidance'].pop('section')
  elif clear == 'guidance_stop':
    newer['navigationFeedback']['guidance']['active'] = False
  elif clear == 'relay_restart':
    newer['navigationFeedback']['session'] = 'new-hud'
  elif clear == 'guidance_expiry':
    newer['navigationFeedback']['validForMs'] = 0
  else:
    assert tracker.snapshot(12) is None
  tracker.accept(newer, 12.1 if clear == 'link_expiry' else 10.5, 12.1 if clear == 'link_expiry' else 10.5)
  state = tracker.snapshot(12.1 if clear == 'link_expiry' else 10.5)
  assert not state.speed.section_active and not state.speed.sdi_present
  assert state.speed.sequence > sequence


def test_old_or_retired_generation_never_replaces_current_section():
  tracker = FeedbackTracker()
  tracker.accept(section_packet(5), 10, 10)
  old = section_packet(4, limitKph=40)
  old['navigationFeedback']['sequence'] = 6
  tracker.accept(old, 10.1, 10.1)
  assert tracker.snapshot(10.1).speed.section_speed_limit_kph == 110
  current = section_packet(1, session='new-phone', limitKph=100)
  current['navigationFeedback']['sequence'] = 7
  tracker.accept(current, 10.2, 10.2)
  assert tracker.snapshot(10.2).speed.section_speed_limit_kph == 100
  old['navigationFeedback']['sequence'] = 8
  tracker.accept(old, 10.3, 10.3)
  assert tracker.snapshot(10.3).speed.section_speed_limit_kph == 100


def test_long_section_is_not_restricted_to_point_camera_distance_bound():
  tracker = FeedbackTracker()
  tracker.accept(section_packet(distanceM=15000), 10, 10)
  assert tracker.snapshot(10).speed.section_remaining_distance_m == 15000


def test_old_phone_legacy_section_remains_compatible():
  tracker = FeedbackTracker()
  value = packet()
  value['cameraType'] = 'section'
  tracker.accept(value, 10, 10)
  state = tracker.snapshot(10)
  assert not state.speed.section_active
  assert state.speed.sdi_type == 4


def test_legacy_downgrade_requires_relay_session_change():
  tracker = FeedbackTracker()
  tracker.accept(section_packet(), 10, 10)
  value = packet(2)
  value['cameraType'] = 'section'
  tracker.accept(value, 10.1, 10.1)
  assert not tracker.snapshot(10.1).speed.sdi_present
  value['navigationFeedback']['session'] = 'restarted-hud-legacy-phone'
  tracker.accept(value, 10.2, 10.2)
  assert tracker.snapshot(10.2).speed.sdi_type == 4


@pytest.mark.parametrize('change,expected', [
  ('none', ''), ('suspended', ''), ('inactive', ''), ('expired', ''), ('missing', ''),
  ('offroute', 'off_route'), ('stopped', 'stopped'),
])
def test_section_end_reports_only_explicit_producer_evidence(change, expected):
  tracker = FeedbackTracker()
  tracker.accept(section_packet(1), 10, 10)
  value = section_packet(2)
  section = value['navigationFeedback']['guidance']['section']
  if change == 'suspended':
    section['suspended'] = True
  elif change == 'inactive':
    section['active'] = False
  elif change == 'expired':
    section['ageMs'] = 4000
  elif change == 'missing':
    del value['navigationFeedback']['guidance']['section']
  elif change == 'offroute':
    section['offRoute'] = True
  elif change == 'stopped':
    value['navigationFeedback']['guidance']['active'] = False
  tracker.accept(value, 10.1, 10.1)
  tracker.snapshot(10.1)
  assert tracker.section_end(10.1) == expected


def test_section_end_is_unknown_without_a_fresh_link_or_guidance():
  tracker = FeedbackTracker()
  value = section_packet(1)
  value['navigationFeedback']['guidance']['active'] = False
  tracker.accept(value, 10, 10)
  assert tracker.section_end(10) == 'stopped'
  assert tracker.section_end(12.5) == ''  # Link TTL exceeded: no evidence either way.


def test_off_route_flag_follows_the_latest_frame():
  tracker = FeedbackTracker()
  value = section_packet(1, offRoute=True)
  tracker.accept(value, 10, 10)
  assert tracker.section_end(10) == 'off_route'
  tracker.accept(section_packet(2), 10.1, 10.1)
  assert tracker.section_end(10.1) == ''


def tmap_packet(sequence=1, phase=2, distance=1500, limit=50, guided=True, relay=True):
  """TMAP 11.8.4 over Bluetooth: guidance.section stays inactive and only the camera notification tells the section."""
  value = section_packet(sequence, active=False, limitKph=0, distanceM=0)
  if not relay:
    del value['navigationFeedback']['guidance']['section']
  value['navigationFeedback']['guidance']['active'] = guided
  value.update(cameraType='section', cameraSource='trafficNotification', cameraSpeedKph=limit,
               cameraDistance=f'{distance / 1000:.1f}km' if distance >= 1000 else f'{distance} m',
               cameraSection={'phase': phase, 'distanceM': distance})
  return value


@pytest.mark.parametrize('phase', [2, 3])
@pytest.mark.parametrize('guided', [True, False])
@pytest.mark.parametrize('relay', [True, False])
def test_tmap_section_camera_inside_is_the_section(phase, guided, relay):
  tracker = FeedbackTracker()
  tracker.accept(tmap_packet(1, phase, 12345, guided=guided, relay=relay), 10, 10)
  speed = tracker.snapshot(10).speed
  assert speed.section_active and not speed.sdi_present
  assert (speed.section_speed_limit_kph, speed.section_remaining_distance_m) == (50, 12345)
  tracker.accept(tmap_packet(2, phase, 12320, guided=guided, relay=relay), 11, 11)
  newer = tracker.snapshot(11).speed
  assert newer.section_remaining_distance_m == 12320 and newer.sequence > speed.sequence
  assert newer.section_session_id == speed.section_session_id


def test_tmap_section_camera_ahead_is_the_start_camera():
  tracker = FeedbackTracker()
  tracker.accept(tmap_packet(1, 1, 600), 10, 10)
  speed = tracker.snapshot(10).speed
  assert not speed.section_active
  assert (speed.sdi_present, speed.sdi_type, speed.sdi_speed_limit_kph, speed.sdi_distance_m) == (True, 2, 50, 600)


def test_the_phones_own_section_wins_over_its_section_camera():
  tracker = FeedbackTracker()
  value = section_packet()
  value.update(cameraType='section', cameraSpeedKph=50, cameraDistance='900 m',
               cameraSection={'phase': 1, 'distanceM': 900})
  tracker.accept(value, 10, 10)
  speed = tracker.snapshot(10).speed
  assert (speed.section_active, speed.section_speed_limit_kph, speed.section_remaining_distance_m) == (True, 110, 7899)
  assert not speed.sdi_present


@pytest.mark.parametrize('bad', [
  None, 2, {}, {'phase': 0, 'distanceM': 100}, {'phase': 4, 'distanceM': 100}, {'phase': True, 'distanceM': 100},
  {'phase': 2}, {'phase': 2, 'distanceM': 0}, {'phase': 2, 'distanceM': 100001}, {'phase': 2, 'distanceM': 100.0},
])
def test_a_section_camera_without_a_valid_phase_is_still_dropped(bad):
  tracker = FeedbackTracker()
  value = tmap_packet()
  value['cameraSection'] = bad
  tracker.accept(value, 10, 10)
  speed = tracker.snapshot(10).speed
  assert not speed.section_active and not speed.sdi_present


@pytest.mark.parametrize('guided', [True, False])
def test_tmap_section_camera_end_and_guidance_stop(guided):
  tracker = FeedbackTracker()
  tracker.accept(tmap_packet(1, guided=guided), 10, 10)
  assert tracker.snapshot(10).speed.section_active
  value = tmap_packet(2, guided=False)
  value.update(cameraType='fixed', cameraSpeedKph=0, cameraDistance='')
  del value['cameraSection']
  tracker.accept(value, 10.1, 10.1)
  assert not tracker.snapshot(10.1).speed.section_active
  # A stopped route ends the section; a drive without a destination never had one to stop.
  assert tracker.section_end(10.1) == ('stopped' if guided else '')


def test_another_tmap_camera_does_not_end_the_section_it_covers():
  tracker = FeedbackTracker()
  other = {'cameraType': 'mobile', 'cameraSpeedKph': 50, 'cameraDistance': '300 m',
           'cameraSection': {'phase': 0, 'distanceM': 0}}
  tracker.accept(tmap_packet(1) | other, 10, 10)
  speed = tracker.snapshot(10).speed
  assert not speed.section_active and speed.sdi_type == 7   # no section told before it
  tracker.accept(tmap_packet(2, 2, 3000), 11, 11)
  told = tracker.snapshot(11).speed
  for i, distance in enumerate((300, 200, 100)):
    tracker.accept(tmap_packet(3 + i) | other | {'cameraDistance': f'{distance} m'}, 12 + i, 12 + i)
    speed = tracker.snapshot(12 + i).speed
    assert (speed.sdi_type, speed.sdi_distance_m) == (7, distance)
    assert (speed.section_active, speed.section_remaining_distance_m) == (True, told.section_remaining_distance_m)
  tracker.accept(tmap_packet(6, 2, 2600), 15, 15)
  assert tracker.snapshot(15).speed.section_remaining_distance_m == 2600
  value = tmap_packet(7) | {'cameraType': 'fixed', 'cameraSpeedKph': 0, 'cameraDistance': ''}   # TMAP: no camera
  del value['cameraSection']
  tracker.accept(value, 16, 16)
  assert not tracker.snapshot(16).speed.section_active
  tracker.accept(tmap_packet(8) | other, 17, 17)
  assert not tracker.snapshot(17).speed.section_active, 'an ended section does not come back'


def test_a_covered_section_ends_with_the_phones_own_section():
  tracker = FeedbackTracker()
  other = {'cameraType': 'mobile', 'cameraSpeedKph': 50, 'cameraDistance': '300 m',
           'cameraSection': {'phase': 0, 'distanceM': 0}}
  own = {'active': True, 'limitKph': 50, 'distanceM': 3000}
  value = tmap_packet(1, 2, 3000)
  value['navigationFeedback']['guidance']['section'].update(own)
  tracker.accept(value, 10, 10)
  value = tmap_packet(2) | other
  value['navigationFeedback']['guidance']['section'].update(own, distanceM=40)
  tracker.accept(value, 11, 11)
  assert tracker.snapshot(11).speed.section_remaining_distance_m == 40
  tracker.accept(tmap_packet(3) | other, 12, 12)
  speed = tracker.snapshot(12).speed
  assert not speed.section_active and speed.sdi_type == 7


@pytest.mark.parametrize('restart', [False, True])
def test_a_covered_section_does_not_outlive_the_link_or_the_phone_app(restart):
  tracker = FeedbackTracker()
  tracker.accept(tmap_packet(1, 2, 3000), 10, 10)
  value = tmap_packet(2) | {'cameraType': 'mobile', 'cameraDistance': '300 m', 'cameraSection': {'phase': 0, 'distanceM': 0}}
  at = 11 if restart else 60
  if restart:
    value['navigationFeedback']['session'] = 'restarted'
  tracker.accept(value, at, at)
  speed = tracker.snapshot(at).speed
  assert speed.sdi_type == 7 and not speed.section_active
