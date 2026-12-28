"""PhoneHud: the phone bridge's own frames in, the HUD's ACK out, read by the comma's unchanged consumers.

The frames in fixtures/phone_bridge_frames.json come from the phone bridge's NavdyFrameCodec itself, and the comma's
challenge frames there were read back by the phone's own NavdyEventReader (see the fixture's note).
"""
import json
from pathlib import Path

import pytest

from openpilot.selfdrive.navdy import phone_hud
from openpilot.selfdrive.navdy import phone_protocol as proto
from openpilot.selfdrive.navdy import transport
from openpilot.selfdrive.navdy.model_navigation import ModelNavigationTracker, age_model_feedback
from openpilot.selfdrive.navdy.navigation import FeedbackTracker
from openpilot.selfdrive.navdy.phone_hud import MAX_ACK, ModelChallenges, PhoneHud, challenge_payload
from openpilot.selfdrive.navdy.phone_protocol import FrameReader, Notification, encode_event, encode_notification, parse_event

FIXTURE = json.loads((Path(__file__).parent / 'fixtures' / 'phone_bridge_frames.json').read_text())
FRAMES = {name: bytes.fromhex(value) for name, value in FIXTURE['phoneFrames'].items()}
WALL = FIXTURE['wallMs']
NONCE = FIXTURE['nonce']


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


def make_hud(nonces=None):
  clock = Clock()
  def wall():
    return WALL / 1000 + (clock.t - 100.0)
  tokens = iter(nonces or [NONCE] + [f'{i:032x}' for i in range(1, 64)])
  hud = PhoneHud(monotonic=clock, wall=wall, token=lambda _n: next(tokens))
  hud.link_changed(True)
  return hud, clock


def feed(hud, frame):
  for body in FrameReader().feed(frame):
    hud.receive(parse_event(body))


def note(title=None, subtitle=None, message=None, app_id=None, source_id=None):
  return Notification(1, title, subtitle, message, app_id, source_id)   # None: the frame leaves the field out


def test_phone_frames_reach_the_comma_navigation_like_the_hud_relayed_them():
  hud, clock = make_hud()
  for name in ('guidance', 'road', 'camera_fixed', 'music_playing', 'ping', 'device_info', 'date_time'):
    feed(hud, FRAMES[name])
  ack = hud.ack({})
  assert list(ack)[:4] == ['cameraSpeedKph', 'cameraSource', 'cameraType', 'cameraDistance']
  assert (ack['cameraSpeedKph'], ack['cameraType'], ack['cameraDistance']) == (60, 'fixed', '450 m')
  assert ack['roadPreview']['roadLimitKph'] == 60 and ack['roadPreview']['ageMs'] == 300
  guidance = ack['navigationFeedback']['guidance']
  assert guidance['roadName'] == '강남대로' and guidance['primaryDistanceMeters'] == 350
  assert ack['music'] == {'playing': True}
  assert ack['modelNavigation'] is None and ack['laneFeedback'] is None

  tracker = FeedbackTracker()
  assert tracker.accept(ack, clock.t, clock.t, wall=WALL / 1000)
  state = tracker.snapshot(clock.t)
  assert state.speed.road_limit_kph == 60 and state.speed.sdi_speed_limit_kph == 60
  assert state.current.distance_m == 350 and state.route.remaining_distance_m == 12000

  ack['navigationFeedback']['guidance']['roadName'] = 'changed by a consumer'
  assert hud.ack({})['navigationFeedback']['guidance']['roadName'] == '강남대로', 'each ACK is a fresh copy'


def test_guidance_clear_frame_from_the_phone():
  hud, clock = make_hud()
  feed(hud, FRAMES['guidance'])
  clock.t += 0.5
  feed(hud, FRAMES['clear'])
  value = hud.ack({})['navigationFeedback']
  assert value['guidance']['active'] is False and value['sequence'] == 2


@pytest.mark.parametrize('name, expected', [
  ('camera_fixed', (60, 'fixed', '450 m')),
  ('camera_section', (80, 'section', '1.3km')),
  ('camera_mobile', (50, 'mobile', '300 m')),
])
def test_camera_frames(name, expected):
  hud, clock = make_hud()
  feed(hud, FRAMES[name])
  ack = hud.ack({})
  assert (ack['cameraSpeedKph'], ack['cameraType'], ack['cameraDistance']) == expected
  clock.t += 5.9
  assert hud.ack({})['cameraSpeedKph'] == expected[0]
  clock.t += 0.1
  assert hud.ack({})['cameraSpeedKph'] == 0, 'a camera lasts 6 s after its last notification'
  feed(hud, FRAMES[name])
  feed(hud, FRAMES['camera_clear'])
  ack = hud.ack({})
  assert (ack['cameraSpeedKph'], ack['cameraType'], ack['cameraDistance']) == (0, 'fixed', '')


def tmap_camera_frame(title, subtitle, message):
  """TMAP's NavdyDirectBridge.buildFramedNotification: like the bridge's frame, but named "Tmap"."""
  body = bytearray()
  proto._write_varint_field(body, 1, 47001)
  proto._write_varint_field(body, 2, 0)
  for field, text in ((3, title), (4, subtitle), (5, message), (6, 'com.navdy.carrot.test'),
                      (11, 'CARROT_NAVDY_CAMERA_TEST')):
    proto._write_bytes_field(body, field, text.encode())
  proto._write_varint_field(body, 12, 1)
  proto._write_bytes_field(body, 13, b'Tmap')
  return encode_event(proto.TYPE_NOTIFICATION, proto.EXTENSION_NOTIFICATION, bytes(body))


def test_tmap_section_camera_carries_its_phase_and_naver_does_not():
  hud, clock = make_hud()
  feed(hud, FRAMES['guidance'])
  feed(hud, FRAMES['camera_section'])   # Naver through the bridge, with the same message text
  assert hud.ack({})['cameraType'] == 'section' and 'cameraSection' not in hud.ack({})
  for phase, distance in ((1, 480), (2, 12345), (3, 90)):
    feed(hud, tmap_camera_frame('Camera 50', f'{distance} m', f'Tmap Section Camera {phase}'))
    ack = hud.ack({})
    assert (ack['cameraSpeedKph'], ack['cameraSection']) == (50, {'phase': phase, 'distanceM': distance})
  tracker = FeedbackTracker()
  assert tracker.accept(ack, clock.t, clock.t, wall=WALL / 1000)
  speed = tracker.snapshot(clock.t).speed
  assert (speed.section_active, speed.section_speed_limit_kph, speed.section_remaining_distance_m) == (True, 50, 90)
  feed(hud, tmap_camera_frame('Camera 50', '300 m', 'Tmap Mobile Camera SDI 7'))
  assert hud.ack({})['cameraSection'] == {'phase': 0, 'distanceM': 0}
  feed(hud, FRAMES['camera_mobile'])
  assert 'cameraSection' not in hud.ack({}), 'Naver again'
  feed(hud, tmap_camera_frame('Camera 50', '300 m', 'Tmap Section Camera 2'))
  clock.t += 6
  assert 'cameraSection' not in hud.ack({}), 'it lasts as long as the camera'


def test_camera_heuristics_follow_the_hud():
  camera = phone_hud.CameraState
  assert camera.is_camera(note(title='과속 카메라 70'))
  assert camera.is_camera(note(message='구간단속 시작'))
  assert not camera.is_camera(note(title='Camera 60', source_id='WAYON_TMAP_GUIDANCE_V1'))
  assert not camera.is_camera(note(title='카톡', message='점심 뭐 먹지'))
  state = camera()
  state.accept(note(title='Camera 60', app_id='com.navdy.carrot.test'), 0)
  assert state.feedback(0)['cameraDistance'] == '', 'no made-up 320 m'


def test_music_follows_the_hud_music_manager():
  hud, clock = make_hud()
  assert hud.ack({})['music'] == {'playing': False}, 'the HUD music manager starts with an empty, not playing track'
  feed(hud, FRAMES['music_playing'])
  assert hud.ack({})['music'] == {'playing': True}
  feed(hud, FRAMES['music_next_paused'])   # the phone pauses the old track first, then sends the next one
  assert hud.ack({})['music'] == {'playing': False}
  feed(hud, FRAMES['music_playing'])
  other = bytearray()
  proto._write_varint_field(other, 1, 6)
  proto._write_bytes_field(other, 3, b'Somebody else')
  feed(hud, encode_event(44, 144, bytes(other)))
  assert hud.ack({})['music'] == {'playing': True}, 'a different paused track does not stop the playing one'
  none = bytearray()
  proto._write_varint_field(none, 1, 1)
  feed(hud, encode_event(44, 144, bytes(none)))
  assert hud.ack({})['music'] == {'playing': True}, 'PLAYBACK_NONE is ignored'
  hud.link_changed(False)
  hud.link_changed(True)
  assert hud.ack({})['music'] == {'playing': False}


def test_road_preview_rules():
  hud, clock = make_hud()
  payload = json.loads(FIXTURE['roadPayload'])

  def send(**changes):
    text = json.dumps({**payload, **changes}, separators=(',', ':'))
    feed(hud, encode_notification(47102, 'Wayon Road Limit', text, 'com.wayon.tmap.guidance',
                                  'WAYON_TMAP_ROAD_PREVIEW_V1'))

  send(observedAtMs=WALL - 4001)
  assert hud.ack({})['roadPreview'] is None, 'older than 4 s on arrival'
  send(observedAtMs=WALL + 2001)
  assert hud.ack({})['roadPreview'] is None, 'more than 2 s in the future'
  send(observedAtMs=WALL, sequence=5)
  assert hud.ack({})['roadPreview']['sequence'] == 5
  send(observedAtMs=WALL, sequence=4, roadLimitKph=30)
  assert hud.ack({})['roadPreview']['roadLimitKph'] == 60, 'an older sequence of the same session is ignored'
  clock.t += 1.5
  assert hud.ack({})['roadPreview']['ageMs'] == 1500
  clock.t += 2.5
  assert hud.ack({})['roadPreview'] is not None
  clock.t += 0.001
  assert hud.ack({})['roadPreview'] is None


def challenge_message(frame):
  [body] = FrameReader().feed(frame)
  event = parse_event(body)
  value = event.notification()
  assert value.id == 47104 and value.source_id == 'WAYON_MODEL_NAVIGATION_CHALLENGE_V2'
  return json.loads(value.message)


def test_model_navigation_round_trip_with_the_comma_tracker():
  hud, clock = make_hud()
  [frame] = hud.outgoing()
  assert frame.hex() == FIXTURE['commaChallenges']['challenge_no_cache']['frame'], 'the bytes the phone accepted'
  assert challenge_message(frame) == {'version': 2, 'kind': 'challenge', 'nonce': NONCE, 'routeCache': None}
  clock.t += 0.05
  feed(hud, FRAMES['receipt'])
  clock.t += 0.10
  feed(hud, FRAMES['model'])

  tracker = ModelNavigationTracker()
  for _ in range(3):
    clock.t += 0.05
    response = hud.ack({'modelRoute': tracker.request(clock.t)})
    age_model_feedback(response, 5.0)
    tracker.accept(response['modelNavigation'], clock.t, clock.t)
  assert tracker.request(clock.t)['index'] == -1, 'every chunk arrived'
  assert len(tracker.points) == FIXTURE['pointCount']
  snapshot = tracker.snapshot(clock.t)
  assert (snapshot.maneuver_type, snapshot.modifier, snapshot.distance) == ('turn', 'right', 180.0)

  # The next challenge offers the route the HUD now holds, so the phone does not send it again.
  clock.t += 0.2
  [frame] = hud.outgoing()
  assert challenge_message(frame)['routeCache'] == FIXTURE['routeCache']
  assert FIXTURE['commaChallenges']['challenge_cache']['phoneRead'].endswith(
    f",400,{len(FIXTURE['polyline6'])}"), 'the phone parsed this cache from the comma frame'
  # The observation lives 2 s from its challenge, never from a later ACK.
  clock.t = 100.0 + 0.15 + 2.0
  assert hud.ack({})['modelNavigation'] is None


def model_frame(**changes):
  return encode_notification(47103, 'Wayon Model Navigation', model_text(**changes), 'com.wayon.model.navigation',
                             'WAYON_MODEL_NAVIGATION_V2')


def test_model_observation_needs_a_live_challenge():
  hud, clock = make_hud()
  feed(hud, FRAMES['model'])
  assert hud.ack({})['modelNavigation'] is None, 'no challenge issued yet'
  feed(hud, FRAMES['model'])
  hud.outgoing()
  feed(hud, FRAMES['model'])
  assert hud.ack({})['modelNavigation'] is None, 'its sequence was spent by the unchallenged try'
  clock.t += 2.0
  feed(hud, model_frame(sequence=8))
  assert hud.ack({})['modelNavigation'] is None, 'a 2 s old challenge is spent'
  hud.link_changed(True)
  hud.outgoing()
  feed(hud, model_frame(sequence=9, nonce=f'{1:032x}'))
  assert hud.ack({})['modelNavigation']['sequence'] == 9
  hud.link_changed(False)
  hud.link_changed(True)
  assert hud.ack({})['modelNavigation'] is None, 'a dropped phone link ends the model observation'


def model_text(**changes):
  value = json.loads(FIXTURE['modelPayload'])
  value.update(changes)
  return json.dumps(value, separators=(',', ':'))


def test_model_replay_withdrawal_and_bad_input():
  nonces = [f'{i:032x}' for i in range(1, 40)]
  state, challenges = phone_hud.ModelNavigationState(), ModelChallenges(token=lambda _n: nonces.pop(0))
  issued = [challenges.issue(i * 200) for i in range(4)]
  state.accept_v2(model_text(nonce=issued[0]), 650, challenges)
  assert state.feedback({}, 650, 32768)['sequence'] == 7
  state.accept_v2(model_text(nonce=issued[1], sequence=7), 660, challenges)
  assert state.feedback({}, 660, 32768) is not None, 'a replay changes nothing'
  state.accept_v2(model_text(nonce=issued[1], sequence=8, position={'latitude': 1}), 670, challenges)
  assert state.feedback({}, 670, 32768) is None, 'version 2 carries no position'
  state.accept_v2(model_text(nonce=issued[2], sequence=9), 680, challenges)
  assert state.feedback({}, 680, 32768) is not None
  state.accept_v2(model_text(nonce=issued[3], sequence=10, kind='withdrawal', active=False, offRoute=True), 690,
                  challenges)
  assert state.feedback({}, 690, 32768) is None and state.route_cache() is None
  fresh = challenges.issue(1000)
  assert fresh is not None
  state.accept_v2(model_text(nonce=issued[3], sequence=11), 1000, challenges)
  assert state.feedback({}, 1000, 32768) is None, 'withdrawal voided the outstanding challenges'
  state.accept_v2(model_text(nonce=fresh, sequence=12, route={'polyline6': '????', 'pointCount': 2,
                                                              'sha256': '0' * 64}), 1001, challenges)
  assert state.feedback({}, 1001, 32768) is None, 'a route that fails its digest clears the state'


def test_challenge_cadence_slots_and_receipts():
  count = iter(range(1, 100))
  challenges = ModelChallenges(token=lambda _n: f'{next(count):032x}')
  assert challenges.issue(0) is not None
  assert challenges.issue(199) is None
  issued = [challenges.issue(200 * i) for i in range(1, 8)]
  assert all(issued) and challenges.issue(1600) is None, '8 outstanding slots at most'
  assert challenges.issue(10_000) is None, 'expiry alone does not free send credit'
  challenges.receipt(json.dumps({'version': 2, 'kind': 'receipt', 'nonce': issued[0]}, separators=(',', ':')), 10_000)
  assert challenges.issue(10_200) is not None, 'a receipt plus expiry frees one slot'
  assert challenges.issue(10_400) is None
  challenges.clear()
  assert challenges.issue(10_600) is not None


def test_unsafe_route_cache_is_sent_as_null():
  cache = {**FIXTURE['routeCache'], 'session': 'a/b'}
  assert json.loads(challenge_payload(NONCE, cache))['routeCache'] is None
  assert FIXTURE['commaChallenges']['challenge_unsafe_cache']['phoneRead'].endswith('cache=null')


def test_ack_stays_within_the_hud_size_limit():
  hud, clock = make_hud()
  lanes = {'laneExport': {'pad': 'x' * 6000}, 'lane': [1, 0], 'aheadLanes': []}
  guidance = {'active': True, 'primaryType': 12, 'primaryDistanceMeters': 10, 'secondaryType': 0,
              'secondaryDistanceMeters': 0, 'remainingDistanceMeters': 10, 'remainingTimeSeconds': 10,
              'roadName': 'r' * 9000, **lanes}
  feed(hud, encode_notification(47101, 'TMAP Guidance', json.dumps(guidance), 'com.wayon.tmap.guidance',
                                'WAYON_TMAP_GUIDANCE_V1'))
  road = {**json.loads(FIXTURE['roadPayload']), 'observedAtMs': WALL, 'pad': '한' * 5500}   # 16.5 KB of UTF-8
  feed(hud, encode_notification(47102, 'Wayon Road Limit', json.dumps(road, ensure_ascii=False, separators=(',', ':')),
                                'com.wayon.tmap.guidance', 'WAYON_TMAP_ROAD_PREVIEW_V1'))
  hud.outgoing()
  feed(hud, FRAMES['model'])
  ack = hud.ack({'modelRoute': {'routeId': 'r1', 'index': 1}})
  size = len(json.dumps(ack, ensure_ascii=False, separators=(',', ':')).encode())
  assert size <= MAX_ACK
  assert ack['navigationFeedback'] is not None and ack['roadPreview'] is not None
  assert ack['modelNavigation']['routeChunk']['index'] == 1
  assert ack['laneFeedback'] is None, 'lanes go last and only into the room left'

  wide = {**road, 'pad': '한' * 11500}   # 34.5 KB: the HUD failed this ACK, the comma drops the preview
  wide['sequence'] += 1
  feed(hud, encode_notification(47102, 'Wayon Road Limit', json.dumps(wide, ensure_ascii=False), 'com.wayon.tmap.guidance',
                                'WAYON_TMAP_ROAD_PREVIEW_V1'))
  ack = hud.ack({})
  assert ack['roadPreview'] is None and ack['cameraSpeedKph'] == 0
  assert ack['navigationFeedback']['guidance']['roadName'] == 'r' * 9000, 'the guidance fits once the preview is out'
  assert len(json.dumps(ack, ensure_ascii=False, separators=(',', ':')).encode()) <= MAX_ACK


def test_an_oversized_or_too_deep_ack_loses_only_what_does_not_fit():
  hud, clock = make_hud()
  feed(hud, FRAMES['guidance'])
  deep = {**json.loads(FIXTURE['roadPayload']), 'observedAtMs': WALL}
  nested = {}
  for _ in range(31):
    nested = {'n': nested}
  deep['nest'] = nested   # 32 levels in the preview itself: one more inside the ACK than the comma's reader takes
  feed(hud, encode_notification(47102, 'Wayon Road Limit', json.dumps(deep), 'com.wayon.tmap.guidance',
                                'WAYON_TMAP_ROAD_PREVIEW_V1'))
  ack = hud.ack({})
  assert ack['roadPreview'] is None and ack['navigationFeedback'] is not None
  transport.parse_response(json.dumps(ack).encode())
  hud.camera.accept(note(title='Camera 60', subtitle='x' * 40000), int(clock.t * 1000))
  ack = hud.ack({})
  assert ack['cameraSpeedKph'] == 0 and ack['cameraDistance'] == '' and ack['navigationFeedback'] is not None
  assert len(json.dumps(ack, ensure_ascii=False, separators=(',', ':')).encode()) + 1 <= MAX_ACK


def test_reconnect_never_revives_what_had_expired():
  hud, clock = make_hud()
  feed(hud, FRAMES['guidance'])
  feed(hud, FRAMES['camera_fixed'])
  clock.t += 5
  assert hud.ack({})['navigationFeedback'] is None
  hud.link_changed(False)
  with pytest.raises(ConnectionError, match='phone_link_down'):
    hud.ack({})
  hud.link_changed(True)
  feed(hud, FRAMES['guidance'])   # the phone restores its last guidance on every connect, without its age
  assert hud.ack({})['navigationFeedback'] is None, 'an unchanged guidance stays a duplicate, as on the HUD'
  assert hud.ack({})['cameraSpeedKph'] == 0, 'a camera from before the drop (5 s old, no age) is gone'
  [body] = FrameReader().feed(FRAMES['guidance'])
  changed = json.loads(parse_event(body).notification().message)
  changed['primaryDistanceMeters'] += 10
  feed(hud, encode_notification(47101, 'TMAP Guidance', json.dumps(changed, ensure_ascii=False),
                                'com.wayon.tmap.guidance', 'WAYON_TMAP_GUIDANCE_V1'))
  assert hud.ack({})['navigationFeedback']['sequence'] == 2


def test_camera_distance_and_clear_follow_the_installed_hud():
  state = phone_hud.CameraState()
  for fields, distance in (({'subtitle': '1,250 m'}, '1.3km'), ({'subtitle': '1249m'}, '1.2km'),
                           ({'subtitle': '2.5km'}, '2.5km'), ({'subtitle': '', 'message': '300 m'}, ''),
                           ({'message': '300 m'}, '300 m'), ({'subtitle': '999 m'}, '999 m')):
    state.accept(note(title='Camera 60', **fields), 0)
    assert state.feedback(0)['cameraDistance'] == distance, fields
  for clear in (note(title='CAMERA CLEAR'), note(message='no Camera')):
    state.accept(note(title='Camera 60', subtitle='300 m'), 0)
    state.accept(clear, 0)
    assert state.feedback(0)['cameraSpeedKph'] == 0
