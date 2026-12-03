import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import camera_objects as co
from openpilot.selfdrive.navdy.display import navdy_project_point
from openpilot.selfdrive.navdy.tests.test_display import model, payload
from openpilot.selfdrive.navdy.vehicles import MAX_VEHICLES, SPRITE_PITCH_DEG, annotate_camera, vehicle_yaw


def track_frame(ident=5, kind=1, azimuth_deg=0.0, range_m=30.0, width_m=1.75, burst=0):
  az = round(azimuth_deg / 0.1) & 0x3FF
  rng = round(range_m / 0.1) & 0xFFF
  data = bytearray(8)
  data[0] = ((ident & 0x3F) << 2) | (burst & 3)
  data[1] = ((kind & 0xF) << 3) | (az >> 7)
  data[2] = ((az & 0x7F) << 1) | (rng >> 11)
  data[3] = (rng >> 3) & 0xFF
  data[4] = (rng & 7) << 5
  data[7] = round(width_m / 0.25) & 0x3F
  return bytes(data)


def lamp_frame(brake=False, turn=0, burst=0):
  data = bytearray(8)
  data[0] = (burst & 3) << 6
  data[3] = (turn >> 1) & 3
  data[4] = ((turn & 1) << 7) | ((2 if brake else 0) << 5)
  return bytes(data)


def observe(cam, t, ident=7, brake=False, turn=0, burst=None):
  """One camera observation: track-1 frame A then its lamp frame B 5 ms later (same burst)."""
  burst = int(t * 25) & 3 if burst is None else burst
  cam.feed([(0x421, track_frame(ident=ident, burst=burst), 1)], t)
  cam.feed([(0x427, lamp_frame(brake=brake, turn=turn, burst=burst), 1)], t + 0.005)


def strip(lamps):
  return None if lamps is None else {k: v for k, v in lamps.items() if k != 'id'}


def test_track_decoding_matches_the_dbc_layout_and_left_positive_azimuth():
  left = co.decode_track(track_frame(ident=7, kind=2, azimuth_deg=6.0, range_m=31.6, width_m=2.5))
  assert left['id'] == 7 and left['kind'] == 'truck' and left['width'] == 2.5
  assert left['distance'] == pytest.approx(31.6 * math.cos(math.radians(6.0)) - 1.6, abs=0.01)
  # Camera azimuth is left-positive; the overlay is right-positive, so a left object has negative lateral.
  assert left['lateral'] == pytest.approx(-31.6 * math.sin(math.radians(6.0)), abs=0.01)
  right = co.decode_track(track_frame(azimuth_deg=-6.0))
  assert right['lateral'] > 0
  assert [co.decode_track(track_frame(kind=k))['kind'] for k in (1, 2, 3, 4)] == ['car', 'truck', 'moto', 'ped']
  assert co.decode_track(track_frame(burst=3))['id'] == 5


@pytest.mark.parametrize('frame', [track_frame(ident=0), track_frame(kind=0), track_frame(kind=5),
                                   track_frame(range_m=0.5), track_frame()[:7]])
def test_invalid_tracks_are_ignored(frame):
  assert co.decode_track(frame) is None


def test_lamp_bits():
  assert co.decode_lamps(lamp_frame(brake=True)) == (True, 0)
  assert co.decode_lamps(lamp_frame(turn=2, burst=3)) == (False, 2)
  assert co.decode_lamps(lamp_frame(brake=True, turn=3)) == (True, 3)
  assert co.decode_lamps(lamp_frame()[:6]) is None


def test_objects_keep_only_fresh_object_bus_frames_and_mark_track_one():
  cam = co.CameraObjects()
  cam.feed([(0x421, track_frame(ident=1), 1), (0x441, track_frame(ident=2, kind=4), 1),
            (0x422, track_frame(ident=3), 0), (0x123, track_frame(ident=4), 1)], 10.0)
  objects = cam.objects(10.1)
  assert [(o['id'], o['track1']) for o in objects] == [(1, True), (2, False)]
  assert cam.objects(10.0 + co.OBJECT_MAX_AGE + 0.01) == []


def test_turn_side_is_held_between_flashes_and_hazard_is_ignored():
  cam = co.CameraObjects()
  observe(cam, 10.0, turn=2)
  observe(cam, 10.2)
  assert strip(cam.lead_lamps(10.21)) == {'brake': False, 'turn': 'left'}
  observe(cam, 11.12)
  assert strip(cam.lead_lamps(11.15)) == {'brake': False, 'turn': 'left'}
  observe(cam, 11.24)
  assert cam.lead_lamps(11.25)['turn'] == ''
  observe(cam, 12.0, brake=True, turn=4)
  assert strip(cam.lead_lamps(12.01)) == {'brake': True, 'turn': ''}
  assert cam.lead_lamps(12.01 + co.OBJECT_MAX_AGE + 0.01) is None


def test_a_new_lead_inherits_neither_turn_nor_brake():
  cam = co.CameraObjects()
  observe(cam, 10.0, ident=7, brake=True, turn=2)
  assert strip(cam.lead_lamps(10.01)) == {'brake': True, 'turn': 'left'}
  cam.feed([(0x421, track_frame(ident=8, burst=1), 1)], 10.04)   # new object, its B not here yet
  assert cam.lead_lamps(10.05) is None
  cam.feed([(0x427, lamp_frame(turn=0, burst=1), 1)], 10.045)
  assert strip(cam.lead_lamps(10.05)) == {'brake': False, 'turn': ''}
  observe(cam, 10.4, ident=8, turn=3)
  assert cam.lead_lamps(10.41)['turn'] == 'right'
  # Track 1 going stale also ends everything it showed.
  assert cam.lead_lamps(10.4 + co.OBJECT_MAX_AGE + 0.05) is None


def test_lamp_frames_from_another_burst_or_too_late_are_never_attached():
  cam = co.CameraObjects()
  observe(cam, 10.0, ident=7, burst=1, brake=False)
  cam.feed([(0x421, track_frame(ident=8, burst=2), 1)], 10.2)
  cam.feed([(0x427, lamp_frame(turn=2, brake=True, burst=1), 1)], 10.21)   # the old object's late B
  cam.feed([(0x427, lamp_frame(burst=2), 1)], 10.215)                       # this burst's B
  assert strip(cam.lead_lamps(10.22)) == {'brake': False, 'turn': ''}
  cam.feed([(0x421, track_frame(ident=8, burst=3), 1)], 10.24)
  cam.feed([(0x427, lamp_frame(turn=3, burst=3), 1)], 10.24 + co.LAMP_PAIR_WINDOW + 0.01)
  assert cam.lead_lamps(10.29)['turn'] == ''


class FakeEvent:
  def __init__(self, t, frames, valid=True):
    self.logMonoTime = int(t * 1e9)
    self.valid = valid
    self.can = [NS(address=a, dat=d, src=s) for a, d, s in frames]


def test_frames_from_events_keeps_camera_addresses_of_valid_events():
  events = [FakeEvent(1.0, [(0x421, b'a' * 8, 1), (0x1E9, b'b' * 8, 0)]), FakeEvent(1.01, [(0x427, b'c' * 8, 1)]),
            FakeEvent(1.02, [(0x421, b'd' * 8, 1)], valid=False)]
  assert co.frames_from_events(events) == [(1.0, [(0x421, b'a' * 8, 1)]), (1.01, [(0x427, b'c' * 8, 1)])]


def test_door_monitor_feeds_the_camera_only_onroad_on_gm_and_never_raises():
  from openpilot.selfdrive.navdy.ambient import DoorMonitor
  cam = co.CameraObjects()
  doors = DoorMonitor(path=__import__('pathlib').Path('/nonexistent/navdy-door-test'), camera=cam)
  events = [FakeEvent(10.0, [(0x421, track_frame(ident=3), 1)])]
  doors.gm = True
  doors.feed_camera(events, False)
  assert cam.objects(10.05) == []
  doors.feed_camera(events, True)
  assert [o['id'] for o in cam.objects(10.05)] == [3]
  doors.gm = False
  cam.clear()
  doors.feed_camera(events, True)
  assert cam.objects(10.05) == []
  doors.gm = True
  doors.feed_camera([object()], True)
  assert doors.camera_error.startswith('AttributeError')


def road_motion(distance, lateral):
  """Straight road: screen motion (dx right, dy up) per metre forward, from the projection itself."""
  x = distance + 1.52  # radar dRel -> camera
  step = 1.0 if x + 1.0 <= 80.0 else -1.0
  a = navdy_project_point(x, lateral, 0.0)
  b = navdy_project_point(x + step, lateral, 0.0)
  return (b[0] - a[0]) / step, (a[1] - b[1]) / step


@pytest.mark.parametrize('distance', [8.0, 20.0, 45.0, 70.0, 78.0])
def test_sprite_axis_follows_the_lane_lines(distance):
  straight = model()
  left = vehicle_yaw(straight, 'left', distance, -3.6)
  right = vehicle_yaw(straight, 'right', distance, 3.6)
  dx, dy = road_motion(distance, -3.6)
  # A sprite at pitch p and yaw y draws its long axis at tan(tilt) = tan(y) / sin(p); it must match dx/dy.
  sprite_tilt = math.tan(math.radians(-left)) / math.sin(math.radians(SPRITE_PITCH_DEG))
  assert sprite_tilt == pytest.approx(dx / dy, rel=0.05)
  assert right == pytest.approx(-left, abs=0.15)
  # The squeezed road gives adjacent lanes ~3.7 degrees at every distance, never the old 8-24.
  assert -4.5 < left < -3.0
  assert vehicle_yaw(straight, 'center', distance, 0.0) == pytest.approx(0.0, abs=0.15)
  assert abs(vehicle_yaw(straight, 'left', distance, -7.2)) > abs(left)


def car_payload(**kwargs):
  result = payload(model=model(), **kwargs)
  result['navVehicles'] = [
    {'trackId': 1, 'screenX': 160, 'screenY': 50, 'distanceM': 30.0, 'relativeSpeedMps': -1.0, 'lateralM': 0.0,
     'lane': 'center', 'source': 'radar', 'longitudinalLead': True, 'confidence': 0.9},
    {'trackId': 2, 'screenX': 80, 'screenY': 60, 'yawDeg': -3.0, 'distanceM': 20.0, 'relativeSpeedMps': 0.0,
     'lateralM': -3.6, 'lane': 'left', 'source': 'radar', 'longitudinalLead': False, 'confidence': 0.65},
  ]
  return result


def obj(ident, kind, distance, lateral, track1=False):
  return {'id': ident, 'kind': kind, 'distance': distance, 'lateral': lateral, 'width': 1.8, 'track1': track1}


def test_kinds_and_track_one_lamps_attach_to_the_matching_vehicles():
  result = car_payload()
  annotate_camera(result, model(), [obj(1, 'car', 31.0, 0.3, track1=True), obj(2, 'truck', 22.0, -3.2)],
                  {'brake': True, 'turn': 'right', 'id': 1})
  by_id = {v['trackId']: v for v in result['navVehicles']}
  assert by_id[1]['kind'] == 'car' and by_id[1]['brakeLight'] is True and by_id[1]['turnSignal'] == 'right'
  assert by_id[2]['kind'] == 'truck' and 'brakeLight' not in by_id[2]
  assert 'yawDeg' in by_id[1] and by_id[2]['yawDeg'] == -3.0  # lead gains a yaw; overlay yaw kept
  assert len(result['navVehicles']) == 2


def test_lamps_of_another_object_are_never_attached():
  result = car_payload()
  annotate_camera(result, model(), [obj(1, 'car', 31.0, 0.3, track1=True)], {'brake': True, 'turn': 'left', 'id': 2})
  assert all('brakeLight' not in v and 'turnSignal' not in v for v in result['navVehicles'])


def test_snapshot_returns_objects_and_lamps_of_one_observation():
  cam = co.CameraObjects()
  observe(cam, 10.0, ident=7, brake=True, turn=3)
  objects, lamps = cam.snapshot(10.01)
  assert [o['id'] for o in objects if o['track1']] == [7] and lamps == {'brake': True, 'turn': 'right', 'id': 7}
  cam.feed([(0x421, track_frame(ident=8, burst=1), 1)], 10.04)
  objects, lamps = cam.snapshot(10.05)
  assert [o['id'] for o in objects if o['track1']] == [8] and lamps is None


def test_far_objects_do_not_lend_their_kind_and_become_their_own_entries():
  result = car_payload()
  result['active'] = True
  result['navPathLeft'] = result.get('navPathLeft') or [1.0]
  annotate_camera(result, model(), [obj(3, 'ped', 12.0, 3.4), obj(4, 'moto', 40.0, 0.0)], None)
  kinds = {v['trackId']: v.get('kind') for v in result['navVehicles']}
  assert kinds[1] is None and kinds[2] is None
  added = [v for v in result['navVehicles'] if v['trackId'] >= 900000]
  assert {v['kind'] for v in added} == {'ped', 'moto'}
  assert all(v['source'] == 'vision' and 'yawDeg' in v and v['lane'] for v in added)


def test_camera_only_entries_need_an_active_drive_and_respect_the_vehicle_limit():
  result = car_payload()
  result['active'] = False
  annotate_camera(result, model(), [obj(3, 'ped', 12.0, 3.4)], None)
  assert len(result['navVehicles']) == 2
  result = car_payload()
  result['active'] = True
  result['navPathLeft'] = result.get('navPathLeft') or [1.0]
  annotate_camera(result, model(), [obj(10 + i, 'car', 10.0 + 6 * i, 3.5) for i in range(10)], None)
  assert len(result['navVehicles']) == MAX_VEHICLES
  distances = [v['distanceM'] for v in result['navVehicles']]
  assert distances == sorted(distances, reverse=True)


def test_a_truck_the_camera_reads_10_percent_far_is_the_radar_lead_not_a_second_vehicle():
  # 11/14 00000217--22 frame 26463: camera truck (its lead) at 57.2 m, radar lead at 51.0 m. Unscaled it missed the
  # 5 m gate and was drawn again behind the lead, which stayed a car.
  result = car_payload()
  result['active'] = True
  result['navPathLeft'] = result.get('navPathLeft') or [1.0]
  result['navVehicles'][0].update(distanceM=51.0, lateralM=0.4)
  annotate_camera(result, model(), [obj(1, 'truck', 57.2, 0.51, track1=True)], {'brake': True, 'turn': None, 'id': 1})
  lead = next(v for v in result['navVehicles'] if v['trackId'] == 1)
  assert lead['kind'] == 'truck' and lead['brakeLight'] is True and lead['distanceM'] == 51.0
  assert not [v for v in result['navVehicles'] if v['trackId'] >= 900000]


def test_a_camera_only_truck_keeps_the_cameras_position():
  result = car_payload()
  result['active'] = True
  result['navPathLeft'] = result.get('navPathLeft') or [1.0]
  annotate_camera(result, model(), [obj(7, 'truck', 49.5, 3.85)], None)
  added = [v for v in result['navVehicles'] if v['trackId'] >= 900000]
  assert len(added) == 1 and added[0]['distanceM'] == 49.5 and added[0]['lateralM'] == 3.85


def test_a_truck_that_matches_as_reported_is_never_rescaled_onto_a_nearer_car():
  # Codex review 2026-11-15 (N4): car A 70 m, truck B 77 m, the camera reports B at 80.1 m (3.1 m off). Scaled by
  # 1.10 first it read 72.8 m, took A, and B was then dropped as A's body.
  result = car_payload()
  result['navVehicles'] = [
    dict(result['navVehicles'][0], trackId=1, distanceM=70.0, lateralM=0.0, longitudinalLead=True),
    dict(result['navVehicles'][0], trackId=2, distanceM=77.0, lateralM=0.0, longitudinalLead=False),
  ]
  annotate_camera(result, model(), [obj(1, 'truck', 80.1, 0.0)], None)
  kinds = {v['trackId']: v.get('kind') for v in result['navVehicles']}
  assert kinds == {1: None, 2: 'truck'}


def test_a_rescaled_truck_needs_a_single_candidate_in_its_lane():
  result = car_payload()
  result['navVehicles'] = [
    dict(result['navVehicles'][0], trackId=1, distanceM=50.0, lateralM=0.0),
    dict(result['navVehicles'][0], trackId=2, distanceM=53.5, lateralM=0.3, longitudinalLead=False),
  ]
  annotate_camera(result, model(), [obj(1, 'truck', 59.5, 0.2, track1=True)], None)   # 54.1 m scaled: both fit
  assert not any('kind' in v for v in result['navVehicles'] if v['trackId'] in (1, 2))
  result = car_payload()
  result['navVehicles'][0].update(distanceM=50.0, lateralM=0.0, lane='left')           # another lane than the truck's
  annotate_camera(result, model(), [obj(1, 'truck', 55.5, 0.2)], None)
  assert 'kind' not in next(v for v in result['navVehicles'] if v['trackId'] == 1)


def test_the_match_gate_stays_five_metres_for_cars():
  # Codex review 2026-11-15 (N5): a wider gate merged another lane on a curve.
  result = car_payload()
  result['navVehicles'][0].update(distanceM=70.0)
  annotate_camera(result, model(), [obj(1, 'car', 76.5, 0.2)], None)
  assert 'kind' not in next(v for v in result['navVehicles'] if v['trackId'] == 1)


# ---- Radar tunnel flag (bus1 0x460 byte3 bit3), for the dark-ambient tunnel exception ----

def radar_header(tunnel, length=8):
  data = bytearray(length)
  if length > 3 and tunnel:
    data[3] = 0x08
  return bytes(data)


def test_radar_tunnel_flag_is_read_and_expires():
  from openpilot.selfdrive.navdy.camera_objects import CameraObjects, TUNNEL_ADDRESS, TUNNEL_MAX_AGE
  camera = CameraObjects()
  assert camera.tunnel(10.0) is None
  camera.feed([(TUNNEL_ADDRESS, radar_header(True), 1)], 10.0)
  assert camera.tunnel(10.0) is True
  assert camera.tunnel(10.0 + TUNNEL_MAX_AGE) is True
  assert camera.tunnel(10.0 + TUNNEL_MAX_AGE + 0.01) is None
  camera.feed([(TUNNEL_ADDRESS, radar_header(False), 1)], 11.0)
  assert camera.tunnel(11.0) is False
  # Other buses, short frames and an older frame never change it.
  camera.feed([(TUNNEL_ADDRESS, radar_header(True), 0), (TUNNEL_ADDRESS, radar_header(True, 4), 1)], 11.1)
  camera.feed([(TUNNEL_ADDRESS, radar_header(True), 1)], 10.5)
  assert camera.tunnel(11.1) is False
  assert camera.objects(11.1) == []
  camera.clear()
  assert camera.tunnel(11.1) is None


def test_live_tunnel_reads_the_can_clock_after_the_snapshot(monkeypatch):
  from openpilot.selfdrive.navdy import camera_objects as mod
  camera = mod.CameraObjects()
  clock = {'boot': 500.0}
  monkeypatch.setattr(mod, 'boottime_seconds', lambda: clock['boot'])
  monkeypatch.setattr(mod.time, 'monotonic', lambda: 100.0)  # after a suspend: far behind the CAN clock
  camera.feed([(mod.TUNNEL_ADDRESS, radar_header(True), 1)], 500.0)
  assert camera.tunnel() is True
  clock['boot'] = 500.0 + mod.TUNNEL_MAX_AGE + 0.01
  assert camera.tunnel() is None

  # The CAN clock moves on every read, and the door-monitor thread stores a newer header while the
  # bridge waits for the lock: a time taken before the snapshot would make that header "future".
  clock['boot'] = 600.0

  def ticking():
    clock['boot'] += 0.5
    return clock['boot']
  monkeypatch.setattr(mod, 'boottime_seconds', ticking)
  real_lock = camera.lock

  class FeedWhileLocking:
    def __enter__(self):
      real_lock.__enter__()
      camera.tunnel_seen = (clock['boot'] + 0.25, True)
    def __exit__(self, *exc):
      return real_lock.__exit__(*exc)

  camera.lock = FeedWhileLocking()
  assert camera.tunnel() is True


def test_frames_from_events_keeps_the_radar_header():
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.navdy.camera_objects import TUNNEL_ADDRESS, frames_from_events
  event = NS(valid=True, logMonoTime=2_000_000_000,
             can=[NS(address=TUNNEL_ADDRESS, dat=radar_header(True), src=1), NS(address=0x123, dat=b'x', src=1)])
  assert frames_from_events([event]) == [(2.0, [(TUNNEL_ADDRESS, radar_header(True), 1)])]


def _camera_only(m, objects, lanes, now):
  result = payload(model=m)
  result['navVehicles'] = []
  annotate_camera(result, m, objects, None, lanes=lanes, now=now)
  return [(v['trackId'], v['lane']) for v in result['navVehicles']]


def _outside_right(m):
  m.laneLines[3].y = [1.0] * len(m.laneLines[3].y)   # far right line moved left of the object: lane check fails
  return m


def test_camera_only_object_keeps_its_lane_briefly_when_the_lane_check_flickers():
  lanes = {}
  car = obj(4, 'car', 25.0, 3.6)
  assert _camera_only(model(), [car], lanes, 10.0) == [(900004, 'right')]
  assert _camera_only(_outside_right(model()), [car], lanes, 10.2) == [(900004, 'right')]
  assert _camera_only(_outside_right(model()), [car], lanes, 10.35) == [(900004, 'right')]
  assert _camera_only(_outside_right(model()), [car], lanes, 10.4) == []   # 0.4 s since the lane was given
  assert lanes == {}


def test_camera_lane_memory_needs_the_same_place_and_is_optional():
  lanes = {}
  assert _camera_only(model(), [obj(4, 'car', 25.0, 3.6)], lanes, 10.0) == [(900004, 'right')]
  assert _camera_only(_outside_right(model()), [obj(4, 'car', 40.0, 3.6)], lanes, 10.1) == []   # id reused far away
  assert _camera_only(_outside_right(model()), [obj(4, 'car', 25.0, 5.4)], lanes, 10.1) == []   # moved sideways
  assert _camera_only(_outside_right(model()), [obj(4, 'car', 25.0, 3.6)], None, None) == []   # no memory given
  assert _camera_only(_outside_right(model()), [obj(4, 'car', 25.0, 3.6)], lanes, 9.9) == []   # clock went back


def radar_frame(ident, range_m, az_deg=0.0, range_rate=0.0, dyn=3, burst=0, meas=3):
  r, a, q = round(range_m / 0.125), round(az_deg / 0.125) & 0xFFF, round(range_rate / 0.125) & 0x7FF
  data = bytearray(8)
  data[0] = (meas << 6) | (r >> 5)
  data[1] = ((r & 0x1F) << 3) | (q >> 8)
  data[2] = q & 0xFF
  data[4] = (dyn << 4) | (a >> 8)
  data[5] = a & 0xFF
  data[7] = (burst << 6) | ident
  return bytes(data)


def radar_burst_header(burst=0, blocked=False):
  data = bytearray(8)
  data[0] = burst << 6
  data[5] = 0x21 if blocked else 0x01   # bit0 FLRRInitDiagCmplt is always set on the Traverse
  return bytes(data)


def radar_info1(burst, potential_raw):
  data = bytearray(8)
  data[0] = burst & 3
  data[1] = potential_raw << 2
  return bytes(data)


def test_radar_tracks_and_slot_one_cut_out_come_only_from_the_header_burst():
  camera = co.CameraObjects()
  assert camera.radar(10.0) is None
  camera.feed([(0x460, radar_burst_header(1), 1), (0x461, radar_frame(12, 40.0, 2.0, -1.5, dyn=3, burst=1), 1),
               (0x462, radar_frame(13, 80.0, burst=0), 1), (0x475, radar_info1(1, 15), 1),
               (0x463, radar_frame(14, 20.0, burst=1), 0)], 10.0)
  radar = camera.radar(10.05)
  assert [(t['slot'], t['id']) for t in radar['tracks']] == [(1, 12)]   # other burst and other bus left out
  track = radar['tracks'][0]
  assert track['distance'] == pytest.approx(40.0 * math.cos(math.radians(2.0)), abs=0.01)
  assert track['lateral'] == pytest.approx(-40.0 * math.sin(math.radians(2.0)), abs=0.01)   # left azimuth -> right-negative
  assert track['rangeRate'] == -1.5 and track['dyn'] == 3
  assert radar['slot1'] == 12 and radar['cutOut1'] == pytest.approx(0.3)
  assert not radar['blocked']
  assert camera.radar(10.0 + co.RADAR_MAX_AGE + 0.01) is None
  camera.feed([(0x460, radar_burst_header(2), 1), (0x461, radar_frame(12, 39.0, burst=2), 1)], 10.1)
  assert camera.radar(10.1)['cutOut1'] is None   # 0x475 is from the previous burst


def test_radar_blocked_bit_must_stay_set_for_the_hold():
  camera = co.CameraObjects()
  for t in (10.0, 11.0, 11.9):
    camera.feed([(0x460, radar_burst_header(0, blocked=True), 1)], t)
  assert not camera.radar(11.9)['blocked']
  camera.feed([(0x460, radar_burst_header(0, blocked=True), 1)], 10.0 + co.RADAR_BLOCKED_HOLD)
  assert camera.radar(10.0 + co.RADAR_BLOCKED_HOLD)['blocked']
  camera.feed([(0x460, radar_burst_header(0), 1)], 12.1)
  assert not camera.radar(12.1)['blocked']
  camera.feed([(0x460, radar_burst_header(0, blocked=True), 1)], 12.2)
  assert not camera.radar(12.2)['blocked']   # the hold starts over


def test_radar_frames_are_wanted_from_the_can_feed():
  assert {0x461, 0x474, 0x475}.issubset(co.WANTED)
