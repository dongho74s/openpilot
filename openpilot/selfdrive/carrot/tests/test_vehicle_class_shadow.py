import numpy as np

from openpilot.selfdrive.carrot.vehicle_class_shadow import (
  FOCAL_FRAC, KindTracker, decode_yolox, input_height, is_post, match_kind, next_delay, requested, small_rgb)


def raw_output(boxes):
  """boxes: [(cls, conf, cx, cy, w, h)] in 416-input pixels -> YOLOX raw rows."""
  rows = []
  for st in (8, 16, 32):
    g = 416 // st
    for gy in range(g):
      for gx in range(g):
        row = np.zeros(85)
        for cls, conf, cx, cy, w, h in boxes:
          if int(cx // st) == gx and int(cy // st) == gy and st == 16:
            row[0], row[1] = cx / st - gx, cy / st - gy
            row[2], row[3] = np.log(w / st), np.log(h / st)
            row[4] = 1.0
            row[5 + cls] = conf
        rows.append(row)
  return np.array(rows)


def test_decode_kinds_and_fractions():
  out = raw_output([(7, 0.9, 300, 200, 80, 90), (3, 0.8, 100, 220, 24, 60), (2, 0.7, 208, 210, 60, 50),
                    (16, 0.99, 208, 100, 40, 40)])  # dog: ignored
  dets = decode_yolox(out, 1928, 1208)
  kinds = {d['kind'] for d in dets}
  assert kinds == {'truck', 'moto', 'car'}
  truck = next(d for d in dets if d['kind'] == 'truck')
  scale = 416 / 1928
  assert abs(truck['cx'] - 300 / scale / 1928) < 0.01
  assert abs(truck['w'] - 80 / scale / 1928) < 0.01


def test_decode_rejects_malformed():
  for bad in (np.zeros((10, 85)), np.zeros((3549, 10))):
    try:
      decode_yolox(bad, 1928, 1208)
      raise AssertionError('accepted malformed output')
    except ValueError:
      pass


def det(kind, cx=0.5, w=0.1, conf=0.9):
  return {'kind': kind, 'label': kind, 'conf': conf, 'cx': cx, 'cy': 0.5, 'w': w, 'h': 0.2, 'bottom': 0.6}


def test_voting_needs_two_sightings_and_expires():
  tr = KindTracker()
  assert tr.update([det('truck')], 0)[0]['voted_kind'] == 'car'      # first sighting: still car
  assert tr.update([det('truck')], 0.5)[0]['voted_kind'] == 'truck'  # second: switch
  assert tr.update([det('car')], 1.0)[0]['voted_kind'] == 'truck'    # one car does not flip back
  assert tr.update([det('moto')], 9.0)[0]['voted_kind'] == 'car'     # expired track starts over


def test_match_by_bearing_and_width():
  # truck 30 m ahead, one lane right (lateral +3.6): u = .5 + FOCAL_FRAC*3.6/30
  u = 0.5 + FOCAL_FRAC * 3.6 / 30
  dets = [{**det('truck', cx=u, w=2.45 / 30 * FOCAL_FRAC), 'voted_kind': 'truck'}]
  assert match_kind(dets, 30, 3.6) == 'truck'
  assert match_kind(dets, 30, -3.6) is None          # other lane
  assert match_kind(dets, 8, 0.96) is None           # same bearing, width impossible at 8 m
  assert match_kind(dets, 0.5, 0) is None            # too close / invalid
  assert match_kind([], 30, 0) is None


def test_duty_cap_and_opt_in(tmp_path):
  assert next_delay(0.05, 0.05) >= 0.45              # <=2 Hz
  assert next_delay(0.4, 0.4) >= 0.8                 # <=33% duty
  assert not requested(tmp_path)
  (tmp_path / 'enabled').write_text('1')
  assert requested(tmp_path)
  (tmp_path / 'enabled').write_text('0')
  assert not requested(tmp_path)


def test_input_covers_the_picture():
  assert input_height(1344, 760) == 256
  assert input_height(1928, 1208) == 256    # 260.7 rows: the last few show our hood
  assert input_height(1164, 874) == 320
  assert input_height(800, 800) == 416


def test_small_rgb_keeps_places_and_colours():
  import pytest
  pytest.importorskip('cv2')
  w, h, stride = 1344, 760, 1408
  y, uv = np.full((h, stride), 16, np.uint8), np.full((h // 2, stride), 128, np.uint8)
  y[380:, 672:w] = 82                       # red at the lower right; the padding stays out of the picture
  uv[190:, 672:w:2], uv[190:, 673:w:2] = 90, 240
  small = small_rgb(np.concatenate((y, uv)).tobytes(), w, h, stride, stride * h)
  assert small.shape == (235, 416, 3)
  assert small[60, 100].max() < 5 and small[60, 400].max() < 5
  assert small[200, 400][0] > 240 and small[200, 400][1:].max() < 15


def test_part_of_the_picture():
  import pytest
  pytest.importorskip('cv2')
  from openpilot.selfdrive.carrot.vehicle_class_shadow import WIDE_PART, in_picture
  w, h = 1344, 760
  y, uv = np.full((h, w), 16, np.uint8), np.full((h // 2, w), 128, np.uint8)
  y[300:400, 400:500] = 235
  small = small_rgb(np.concatenate((y, uv)).tobytes(), w, h, w, w * h, WIDE_PART)
  rows, cols = np.nonzero(small[..., 0] > 128)
  d = in_picture({'cx': (cols.min() + cols.max() + 1) / 2 / 416, 'cy': 0, 'w': np.ptp(cols) / 416, 'h': 0,
                  'bottom': (rows.max() + 1) / small.shape[0]}, WIDE_PART)
  assert d['cx'] == pytest.approx(450 / w, abs=0.004) and d['w'] == pytest.approx(100 / w, abs=0.005)
  assert d['bottom'] == pytest.approx(400 / h, abs=0.006)


def test_wide_camera_while_slow():
  from openpilot.selfdrive.carrot.vehicle_class_shadow import is_slow
  assert is_slow(False, 0) and is_slow(True, 25 / 3.6)
  assert not is_slow(False, 25 / 3.6) and not is_slow(True, 31 / 3.6)


def test_worker_takes_the_cameras_in_turn(tmp_path, monkeypatch):
  """The loop itself with a stand-in camera, detector and messages: wide and road in turn at a red light, road only
  while driving, and road alone when there is no wide camera."""
  import json
  import sys
  import types

  import pytest
  pytest.importorskip('cv2')
  import cv2
  from openpilot.selfdrive.carrot import vehicle_class_shadow as V

  class Client:
    has_wide = True

    def __init__(self, _name, stream, _conflate):
      self.stream, self.frame_id = stream, 0

    def is_connected(self):
      return False

    def connect(self, _block):
      return self.stream == 'road' or self.has_wide

    def recv(self, timeout_ms):
      self.frame_id += 1
      self.timestamp_eof = V.time.monotonic_ns()
      return types.SimpleNamespace(data=bytes(1344 * 760 * 3 // 2), width=1344, height=760, stride=1344, uv_offset=1344 * 760)

  class SubMaster:
    speed = 0.0

    def __init__(self, _services):
      self.seen = {'carState': True, 'liveCalibration': False}

    def update(self, _timeout):
      pass

    def __getitem__(self, name):
      return types.SimpleNamespace(vEgo=self.speed, calStatus='uncalibrated')
  ipc = types.SimpleNamespace(VisionIpcClient=Client, VisionStreamType=types.SimpleNamespace(
    VISION_STREAM_ROAD='road', VISION_STREAM_WIDE_ROAD='wide'))
  log = types.SimpleNamespace(cloudlog=types.SimpleNamespace(event=lambda *a, **k: None))
  monkeypatch.setitem(sys.modules, 'msgq', types.ModuleType('msgq'))
  monkeypatch.setitem(sys.modules, 'msgq.visionipc', ipc)
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', log)
  cereal = types.ModuleType('openpilot.cereal')
  cereal.messaging = types.SimpleNamespace(SubMaster=SubMaster)
  monkeypatch.setitem(sys.modules, 'openpilot.cereal', cereal)
  from openpilot.selfdrive.modeld import signal_color_shadow
  monkeypatch.setattr(signal_color_shadow, 'configure_worker_scheduling', lambda: None)
  monkeypatch.setattr(cv2.dnn, 'readNetFromONNX', lambda _p: types.SimpleNamespace(
    setPreferableBackend=lambda _b: None, setPreferableTarget=lambda _t: None))
  monkeypatch.setattr(V, 'validate_artifact', lambda _d: 'model')
  monkeypatch.setattr(V, 'detect', lambda *_a: [{**det('car', cx=0.3, w=0.2), 'bottom': 0.75}])
  (tmp_path / 'enabled').write_text('1')
  taken = []
  sleep = V.time.sleep

  def rest(_s):
    if (tmp_path / 'latest.json').exists():
      taken.append(json.loads((tmp_path / 'latest.json').read_text()))
    sleep(0.002)
  monkeypatch.setattr(V.time, 'sleep', rest)
  V.run(tmp_path, 0.3)
  cameras = [r['camera'] for r in taken]
  assert {'road', 'wide'} == set(cameras) and all(a != b for a, b in zip(cameras, cameras[1:], strict=False))
  wide = next(r for r in taken if r['camera'] == 'wide')
  assert wide['both_cameras'] and wide['focal_frac'] == pytest.approx(462 / 1344)
  assert wide['detections'][0]['forward'] > 2.5
  taken.clear()
  SubMaster.speed = 20.0
  V.run(tmp_path, 0.2)
  assert {r['camera'] for r in taken[1:]} == {'road'} and not taken[-1]['both_cameras']
  taken.clear()
  SubMaster.speed, Client.has_wide = 0.0, False
  V.run(tmp_path, 0.2)
  assert len({r['frame_id'] for r in taken if r['camera'] == 'road'}) > 2, "no wide camera: the road camera goes on"


def test_a_rider_and_the_motorcycle_are_one():
  rider, machine = (200, 200, 30, 60), (200, 230, 26, 50)
  for boxes in ([(0, 0.8, *rider), (3, 0.6, *machine)], [(0, 0.8, *rider), (3, 0.2, *machine)], [(0, 0.5, *rider), (1, 0.7, *machine)]):
    dets = decode_yolox(raw_output(boxes), 1928, 1208)
    assert [d['kind'] for d in dets] == ['moto']
    assert abs(dets[0]['bottom'] - 255 / (416 / 1928) / 1208) < 0.01, "down to the wheels"
  same = raw_output([(0, 0.8, *rider)])
  same[same[:, 5] > 0, 5 + 3] = 0.3         # both in one box
  assert [d['kind'] for d in decode_yolox(same, 1928, 1208)] == ['moto']


def test_people_stay_people():
  person = (0, 0.8, 200, 200, 24, 60)
  for other in ((3, 0.1, 200, 230, 26, 50),        # hardly anything
                (3, 0.7, 240, 205, 30, 50),        # beside it
                (3, 0.7, 203, 190, 26, 30),        # a parked one farther off, behind them
                (2, 0.7, 205, 215, 70, 50)):       # a car
    assert 'ped' in {d['kind'] for d in decode_yolox(raw_output([person, other]), 1928, 1208)}, other


def test_a_person_and_a_car_in_one_box_is_a_rider_from_the_side():
  box = (200, 200, 90, 100)
  for person, car in ((0.57, 0.22), (0.20, 0.45)):
    out = raw_output([(0, person, *box)])
    out[out[:, 5] > 0, 5 + 2] = car
    assert [d['kind'] for d in decode_yolox(out, 1928, 1208)] == ['moto']
  out = raw_output([(2, 0.8, *box)])
  out[out[:, 5 + 2] > 0, 5] = 0.05
  assert [d['kind'] for d in decode_yolox(out, 1928, 1208)] == ['car']
  before = raw_output([(2, 0.8, 200, 200, 120, 100), (0, 0.7, 200, 215, 24, 70)])    # somebody walks past a car
  assert 'moto' not in {d['kind'] for d in decode_yolox(before, 1928, 1208)}


def test_now_a_person_now_a_car_rides():
  t = KindTracker()
  kinds = [t.update([det(kind)], i)[0]['voted_kind'] for i, kind in enumerate(('ped', 'car', 'ped', 'car', 'car'))]
  assert kinds == ['car', 'moto', 'moto', 'moto', 'moto']
  t = KindTracker()
  t.update([det('car', w=0.1)], 0)
  assert t.update([det('ped', w=0.03)], 1)[0]['voted_kind'] == 'car', 'another size: somebody in front of the car'
  t = KindTracker()
  assert [t.update([det(kind)], i)[0]['voted_kind'] for i, kind in enumerate(('ped', 'ped', 'ped'))] == ['car', 'ped', 'ped']


def test_a_person_as_wide_as_a_machine_rides():
  rider, low_car = (0, 0.6, 200, 150, 82, 100), (2, 0.4, 232, 185, 80, 27)      # as in the photo of 2027-01-01
  assert [d['kind'] for d in decode_yolox(raw_output([rider, low_car]), 1928, 1208)] == ['moto']
  for walks in ((0, 0.6, 200, 150, 45, 100), (0, 0.6, 30, 150, 82, 100), (0, 0.6, 200, 150, 20, 22)):     # narrow, cut off, far
    assert [d['kind'] for d in decode_yolox(raw_output([walks]), 1928, 1208)] == ['ped'], walks
  beside = decode_yolox(raw_output([rider, (2, 0.8, 300, 170, 110, 70)]), 1928, 1208)
  assert {d['kind'] for d in beside} == {'moto', 'car'}, "the car beside it stays"


def test_only_the_machine_of_a_rider_seen_before_is_still_the_rider():
  rider = {'kind': 'moto', 'label': 'motorcycle', 'conf': 0.6, 'cx': 0.5, 'cy': 0.4, 'w': 0.2, 'h': 0.4, 'bottom': 0.6}
  low = {'kind': 'car', 'label': 'car', 'conf': 0.4, 'cx': 0.54, 'cy': 0.55, 'w': 0.19, 'h': 0.1, 'bottom': 0.6}
  t = KindTracker()
  for i in range(2):
    first, = t.update([rider], i)
  seen, = t.update([low], 2)
  assert (seen['id'], seen['voted_kind'], seen['bottom'], seen['w']) == (first['id'], 'moto', 0.6, 0.2)
  both = t.update([rider, {**low, 'cx': 0.8}], 3)
  assert sorted(d['voted_kind'] for d in both) == ['car', 'moto'], "a car elsewhere is a car"
  alone, = KindTracker().update([low], 0)
  assert alone['voted_kind'] == 'car'


def test_a_post_beside_the_lane_is_no_person():
  small = np.full((260, 416, 3), 120, np.uint8)
  def person(conf, cx, w=0.03, h=0.2):
    return {'kind': 'ped', 'label': 'person', 'conf': conf, 'cx': cx, 'cy': 0.5, 'w': w, 'h': h, 'bottom': 0.5 + h / 2}
  small[100:160, 200:216] = (220, 70, 40)
  small[110:120, 200:216] = small[130:140, 200:216] = 230            # its white bands
  assert is_post(person(0.45, 0.5), small, 1928, 1208)
  assert not is_post(person(0.8, 0.5), small, 1928, 1208), "somebody in an orange coat"
  assert not is_post(person(0.45, 0.2), small, 1928, 1208)
  assert is_post(person(0.8, 0.2, w=0.02), small, 1928, 1208), "as thin as a post"


def test_a_person_is_told_of_once_seen_surely():
  t = KindTracker()
  def see(conf, i, kind='ped'):
    return [d['voted_kind'] for d in t.told(t.update([det(kind, conf=conf)], i))]
  assert [see(0.42, i) for i in range(3)] == [[], [], []]
  assert see(0.55, 3) == ['ped'] and see(0.4, 4) == ['ped']
  t = KindTracker()
  assert see(0.4, 0, 'car') == ['car'], "only people"
