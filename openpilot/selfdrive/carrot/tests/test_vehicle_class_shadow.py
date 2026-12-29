import numpy as np

from openpilot.selfdrive.carrot.vehicle_class_shadow import (
  FOCAL_FRAC, KindTracker, decode_yolox, input_height, match_kind, next_delay, requested, small_rgb)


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
  assert tr.update([det('moto')], 5.0)[0]['voted_kind'] == 'car'     # expired track starts over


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
