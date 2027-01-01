"""Display-only vehicle-kind shadow: motorcycle / truck / car from the road camera.

Why: the driving model's leadsV3 carries no kind, and on the Trailblazer the
stock camera's F_Vision object frames (which do carry kind on a Traverse)
never reach the panda (bus 1 absent in 2026-12-23/24 censuses). So a small
detector (YOLOX-nano, COCO) runs at low rate on road frames and its boxes are
matched to the cars the pretty mode / monitor already draw, to pick the sprite.
Each box also gets an estimated place on the road (place), from which the
external monitor draws the cars around us (cluster/cluster_camera_cars.py):
without a front radar it had only the driving model's lead. The place is an
estimate; nothing here feeds control, planning, or alerts.

Safety / load rules (same pattern as signal_color_shadow):
- Opt-in only: /data/vehicle-class-shadow/enabled == '1' AND a hash-pinned
  model artifact installed beside it. Default off, absent model = no process.
- Little cores only, nice 19, one OpenCV thread, <=2 Hz and <=33% of one CPU
  average duty (next_delay). A slow frame never queues catch-up work. While a USB eGPU drives the comma's own GPU may
  do it at 5 Hz instead, once turned on after a test: vehicle_class_gpu.py.
- Output is latest.json (atomic replace) + a rate-limited cloudlog event.
  The web server serves latest.json read-only; stale data draws as 'car'.

The model file is NOT in this repo (3.6 MB binary; YOLOX is Apache-2.0 but
redistribution needs its license notice decided first). Install it as
/data/vehicle-class-shadow/yolox_nano.onnx with the pinned sha256 below.
"""
import hashlib
import json
import math
import os
import time
from pathlib import Path

DIRECTORY = Path('/data/vehicle-class-shadow')
MODEL_NAME = 'yolox_nano.onnx'
MODEL_SHA256 = 'c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d'
INPUT_SIZE = 416
CONF_MIN = 0.35
MAX_AGE_MS = 1500
# COCO ids we keep; everything else is ignored before NMS.
COCO_KIND = {0: 'ped', 1: 'moto', 2: 'car', 3: 'moto', 5: 'truck', 7: 'truck'}
COCO_LABEL = {0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck'}
# A rider and the motorcycle under them come as two boxes, often the person's alone or the stronger one: a motorcycle was
# drawn as a person. A two-wheeler even this weakly seen under a person makes the two one motorcycle.
TWO_WHEELS = (1, 3)
RIDDEN_MIN = 0.15
# From the side, with a delivery box, the network sees no two-wheeler at all (a photo of 2027-01-01: motorcycle 0.02) but
# - a person and a car in one and the same box (of 330 cars and 643 people in COCO pictures 4 and 4 are so),
# - a person whose box goes around the machine too: wider than who stands or walks. Of 393 people in pictures of streets
#   without two-wheelers 30 were so wide, and none of them stood or walked: they sat, jumped, or were seen in part,
# - or the machine below as a low "car" no wider than that person's box.
MIXED_MIN = 0.15
WIDE_PERSON, WIDE_MIN_H = 0.72, 0.12
# Orange and white posts beside the lane were drawn as a person (a photo of 2027-01-01: 77 such boxes, 0.43 at most, half
# of them 0.26 or less; of 649 people in COCO pictures half are above 0.69). A person is told of once seen this surely, and
# who is as thin as a post, or orange down the middle and not surely a person, is none.
SURE_PERSON, SURE_ORANGE = 0.5, 0.6
POST_THIN, POST_ORANGE = 0.2, 0.15
# Road camera (ar_ox): focal 2648 px on 1928 width. Bearing of a lead at
# (forward x, right-positive lateral y) projects to u = .5 + FOCAL_FRAC*y/x.
# Calibration pitch/roll are ignored; matching tolerance absorbs them.
FOCAL_FRAC = 2648.0 / 1928.0
WIDTH_M = {'car': 1.8, 'truck': 2.45, 'moto': 0.8, 'ped': 0.6}
LENGTH_M = {'car': 4.5, 'truck': 6.0, 'moto': 2.0, 'ped': 0.3}
OVERHANG_M = {'car': 0.8, 'truck': 1.2, 'moto': 0.3, 'ped': 0.0}   # the box ends at the wheels, the car this much nearer
# Road camera frame width -> focal length / width (common.transformations.camera)
FOCAL_FRACS = {1928: 2648.0 / 1928.0, 1344: 1141.5 / 1344.0}
CAMERA_HEIGHT_M = 1.22
# camera.py's 567 px is "probably wrong": laid over the road camera's picture the wide one (ar_ox) fits at 1/4.3 of its
# scale in 67 of 67 pairs of comma10k, 616 px. os04c10 has the same optics at 3/4 there; it was not measured.
WIDE_FOCAL_FRACS = {1928: 616.0 / 1928.0, 1344: 462.0 / 1344.0}
WHOLE = (0.0, 0.0, 1.0)            # left, top, size of the part looked at, as fractions of the picture
WIDE_PART = (0.15, 0.12, 0.7)      # some 47 degrees to each side; in the whole picture cars are too small to be found
PLACE_MIN_M = 4.5   # nearer, or wider in the picture, is our own hood: the detector takes it for a car at times
WIDE_MIN_M = 2.5    # the wide camera sees the road, and a car beside our nose, from here on
PLACE_MAX_W = 0.7
PLACE_MAX_M = 90.0
GROUND_NEAR, GROUND_FAR = 0.055, 0.02   # slope down to the wheels: ranged by the ground above, by the width below
EDGE = 0.02                             # a box this near the frame's side is cut off there (it may end a little before)
# The road camera sees 3.5 m to the side at 6 m: cars right ahead in the next lanes are cut off or missing. Standing
# and driving slowly the wide camera takes every other picture.
SLOW_ON_MPS, SLOW_OFF_MPS = 20 / 3.6, 30 / 3.6


def requested(directory=DIRECTORY):
  try:
    return (Path(directory) / 'enabled').read_text().strip() == '1'
  except OSError:
    return False


def validate_artifact(directory=DIRECTORY):
  path = Path(directory) / MODEL_NAME
  if hashlib.sha256(path.read_bytes()).hexdigest() != MODEL_SHA256:
    raise ValueError('vehicle-class ONNX checksum mismatch')
  return path


def is_slow(was, speed):
  return speed < (SLOW_OFF_MPS if was else SLOW_ON_MPS)


def next_delay(work_wall, work_cpu):
  """At most 2 Hz, with <=33% of one CPU average duty."""
  return max(0.05, 0.5 - work_wall, 2 * work_cpu)


def input_height(img_w, img_h):
  """Rows of the 416-wide input the picture needs, in the network's steps of 32: a wide picture leaves the rest of
  the square empty, and computing it took nearly half the time. Up to 8 rows are cut off the bottom (our hood)."""
  rows = img_h * INPUT_SIZE / max(img_w, img_h)
  return min(INPUT_SIZE, max(32, 32 * math.ceil((rows - 8) / 32)))


def overlap(d, o):
  """Intersection over union of two boxes."""
  x0, y0 = max(d['cx'] - d['w'] / 2, o['cx'] - o['w'] / 2), max(d['cy'] - d['h'] / 2, o['cy'] - o['h'] / 2)
  x1, y1 = min(d['cx'] + d['w'] / 2, o['cx'] + o['w'] / 2), min(d['cy'] + d['h'] / 2, o['cy'] + o['h'] / 2)
  inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
  return inter / max(1e-9, d['w'] * d['h'] + o['w'] * o['h'] - inter)


def wide_person(d, img_w, img_h):
  """One box around a rider and the machine from the side; not who is cut off by the picture."""
  whole = d['cx'] - d['w'] / 2 > EDGE and d['cx'] + d['w'] / 2 < 1 - EDGE and d['bottom'] < 1 - EDGE
  return whole and d['h'] > WIDE_MIN_H and d['w'] * img_w > WIDE_PERSON * d['h'] * img_h


def machine(car, rider):
  """Whether that "car" is the lower part of this rider's box: the machine once more."""
  return (car['w'] < 1.25 * rider['w'] and car['h'] < 0.7 * rider['h'] and car['cy'] > rider['cy'] and car['bottom'] < rider['bottom'] + 0.15 * rider['h'] and
          abs(car['cx'] - rider['cx']) < 0.45 * rider['w'])


def decode_yolox(out, img_w, img_h, size=INPUT_SIZE, conf_min=CONF_MIN, rows=None):
  """YOLOX raw output -> detections in image fractions. Pure (numpy only).

  out: (N, 5+80) for the 416 input (rows high; square by default) with letterbox top-left anchored, as in
  the offline prototype. Returns [{kind,label,conf,cx,cy,w,h,bottom}] with
  cx/cy/w/h/bottom as fractions of the source image.
  """
  import numpy as np
  p = np.asarray(out, dtype=np.float64).copy()
  if p.ndim != 2 or p.shape[1] < 85 or img_w <= 0 or img_h <= 0:
    raise ValueError('malformed YOLOX output')
  grids, strides = [], []
  for st in (8, 16, 32):
    gx, gy = size // st, (rows or size) // st
    yv, xv = np.meshgrid(np.arange(gy), np.arange(gx), indexing='ij')
    grids.append(np.stack([xv, yv], 2).reshape(-1, 2))
    strides.append(np.full((gx * gy, 1), st))
  grid, stride = np.concatenate(grids), np.concatenate(strides)
  if len(p) != len(grid):
    raise ValueError('YOLOX output rows do not match input size')
  p[:, :2] = (p[:, :2] + grid) * stride
  p[:, 2:4] = np.exp(np.clip(p[:, 2:4], -10, 10)) * stride
  scores = p[:, 4:5] * p[:, 5:]
  cls = np.argmax(scores, 1)
  conf = np.max(scores, 1)
  scale = min(size / img_w, size / img_h)
  two = np.max(scores[:, TWO_WHEELS], 1)
  cand, ridden, either = [], [], {'car': [], 'ped': []}
  for i in range(len(conf)):
    found = conf[i] > conf_min and int(cls[i]) in COCO_KIND
    like = [kind for kind, score in (('ped', scores[i, 0]), ('car', scores[i, 2])) if score > MIXED_MIN]
    if not found and two[i] <= RIDDEN_MIN and not like:
      continue
    cx, cy, bw, bh = (p[i, 0] / scale / img_w, p[i, 1] / scale / img_h,
                      p[i, 2] / scale / img_w, p[i, 3] / scale / img_h)
    if not (0 <= cx <= 1 and 0 <= cy <= 1 and 0 < bw <= 1 and 0 < bh <= 1):
      continue
    for kind in like:
      either[kind].append({'cx': float(cx), 'cy': float(cy), 'w': float(bw), 'h': float(bh)})
    if two[i] > RIDDEN_MIN:
      ridden.append({'conf': float(two[i]), 'cx': float(cx), 'cy': float(cy), 'w': float(bw), 'h': float(bh), 'bottom': float(cy + bh / 2)})
    if not found:
      continue
    cand.append({'kind': COCO_KIND[int(cls[i])], 'label': COCO_LABEL[int(cls[i])],
                 'conf': float(conf[i]), 'cx': float(cx), 'cy': float(cy),
                 'w': float(bw), 'h': float(bh), 'bottom': float(cy + bh / 2)})
  cand = with_riders(cand, ridden)
  for d in cand:
    other = {'ped': 'car', 'car': 'ped'}.get(d['kind'])
    if other and any(overlap(d, o) > 0.5 for o in either[other]) or d['kind'] == 'ped' and wide_person(d, img_w, img_h):
      d.update(kind='moto', label='motorcycle')
  cand = [d for d in cand if not (d['kind'] == 'car' and any(machine(d, m) for m in cand if m['kind'] == 'moto'))]
  # Greedy NMS (IoU > 0.45), strongest first; few candidates, no cv2 needed.
  cand.sort(key=lambda d: -d['conf'])
  kept = []
  for d in cand:
    if all(overlap(d, o) <= 0.45 for o in kept):
      kept.append(d)
  return kept[:12]


def rides(person, two):
  """Whether the person's box sits on the two-wheeler's: in line with it, of a like size, and reaching down to it but not
  below. Who walks past a parked one, or stands nearer to us, does not."""
  top, two_top = person['cy'] - person['h'] / 2, two['cy'] - two['h'] / 2
  return (abs(person['cx'] - two['cx']) < 0.35 * max(person['w'], two['w']) and
          0.5 * person['w'] < two['w'] < 2.5 * person['w'] and 0.4 * person['h'] < two['h'] < 1.6 * person['h'] and
          top < two_top + 0.25 * two['h'] and two_top < person['bottom'] and person['bottom'] < two['bottom'] + 0.1 * two['h'])


def with_riders(cand, ridden):
  """The detections with each rider and what they ride as one motorcycle, in the box around both."""
  out, riders = [], []
  for d in cand:
    under = max((two for two in ridden if rides(d, two)), key=lambda two: two['conf'], default=None) if d['kind'] == 'ped' else None
    if under is None:
      out.append(d)
      continue
    x0, x1 = (f(one['cx'] + side * one['w'] / 2 for one in (d, under)) for f, side in ((min, -1), (max, 1)))
    y0, y1 = min(one['cy'] - one['h'] / 2 for one in (d, under)), max(d['bottom'], under['bottom'])
    riders.append({'kind': 'moto', 'label': 'motorcycle', 'conf': d['conf'], 'cx': (x0 + x1) / 2, 'cy': (y0 + y1) / 2,
                   'w': x1 - x0, 'h': y1 - y0, 'bottom': y1})

  def part(d):       # the machine alone, once more
    return d['kind'] == 'moto' and any(abs(d['cx'] - r['cx']) < 0.35 * r['w'] and d['bottom'] <= r['bottom'] + 0.1 * r['h'] and
                                       d['h'] > 0.3 * r['h'] and d['cy'] > r['cy'] - 0.5 * r['h'] for r in riders)
  return [d for d in out if not part(d)] + riders


def cut_sides(d, part=WHOLE):
  """Whether the box ends at the left and right side of the part of the picture that was looked at."""
  return d['cx'] - d['w'] / 2 < part[0] + EDGE * part[2], d['cx'] + d['w'] / 2 > part[0] + (1 - EDGE) * part[2]


def in_picture(d, part):
  """A detection in part of the picture, as fractions of the whole."""
  left, top, size = part
  return {**d, 'cx': left + d['cx'] * size, 'cy': top + d['cy'] * size, 'w': d['w'] * size, 'h': d['h'] * size,
          'bottom': top + d['bottom'] * size}


def place(d, img_w, img_h, rpy=None, height=None, wide=False, part=WHOLE):
  """Estimated (forward, right-positive lateral) metres from the camera of a detection's rear, or None.

  Near cars are ranged by where the box meets the road (camera height and calibration, flat road), far ones by
  how wide they look, where a small pitch error or hill would move the ground point by tens of metres. The side
  a car in the next lane shows us is allowed for in its width.
  """
  frac = (WIDE_FOCAL_FRACS if wide else FOCAL_FRACS).get(img_w)
  kind = d.get('voted_kind') or d['kind']
  if frac is None or kind not in WIDTH_M:
    return None
  _roll, pitch, yaw = rpy if rpy is not None else (0.0, 0.0, 0.0)

  def ray(u, v):
    """(right, down) per metre forward along the direction of travel: calib = Ry(pitch)^T Rz(yaw)^T device."""
    x, y, z = 1.0, (u - 0.5) / frac, (v - 0.5) * img_h / img_w / frac
    x, y = x * math.cos(yaw) + y * math.sin(yaw), y * math.cos(yaw) - x * math.sin(yaw)
    x, z = x * math.cos(pitch) - z * math.sin(pitch), x * math.sin(pitch) + z * math.cos(pitch)
    return y / x, z / x
  left_u, right_u = d['cx'] - d['w'] / 2, d['cx'] + d['w'] / 2
  cut_left, cut_right = cut_sides(d, part)
  if cut_left and cut_right or d['w'] > PLACE_MAX_W * part[2]:
    return None
  left, right = ray(left_u, d['bottom'])[0], ray(right_u, d['bottom'])[0]
  down = ray(d['cx'], d['bottom'])[1]
  width, length = WIDTH_M[kind], LENGTH_M[kind]
  side = 1.0 if left + right > 0 else -1.0
  outer, inner = (right, left) if side > 0 else (-left, -right)   # bearings, positive away from us
  cut = cut_right if side > 0 else cut_left

  # The box spans the rear's outer corner to the front's inner corner (or the rear's, straight ahead).
  by_width = width / max(1e-4, outer - inner)
  for _ in range(4):
    seen = width + max(0.0, outer * by_width - width) * length / (by_width + length)
    by_width = seen / max(1e-4, outer - inner)
  if d['bottom'] > part[1] + (1 - EDGE) * part[2]:   # the wheels are below the picture
    down = 0.0
  ground = (height or CAMERA_HEIGHT_M) / down - OVERHANG_M[kind] if down > GROUND_FAR else None
  if cut:
    if ground is None:
      return None
    forward = ground
    lateral = max(0.0, inner) * (forward + length) + width / 2
  else:
    trust = 0.0 if ground is None else min(1.0, (down - GROUND_FAR) / (GROUND_NEAR - GROUND_FAR))
    forward = by_width if ground is None else 1.0 / (trust / ground + (1.0 - trust) / by_width)
    lateral = outer * forward - width / 2
  if not (WIDE_MIN_M if wide else PLACE_MIN_M) < forward <= PLACE_MAX_M:
    return None
  return forward, side * lateral


def calibration(sm):
  """(rpy, camera height, the wide camera's rpy) from liveCalibration, or the defaults until it is calibrated."""
  try:
    calib = sm['liveCalibration']
    if not sm.seen['liveCalibration'] or str(calib.calStatus) != 'calibrated':
      return None, None, None
    rpy, height = [float(v) for v in calib.rpyCalib], [float(v) for v in calib.height]
    turned = [float(v) for v in calib.wideFromDeviceEuler]
  except (KeyError, AttributeError, TypeError, ValueError):
    return None, None, None
  if len(rpy) != 3 or not all(math.isfinite(v) and abs(v) < 0.3 for v in rpy):
    rpy = None
  wide = rpy   # the two cameras' small angles add up
  if rpy is not None and len(turned) == 3 and all(math.isfinite(v) and abs(v) < 0.2 for v in turned):
    wide = [a + b for a, b in zip(rpy, turned, strict=True)]
  return rpy, height[0] if height and 0.8 < height[0] < 2.5 else None, wide


SIGHTING_S = 0.4      # sightings closer together are one: on the GPU five come in a second


class KindTracker:
  """Stable ids + kind voting so sprites do not flicker frame to frame.

  A track keeps its voted kind until another kind wins 2 consecutive
  sightings; 'car' is the safe default and needs no confirmation to fall
  back to after the track is lost (expiry drops the track entirely).
  What looks like a person in one picture and like a car or a motorcycle in
  another, in a box of the same size at the same place, rides a motorcycle.
  """
  def __init__(self, max_age_s=6.0):   # a comma takes 1 to 3 s from picture to picture, twice that with two cameras
    self.tracks = {}   # id -> {cx,bottom,kind,pending,pending_n,last,conf}
    self.next_id = 1
    self.max_age_s = max_age_s

  @staticmethod
  def rides(seen):
    d = seen[-1]
    alike = {o['kind'] for o in seen if abs(o['cx'] - d['cx']) < 0.05 and
             all(max(o[side], d[side]) < 1.5 * min(o[side], d[side]) for side in ('w', 'h'))}
    return 'ped' in alike and len(alike & {'car', 'moto'}) > 0

  @staticmethod
  def _whole(d, riders, dets):
    """Where a rider was a moment ago and only the machine is seen now, as a low "car": still the two of them."""
    if d['kind'] == 'car':
      for one in riders:
        if machine(d, one) and not any(o is not d and overlap(o, one) > 0.3 for o in dets):
          return {**one, 'conf': d['conf']}
    return d

  def update(self, dets, now):
    self.tracks = {k: v for k, v in self.tracks.items() if now - v['last'] <= self.max_age_s}
    used = set()
    out = []
    riders = [tr['seen'][-1] for tr in self.tracks.values() if tr['kind'] == 'moto' and tr['seen'][-1]['kind'] == 'moto']
    dets = [self._whole(d, riders, dets) for d in dets]
    for d in sorted(dets, key=lambda x: -x['conf']):
      best, best_dist = None, 0.08
      for tid, tr in self.tracks.items():
        if tid in used:
          continue
        dist = abs(tr['cx'] - d['cx']) + abs(tr['bottom'] - d['bottom']) * 0.5
        if dist < best_dist:
          best, best_dist = tid, dist
      if best is None:
        best = self.next_id
        self.next_id += 1
        self.tracks[best] = {'kind': 'car', 'pending': None, 'pending_n': 0, 'seen': [], 'sure': False}
      used.add(best)
      tr = self.tracks[best]
      if now - tr.get('kept', -math.inf) < SIGHTING_S and len(tr['seen']) > 1:
        tr['seen'][-1] = d          # many pictures a second: the last four sightings still tell of more than a moment
      else:
        tr['seen'], tr['kept'] = [*tr['seen'][-3:], d], now
      tr['sure'] = tr['sure'] or d['kind'] != 'ped' or d['conf'] >= SURE_PERSON
      if self.rides(tr['seen']):
        tr['kind'], tr['pending'], tr['pending_n'] = 'moto', None, 0
      elif d['kind'] == tr['kind']:
        tr['pending'], tr['pending_n'] = None, 0
      elif d['kind'] == tr['pending']:
        tr['pending_n'] += 1
        if tr['pending_n'] >= 2 and now - tr['pending_at'] >= SIGHTING_S:
          tr['kind'], tr['pending'], tr['pending_n'] = d['kind'], None, 0
      else:
        tr['pending'], tr['pending_n'], tr['pending_at'] = d['kind'], 1, now
      tr.update(cx=d['cx'], bottom=d['bottom'], last=now, conf=d['conf'])
      out.append({**d, 'id': best, 'voted_kind': tr['kind'], 'sure': tr['sure']})
    return out

  @staticmethod
  def told(dets):
    """Those to be drawn: all but what was never more than perhaps a person."""
    return [{k: v for k, v in d.items() if k != 'sure'} for d in dets if d['sure']]


def match_kind(dets, forward, lateral):
  """Kind for a drawn car at (forward m, right-positive lateral m), or None.

  Matches by projected bearing; the box must also be roughly the width the
  kind would have at that range (factor 2.2 either way), which rejects a
  distant truck box sitting behind a near car on the same bearing.
  """
  if forward <= 1 or forward > 90:
    return None
  u = 0.5 + FOCAL_FRAC * lateral / forward
  best, best_err = None, 0.06
  for d in dets:
    err = abs(d['cx'] - u)
    if err >= best_err:
      continue
    kind = d.get('voted_kind') or d['kind']
    width_m = d['w'] * forward / FOCAL_FRAC
    if not (WIDTH_M[kind] / 2.2 <= width_m <= WIDTH_M[kind] * 2.2):
      continue
    best, best_err = kind, err
  return best


def small_rgb(data, width, height, stride, uv_offset, part=WHOLE):
  """The camera's NV12 frame as RGB at the network's scale: shrunk first, so only 1/10 of the pixels are converted.
  BT.601 limited range, as signal_color_shadow.rgb_from_nv12."""
  import cv2
  import numpy as np
  if width <= 0 or height <= 0 or width % 2 or height % 2 or stride < width or stride % 2 or uv_offset < stride * height:
    raise ValueError('invalid NV12 dimensions')
  raw = np.frombuffer(data, np.uint8)
  end = uv_offset + stride * (height // 2)
  if raw.size < end:
    raise ValueError('truncated NV12 buffer')
  s = INPUT_SIZE / max(width, height)
  size = (int(width * s), int(height * s))
  x0, y0 = 2 * int(part[0] * width / 2), 2 * int(part[1] * height / 2)
  x1, y1 = x0 + 2 * int(part[2] * width / 2), y0 + 2 * int(part[2] * height / 2)
  y = cv2.resize(raw[:height * stride].reshape(height, stride)[y0:y1, x0:x1], size)
  uv = cv2.resize(raw[uv_offset:end].reshape(height // 2, stride // 2, 2)[y0 // 2:y1 // 2, x0 // 2:x1 // 2], size)
  y = (y.astype(np.float32) - 16) * (298 / 256)
  u, v = uv[..., 0].astype(np.float32) - 128, uv[..., 1].astype(np.float32) - 128
  rgb = np.stack((y + v * (409 / 256), y - u * (100 / 256) - v * (208 / 256), y + u * (516 / 256)), axis=2)
  return np.clip(rgb, 0, 255).astype(np.uint8)


def is_post(d, small, img_w, img_h):
  """Whether that "person" is rather a post or a cone. small: small_rgb of the picture."""
  if d['w'] * img_w < POST_THIN * d['h'] * img_h:
    return True
  if d['conf'] >= SURE_ORANGE:
    return False
  rows, columns = small.shape[:2]
  left, right = round((d['cx'] - d['w'] / 4) * columns), round((d['cx'] + d['w'] / 4) * columns)
  top, bottom = int((d['cy'] - d['h'] / 2) * rows), math.ceil(d['bottom'] * rows)
  middle = small[max(0, top):bottom, max(0, left):max(right, left + 1)].reshape(-1, 3).astype(float)
  if not len(middle):
    return False
  red, green, blue = middle.T
  return float(((red > 90) & (green < 0.68 * red) & (blue < 0.68 * red)).mean()) > POST_ORANGE


def detect(net, small, img_w, img_h):
  """small: small_rgb of the img_w x img_h picture."""
  import cv2
  import numpy as np
  rows = input_height(img_w, img_h)
  canvas = np.full((rows, INPUT_SIZE, 3), 114, np.uint8)
  part = small[:rows, :INPUT_SIZE]
  canvas[:part.shape[0], :part.shape[1]] = part
  net.setInput(cv2.dnn.blobFromImage(canvas, 1.0, (INPUT_SIZE, rows), (0, 0, 0), swapRB=False))
  found = decode_yolox(net.forward()[0], img_w, img_h, rows=rows)
  return [d for d in found if d['kind'] != 'ped' or not is_post(d, small, img_w, img_h)]


def run(directory=DIRECTORY, duration=None, backend='cpu', until=None):
  """until: stops when that says so. backend 'gpu': in vehicle_class_gpu's worker process only."""
  import fcntl
  directory = Path(directory)
  if not requested(directory):
    return
  directory.mkdir(parents=True, exist_ok=True)
  with (directory / 'worker.lock').open('w') as lock:
    try:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
      return
    from openpilot.selfdrive.modeld.signal_color_shadow import configure_worker_scheduling
    configure_worker_scheduling()
    for name in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'MKL_NUM_THREADS'):
      os.environ[name] = '1'
    import cv2
    cv2.setNumThreads(1)
    from msgq.visionipc import VisionIpcClient, VisionStreamType
    from openpilot.cereal import messaging
    from openpilot.common.swaglog import cloudlog
    sm = messaging.SubMaster(['liveCalibration', 'carState'])
    path = validate_artifact(directory)
    if backend == 'gpu':
      from openpilot.selfdrive.carrot.vehicle_class_gpu import GpuNet, delay
      net = GpuNet(directory)
    else:
      net = cv2.dnn.readNetFromONNX(str(path))
      net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
      net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
    clients = {'road': VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_ROAD, True),
               'wide': VisionIpcClient('camerad', VisionStreamType.VISION_STREAM_WIDE_ROAD, True)}
    trackers = {name: KindTracker() for name in clients}
    start, previous, last_log = time.monotonic(), {}, dict.fromkeys(clients, 0.0)
    slow, camera = False, 'road'
    cloudlog.event('vehicleClassShadowLoaded', model_sha256=MODEL_SHA256, max_hz=5 if backend == 'gpu' else 2, backend=backend,
                   target_cpu_duty=0.33, stream='road+wide', display_only=True)
    while requested(directory) and (duration is None or time.monotonic() - start < duration) and not (until and until()):
      sm.update(0)
      slow = is_slow(slow, sm['carState'].vEgo) if sm.seen['carState'] else False
      if not slow:
        camera = 'road'
      client = clients[camera]
      if not client.is_connected() and not client.connect(False):
        if camera == 'wide':
          camera = 'road'   # no wide camera: the road camera alone
          time.sleep(0.5)
          continue
        time.sleep(1)
        continue
      frame = client.recv(timeout_ms=100)
      if frame is None or int(client.frame_id) == previous.get(camera):
        camera = 'road'
        time.sleep(0.05)
        continue
      previous_id = previous[camera] = int(client.frame_id)
      eof = int(client.timestamp_eof)
      if not 0 <= (time.monotonic_ns() - eof) / 1e6 <= 300:
        time.sleep(0.5)   # stale input: skip, never chase old frames
        continue
      work_start, cpu_start = time.monotonic(), time.process_time()
      wide = camera == 'wide'
      part = WIDE_PART if wide else WHOLE
      small = small_rgb(frame.data, frame.width, frame.height, frame.stride, frame.uv_offset, part)
      found = [in_picture(d, part) for d in detect(net, small, frame.width, frame.height)]
      dets = KindTracker.told(trackers[camera].update(found, time.monotonic()))
      rpy, height, wide_rpy = calibration(sm)
      for d in dets:
        spot = place(d, frame.width, frame.height, wide_rpy if wide else rpy, height, wide, part)
        d['cut'] = any(cut_sides(d, part))
        if spot is not None:
          d['forward'], d['lateral'] = spot
      elapsed, cpu = time.monotonic() - work_start, time.process_time() - cpu_start
      record = {'mode': 'display_only', 'model_sha256': MODEL_SHA256,
                'frame_id': previous_id, 'timestamp_eof': eof,
                'focal_frac': (WIDE_FOCAL_FRACS if wide else FOCAL_FRACS).get(frame.width, FOCAL_FRAC),
                'camera': camera, 'both_cameras': slow,
                'recorded_monotonic_ns': time.monotonic_ns(),
                'work_ms': elapsed * 1000, 'cpu_ms': cpu * 1000, 'backend': backend,
                **({'gpu_ms': net.busy_s * 1000} if backend == 'gpu' else {}),
                'detections': [{k: (round(v, 4) if isinstance(v, float) else v)
                                for k, v in d.items()} for d in dets]}
      temporary = directory / 'latest.tmp'
      temporary.write_text(json.dumps(record))
      temporary.replace(directory / 'latest.json')
      if time.monotonic() - last_log[camera] >= 10:
        last_log[camera] = time.monotonic()
        cloudlog.event('vehicleClassShadow', **record)
      if slow:
        camera = 'road' if wide else 'wide'
      time.sleep(delay(elapsed, cpu, net.busy_s) if backend == 'gpu' else next_delay(elapsed, cpu))


def main():
  from openpilot.selfdrive.carrot.vehicle_class_gpu import supervise, wanted
  try:
    while requested():
      if wanted():
        supervise()
      else:
        run(until=wanted)
      time.sleep(0.5)
  except Exception:
    from openpilot.common.swaglog import cloudlog
    cloudlog.exception('vehicleClassShadowDisabled; display unchanged')
  while requested():
    time.sleep(1)


if __name__ == '__main__':
  main()
