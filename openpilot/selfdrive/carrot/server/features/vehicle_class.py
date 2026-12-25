"""Read-only vehicle-kind shadow result for pretty mode sprite choice.

Serves /data/vehicle-class-shadow/latest.json written by
vehicle_class_shadow.py. Absent/stale/malformed data answers ok with no
detections, so the display simply keeps drawing cars.
"""
from __future__ import annotations

import json
import time
from pathlib import Path

from aiohttp import web

LATEST_PATH = Path('/data/vehicle-class-shadow/latest.json')
MAX_AGE_NS = 1_500_000_000
KINDS = {'car', 'truck', 'moto', 'ped'}


def read_latest(path=LATEST_PATH, now_ns=None):
  try:
    record = json.loads(Path(path).read_text())
  except (OSError, ValueError):
    return []
  if record.get('mode') != 'display_only':
    return []
  recorded = record.get('recorded_monotonic_ns')
  now_ns = time.monotonic_ns() if now_ns is None else now_ns
  if not isinstance(recorded, int) or not 0 <= now_ns - recorded <= MAX_AGE_NS:
    return []
  dets = []
  for d in record.get('detections') or []:
    if not isinstance(d, dict) or d.get('voted_kind') not in KINDS:
      continue
    try:
      cx, w, conf = float(d['cx']), float(d['w']), float(d['conf'])
    except (KeyError, TypeError, ValueError):
      continue
    if 0 <= cx <= 1 and 0 < w <= 1 and 0 <= conf <= 1:
      dets.append({'kind': d['voted_kind'], 'cx': cx, 'w': w, 'conf': conf})
  return dets[:12]


async def get_vehicle_class(request: web.Request) -> web.Response:
  return web.json_response({'ok': True, 'detections': read_latest()})


def register(app: web.Application) -> None:
  app.router.add_get('/api/vehicle_class', get_vehicle_class)
