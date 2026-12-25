"""Vehicle-kind shadow results for the external monitor (display only).

vehicle_class_shadow.py writes /data/vehicle-class-shadow/latest.json at up
to 2 Hz when opted in with a hash-pinned model installed; absent that, the
file is absent or stale and the monitor simply keeps drawing cars. The
detections only choose the sprite of a vehicle the monitor already draws
(lead, radar track, model adjacent-lane car) by projected bearing plus a
plausible box width at that range -- the same match pretty mode uses
(vehicle_class_shadow.match_kind / state.js vehicleClassKind). They never
add a vehicle of their own: a box has no measured range, so an unmatched
detection must not become a phantom car, motorcycle or person.
"""
from __future__ import annotations

import json
import os
import time

try:
  from cluster_models import VehicleClassDetection
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import VehicleClassDetection

VEHICLE_CLASS_PATH = "/data/vehicle-class-shadow/latest.json"
VEHICLE_CLASS_MAX_AGE_NS = 1_500_000_000
VEHICLE_CLASS_READ_S = 0.25
KINDS = {"car", "truck", "moto", "ped"}
# Road camera (ar_ox): focal 2648 px on 1928 width, as in vehicle_class_shadow.
FOCAL_FRAC = 2648.0 / 1928.0
WIDTH_M = {"car": 1.8, "truck": 2.45, "moto": 0.8, "ped": 0.6}


def _parse_record(record):
  if not isinstance(record, dict) or record.get("mode") != "display_only":
    return (), None
  recorded = record.get("recorded_monotonic_ns")
  if not isinstance(recorded, int):
    return (), None
  dets = []
  for d in record.get("detections") or []:
    if not isinstance(d, dict) or d.get("voted_kind") not in KINDS:
      continue
    try:
      cx, w, conf = float(d["cx"]), float(d["w"]), float(d["conf"])
    except (KeyError, TypeError, ValueError):
      continue
    if 0.0 <= cx <= 1.0 and 0.0 < w <= 1.0 and 0.0 <= conf <= 1.0:
      dets.append(VehicleClassDetection(d["voted_kind"], cx, w, conf))
  return tuple(dets[:12]), recorded


def decode_vehicle_class(record, now_ns: int) -> tuple[VehicleClassDetection, ...]:
  """latest.json record -> detections; anything absent/stale/malformed is ()."""
  dets, recorded = _parse_record(record)
  if recorded is None or not 0 <= now_ns - recorded <= VEHICLE_CLASS_MAX_AGE_NS:
    return ()
  return dets


def vehicle_class_kind(dets, forward_m: float, lateral_m: float) -> str | None:
  """Kind for a drawn vehicle at (forward m, right-positive lateral m), or None."""
  if not dets or not 1.0 < forward_m <= 90.0:
    return None
  u = 0.5 + FOCAL_FRAC * lateral_m / forward_m
  best, best_err = None, 0.06
  for d in dets:
    if d.kind not in WIDTH_M:
      continue
    err = abs(d.cx - u)
    if err >= best_err:
      continue
    width_m = d.w * forward_m / FOCAL_FRAC
    if not WIDTH_M[d.kind] / 2.2 <= width_m <= WIDTH_M[d.kind] * 2.2:
      continue
    best, best_err = d.kind, err
  return best


class VehicleClassReader:
  """latest.json, re-read at most every VEHICLE_CLASS_READ_S and only when it changed.

  The age limit is checked on every read, so a shadow process that stops
  writing stops changing sprites within VEHICLE_CLASS_MAX_AGE_NS.
  """

  def __init__(self, path: str = VEHICLE_CLASS_PATH, mono=time.monotonic, mono_ns=time.monotonic_ns) -> None:
    self.path, self.mono, self.mono_ns = path, mono, mono_ns
    self.next_read = 0.0
    self.mtime_ns: int | None = None
    self.recorded_ns: int | None = None
    self.value: tuple[VehicleClassDetection, ...] = ()

  def read(self) -> tuple[VehicleClassDetection, ...]:
    now = self.mono()
    if now >= self.next_read:
      self.next_read = now + VEHICLE_CLASS_READ_S
      try:
        mtime_ns = os.stat(self.path).st_mtime_ns
        if mtime_ns != self.mtime_ns:
          self.mtime_ns = mtime_ns
          with open(self.path) as f:
            record = json.load(f)
          self.value, self.recorded_ns = _parse_record(record)
      except (OSError, ValueError, TypeError):
        self.mtime_ns, self.recorded_ns, self.value = None, None, ()
    if self.recorded_ns is None or not 0 <= self.mono_ns() - self.recorded_ns <= VEHICLE_CLASS_MAX_AGE_NS:
      return ()
    return self.value
