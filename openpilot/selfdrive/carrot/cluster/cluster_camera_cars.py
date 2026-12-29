"""The cars around us on a car that reports none itself (display only).

A Trailblazer has no front radar the comma can read, its stock camera's objects never reach the panda, and the driving
model reports the car ahead only: the monitor drew that one and an empty road beside it. The road camera does see the
others. vehicle_class_shadow.py finds them about once a second and estimates where each stands; this follows each
between the pictures and hands them to the monitor as CameraObjects.

The places are estimates (some metres off far away) and a detector can be wrong, so a car is shown from its second
sighting, and one at the bearing of a vehicle already drawn is that vehicle. The road camera looks ahead only, about
20 degrees to each side: a car in the next lane leaves it some 10 m ahead of us.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

try:
  from cluster_models import CameraObject
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import CameraObject

CAMERA_TO_RADAR_M = 1.52      # places are from the camera; the monitor measures from the front radar
KINDS = {"car": 1.8, "truck": 2.45, "moto": 0.8, "ped": 0.6}
MIN_CONF = 0.4
MAX_FORWARD_M = 80.0
MAX_LATERAL_M = 9.0
KEEP_NS = 3_500_000_000       # followed this long after it was last seen: a comma takes 1 to 3 s from picture to picture
MISSED = 2                    # and gone at once when this many pictures in a row are without it
GAIN_PLACE = 0.55
GAIN_SPEED = 0.25
FIRST_SPEED = 0.4             # share of the first two sightings' speed that is believed
MAX_CLOSING_MPS = 45.0
MAX_ACROSS_MPS = 3.0
ONCOMING_MPS = 4.0            # over the ground, toward us
ONCOMING_SIGHTINGS = 3
SAME_BEARING = 0.03
SAME_RANGE = 1.8              # an estimate up to this factor off is still the car already drawn
ID_OFFSET = 1000
# Standing in a car park the driving model reported a lead 14 m ahead in the middle, where there was none: it meant
# the car 7 m ahead on the right (2026-12-29). While we hardly move, such a lead is drawn at the car the picture shows.
SLOW_ON_MPS, SLOW_OFF_MPS = 10 / 3.6, 15 / 3.6
SLOW_LEAD_LATERAL_M = 2.2     # less than to a car in the next lane
SLOW_LEAD_RANGE = 3.0


@dataclass
class Track:
  forward: float
  lateral: float
  t_ns: int
  kind: str
  forward_v: float = 0.0
  lateral_v: float = 0.0
  sightings: int = 1
  missed: int = 0

  def at(self, t_ns: int) -> tuple[float, float]:
    dt = max(0.0, (t_ns - self.t_ns) / 1e9)
    return self.forward + self.forward_v * dt, self.lateral + self.lateral_v * dt


def _limit(value: float, limit: float) -> float:
  return max(-limit, min(limit, value))


def _already_drawn(forward: float, lateral: float, kind: str, vehicles) -> bool:
  for v in vehicles:
    if v.longitudinal_m <= 0.5 or v.source.startswith("modelV2") and v.probability < 0.5:
      continue
    a, b = forward + CAMERA_TO_RADAR_M, v.longitudinal_m + CAMERA_TO_RADAR_M
    apart = abs(lateral / a - v.lateral_m / b)
    if apart < max(SAME_BEARING, 0.6 * KINDS[kind] / min(a, b)) and 1 / SAME_RANGE < a / b < SAME_RANGE:
      return True
  return False


class CameraCars:
  def __init__(self) -> None:
    self.tracks: dict[int, Track] = {}
    self.frame_ns: int | None = None
    self.slow = False

  def clear(self) -> None:
    self.tracks.clear()
    self.frame_ns = None

  def update(self, record, now_ns: int, ego_mps: float, vehicles=()) -> tuple[CameraObject, ...]:
    """record: vehicle_class_shadow's latest.json (None when there is none), read again at any rate."""
    return self.around(record, now_ns, ego_mps, vehicles)[0]

  def around(self, record, now_ns: int, ego_mps: float, vehicles=()):
    """(cars to add, the vehicles with a camera-only lead put right while we hardly move)."""
    self._feed(record, now_ns)
    self.tracks = {k: t for k, t in self.tracks.items() if 0 <= now_ns - t.t_ns <= KEEP_NS}
    self.slow = ego_mps < (SLOW_OFF_MPS if self.slow else SLOW_ON_MPS)
    if self.slow:
      vehicles = self._slow_lead(vehicles, now_ns)
    out = []
    for key, track in self.tracks.items():
      if track.sightings < 2:
        continue
      forward, lateral = track.at(now_ns)
      if not 0.5 < forward < MAX_FORWARD_M or abs(lateral) >= MAX_LATERAL_M:
        continue
      if _already_drawn(forward, lateral, track.kind, vehicles):
        continue
      oncoming = track.sightings >= ONCOMING_SIGHTINGS and ego_mps + track.forward_v < -ONCOMING_MPS
      out.append(CameraObject(ID_OFFSET + key, forward, lateral, KINDS[track.kind], track.kind, oncoming, True))
    return tuple(out), vehicles

  def _slow_lead(self, vehicles, now_ns: int):
    """The lead moved to the nearer car the picture shows beside its place, when the picture has none at its place.
    A lead the radar sees stays, and one with no such car near it."""
    lead = next((v for v in vehicles if v.label == "L1" and v.longitudinal_m > 0.5), None)
    if lead is None or lead.radar_track_id is not None and lead.radar_track_id >= 0:
      return vehicles
    best = None
    for track in self.tracks.values():
      if track.sightings < 2 or track.kind == "ped":
        continue
      forward, lateral = track.at(now_ns)
      if forward <= 0.5:
        continue
      if _already_drawn(forward, lateral, track.kind, (lead,)):
        return vehicles
      gap = abs(lateral - lead.lateral_m)
      if forward < lead.longitudinal_m < SLOW_LEAD_RANGE * forward and gap < SLOW_LEAD_LATERAL_M and (best is None or gap < best[0]):
        best = (gap, forward, lateral)
    if best is None:
      return vehicles
    moved = replace(lead, longitudinal_m=best[1], lateral_m=best[2])
    # the model's own entry for the same lead would be drawn as another car at the old place
    return tuple(moved if v is lead else v for v in vehicles
                 if v is lead or not (v.source.startswith("modelV2") and abs(v.longitudinal_m - lead.longitudinal_m) < 4.0
                                      and abs(v.lateral_m - lead.lateral_m) < 1.8))

  def _feed(self, record, now_ns: int) -> None:
    if not isinstance(record, dict) or record.get("mode") != "display_only":
      return
    t_ns = record.get("timestamp_eof")
    if not isinstance(t_ns, int) or t_ns == self.frame_ns or not 0 <= now_ns - t_ns <= KEEP_NS:
      return
    self.frame_ns = t_ns
    for track in self.tracks.values():
      track.missed += 1
    for d in record.get("detections") or ():
      try:
        key, kind, conf = int(d["id"]), d["voted_kind"], float(d["conf"])
        forward, lateral = float(d["forward"]) - CAMERA_TO_RADAR_M, float(d["lateral"])
      except (KeyError, TypeError, ValueError):
        continue   # no place could be estimated
      if kind not in KINDS or conf < MIN_CONF or not math.isfinite(forward + lateral):
        continue
      track = self.tracks.get(key)
      dt = (t_ns - track.t_ns) / 1e9 if track is not None else 0.0
      if track is None or dt <= 0.0:
        self.tracks[key] = Track(forward, lateral, t_ns, kind)
        continue
      guess_f, guess_l = track.at(t_ns)
      off_f, off_l = forward - guess_f, lateral - guess_l
      gain_v = FIRST_SPEED if track.sightings == 1 else GAIN_SPEED
      track.forward, track.lateral = guess_f + GAIN_PLACE * off_f, guess_l + GAIN_PLACE * off_l
      track.forward_v = _limit(track.forward_v + gain_v * off_f / dt, MAX_CLOSING_MPS)
      track.lateral_v = _limit(track.lateral_v + gain_v * off_l / dt, MAX_ACROSS_MPS)
      track.t_ns, track.kind, track.sightings, track.missed = t_ns, kind, track.sightings + 1, 0
    self.tracks = {k: t for k, t in self.tracks.items() if t.missed < MISSED}
