"""The cars around us on a car that reports none itself (display only).

A Trailblazer has no front radar the comma can read, its stock camera's objects never reach the panda, and the driving
model reports the car ahead only: the monitor drew that one and an empty road beside it. The road camera does see the
others. vehicle_class_shadow.py finds them about once a second and estimates where each stands; this follows each
between the pictures and hands them to the monitor as CameraObjects.

The places are estimates (some metres off far away) and a detector can be wrong, so a car is shown from its second
sighting, and one at the bearing of a vehicle already drawn is that vehicle. The road camera looks ahead only, about
20 to 30 degrees to each side: a car in the next lane leaves it 6 to 10 m ahead of us. Standing and driving slowly the
wide camera takes every other picture and sees it until it is beside us.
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
MIN_CONF = 0.35     # the detector's own; at night real cars in the next lanes came and went at 0.4
MAX_FORWARD_M = 80.0
MAX_LATERAL_M = 9.0
KEEP_NS = 3_500_000_000       # followed this long after it was last seen: a comma takes 1 to 3 s from picture to picture
KEEP_BOTH_NS = 6_000_000_000  # the same with two cameras in turn, standing or driving slowly
MISSED = 2                    # and gone at once when this many pictures in a row of its camera are without it
MISSED_NS = 700_000_000       # for that long: on the GPU five pictures come in a second
GAIN_PLACE = 0.55
GAIN_SPEED = 0.25
CALM_DT_S, CALM_SIGHTINGS, CALM_PLACE, CALM_SPEED = 0.45, 5, 0.35, 0.1     # the same when pictures come faster than that, once it
                              # is known: each estimate's error would shake the speed
FIRST_SPEED = 0.4             # share of the first two sightings' speed that is believed
MAX_CLOSING_MPS = 45.0
MAX_ACROSS_MPS = 3.0
ONCOMING_MPS = 4.0            # over the ground, toward us
ONCOMING_SIGHTINGS = 3
ONCOMING_M, ONCOMING_SHARE = 3.0, 0.14    # and so much nearer over the ground since it was first seen, or that share of how far it was:
                              # the estimates far away are off by more
RIDES_MPS, RIDES_SHARE, RIDES_S = 5.0, 0.5, 2.0   # a "person" who came along with us, faster than this and than that share
                                                 # of our speed for that long, rides a motorcycle
SAME_BEARING = 0.03
SAME_RANGE = 1.8              # an estimate up to this factor off is still the car already drawn
LENGTHS = {"car": 4.8, "truck": 8.0}      # of who cannot be where another one of them is (people and motorcycles go between cars)
SIDE_ROOM = 0.95              # so much of both half widths: they do stand close
ID_OFFSET, WIDE_ID_OFFSET = 1000, 1_000_000
WIDE_NEAR_M = 12.0            # nearer, a car both cameras see is drawn where the wide one has it whole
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
  cut: bool = False         # the last box ended at the picture's side
  since: tuple[int, float, float] = (0, 0.0, 0.0)   # first sighting: its time, how far ahead, how far we had driven
  rides: bool = False

  def at(self, t_ns: int) -> tuple[float, float]:
    dt = max(0.0, (t_ns - self.t_ns) / 1e9)
    return self.forward + self.forward_v * dt, self.lateral + self.lateral_v * dt


def _limit(value: float, limit: float) -> float:
  return max(-limit, min(limit, value))


def _same(forward: float, lateral: float, kind: str, other_forward: float, other_lateral: float) -> bool:
  a, b = forward + CAMERA_TO_RADAR_M, other_forward + CAMERA_TO_RADAR_M
  apart = abs(lateral / a - other_lateral / b)
  return apart < max(SAME_BEARING, 0.6 * KINDS[kind] / min(a, b)) and 1 / SAME_RANGE < a / b < SAME_RANGE


def _into(one: CameraObject, other: CameraObject) -> bool:
  """Whether the two would stand in one another (forward_m is the rear)."""
  if one.kind not in LENGTHS or other.kind not in LENGTHS:
    return False
  near, far = (one, other) if one.forward_m <= other.forward_m else (other, one)
  return far.forward_m - near.forward_m < LENGTHS[near.kind] and abs(one.lateral_m - other.lateral_m) < SIDE_ROOM * (one.width_m + other.width_m) / 2


def _apart(cars: list[CameraObject], vehicles) -> list[CameraObject]:
  """Places are some metres off: of two cars that would stand in one another the farther one is put behind the other, in
  the direction in which the camera sees it. Where that is too far off to be true it is not drawn."""
  there = [CameraObject(0, v.longitudinal_m, v.lateral_m, KINDS["car"], "car") for v in vehicles
           if v.longitudinal_m > 0.5 and not (v.source.startswith("modelV2") and v.probability < 0.5)]
  out = {}
  for car in sorted(cars, key=lambda c: c.forward_m):
    placed = car
    for other in sorted(there, key=lambda c: c.forward_m):
      if _into(placed, other):
        forward = other.forward_m + LENGTHS[other.kind] + 0.1
        placed = replace(placed, forward_m=forward, lateral_m=car.lateral_m * (forward + CAMERA_TO_RADAR_M) / (car.forward_m + CAMERA_TO_RADAR_M))
    if placed.forward_m + CAMERA_TO_RADAR_M < SAME_RANGE * (car.forward_m + CAMERA_TO_RADAR_M) + 1 and abs(placed.lateral_m) < MAX_LATERAL_M and \
       not any(_into(placed, other) for other in there):
      there.append(placed)
      out[placed.object_id] = placed
  return [out[c.object_id] for c in cars if c.object_id in out]


def _already_drawn(forward: float, lateral: float, kind: str, vehicles) -> bool:
  for v in vehicles:
    if v.longitudinal_m <= 0.5 or v.source.startswith("modelV2") and v.probability < 0.5:
      continue
    if _same(forward, lateral, kind, v.longitudinal_m, v.lateral_m):
      return True
  return False


class CameraCars:
  def __init__(self) -> None:
    self.tracks: dict[tuple[str, int], Track] = {}
    self.both = False
    self.frame_ns: int | None = None
    self.slow = False
    self.driven, self.driven_ns = 0.0, None
    self.ways: list[tuple[int, float]] = []       # (time, how far we had driven), the last seconds

  def clear(self) -> None:
    self.tracks.clear()
    self.frame_ns = None
    self.driven_ns = None
    self.ways.clear()

  def _drive(self, now_ns: int, ego_mps: float) -> None:
    if self.driven_ns is not None and 0 <= now_ns - self.driven_ns <= 2_000_000_000:
      self.driven += ego_mps * (now_ns - self.driven_ns) / 1e9
    else:             # not told for a while: nobody's way over the ground is known any more
      self.ways.clear()
      for track in self.tracks.values():
        track.since = (0, 0.0, 0.0)
    self.driven_ns = now_ns
    self.ways.append((now_ns, self.driven))
    while len(self.ways) > 2 and now_ns - self.ways[1][0] > KEEP_NS:
      self.ways.pop(0)

  def _driven_at(self, t_ns: int) -> float | None:
    """How far we had driven when that picture was taken, or None."""
    if not self.ways or t_ns < self.ways[0][0]:
      return None
    at, way = next(((t, d) for t, d in reversed(self.ways) if t <= t_ns))
    return way + (self.driven - way) * (t_ns - at) / max(1, self.ways[-1][0] - at)

  def _came(self, track: Track) -> bool:
    """Whether it came nearer over the ground since it was first seen; yes when that is not known."""
    driven = self._driven_at(track.t_ns) if track.since[0] else None
    return driven is None or track.forward - track.since[1] + driven - track.since[2] < -max(ONCOMING_M, ONCOMING_SHARE * track.since[1])

  def _rides(self, track: Track, t_ns: int, forward: float) -> None:
    driven = self._driven_at(t_ns)
    if driven is None:
      return
    if not track.since[0]:
      track.since = (t_ns, forward, driven)
      return
    span = (t_ns - track.since[0]) / 1e9
    if span >= RIDES_S and track.sightings >= 3:
      way = driven - track.since[2]
      if (way + forward - track.since[1]) / span > max(RIDES_MPS, RIDES_SHARE * way / span):
        track.rides = True

  def update(self, record, now_ns: int, ego_mps: float, vehicles=()) -> tuple[CameraObject, ...]:
    """record: vehicle_class_shadow's latest.json (None when there is none), read again at any rate."""
    return self.around(record, now_ns, ego_mps, vehicles)[0]

  def around(self, record, now_ns: int, ego_mps: float, vehicles=()):
    """(cars to add, the vehicles with a camera-only lead put right while we hardly move)."""
    self._drive(now_ns, ego_mps)
    self._feed(record, now_ns)
    self.tracks = {k: t for k, t in self.tracks.items() if 0 <= now_ns - t.t_ns <= (KEEP_BOTH_NS if self.both else KEEP_NS)}
    self.slow = ego_mps < (SLOW_OFF_MPS if self.slow else SLOW_ON_MPS)
    if self.slow:
      vehicles = self._slow_lead(vehicles, now_ns)
    out = []
    for (camera, key), track in sorted(self.tracks.items(), key=lambda item: self._order(item[0][0], item[1], now_ns)):
      if track.sightings < 2:
        continue
      forward, lateral = track.at(now_ns)
      if not 0.5 < forward < MAX_FORWARD_M or abs(lateral) >= MAX_LATERAL_M:
        continue
      if _already_drawn(forward, lateral, track.kind, vehicles):
        continue
      if any(_same(forward, lateral, track.kind, o.forward_m, o.lateral_m) for o in out):
        continue   # the other camera's
      oncoming = track.sightings >= ONCOMING_SIGHTINGS and ego_mps + track.forward_v < -ONCOMING_MPS and self._came(track)
      one = CameraObject((WIDE_ID_OFFSET if camera == "wide" else ID_OFFSET) + key, forward, lateral, KINDS[track.kind], track.kind, oncoming, True)
      if any((o.object_id >= WIDE_ID_OFFSET) != (camera == "wide") and _into(one, o) for o in out):
        continue   # the other camera's as well, placed a little beside it
      out.append(one)
    return tuple(_apart(out, vehicles)), vehicles

  def speed(self, object_id: int) -> tuple[float, float]:
    """How fast the car around() gave under that number goes away from us and to the right (m/s)."""
    wide = object_id >= WIDE_ID_OFFSET
    key = object_id - (WIDE_ID_OFFSET if wide else ID_OFFSET)
    track = next((t for (camera, k), t in self.tracks.items() if k == key and (camera == "wide") == wide), None)
    return (track.forward_v, track.lateral_v) if track is not None else (0.0, 0.0)

  @staticmethod
  def _order(camera: str, track: Track, now_ns: int) -> tuple[bool, bool]:
    """Of a car both cameras see the first is drawn: whole boxes first, near us the wide camera's."""
    return track.cut, (camera == "wide") != (track.at(now_ns)[0] < WIDE_NEAR_M)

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
    camera, self.both = str(record.get("camera", "road")), bool(record.get("both_cameras"))
    for (seen_by, _key), track in self.tracks.items():
      if seen_by == camera or not self.both:
        track.missed += 1
    for d in record.get("detections") or ():
      try:
        key, kind, conf = (camera, int(d["id"])), d["voted_kind"], float(d["conf"])
        forward, lateral = float(d["forward"]) - CAMERA_TO_RADAR_M, float(d["lateral"])
      except (KeyError, TypeError, ValueError):
        continue   # no place could be estimated
      if kind not in KINDS or conf < MIN_CONF or not math.isfinite(forward + lateral):
        continue
      track = self.tracks.get(key)
      dt = (t_ns - track.t_ns) / 1e9 if track is not None else 0.0
      cut = bool(d.get("cut"))
      if track is None or dt <= 0.0:
        track = self.tracks[key] = Track(forward, lateral, t_ns, kind, cut=cut)
        self._rides(track, t_ns, forward)
        continue
      guess_f, guess_l = track.at(t_ns)
      off_f, off_l = forward - guess_f, lateral - guess_l
      calm = dt < CALM_DT_S and track.sightings >= CALM_SIGHTINGS
      gain_p = CALM_PLACE if calm else GAIN_PLACE
      gain_v = FIRST_SPEED if track.sightings == 1 else CALM_SPEED if calm else GAIN_SPEED
      track.forward, track.lateral = guess_f + gain_p * off_f, guess_l + gain_p * off_l
      track.forward_v = _limit(track.forward_v + gain_v * off_f / dt, MAX_CLOSING_MPS)
      track.lateral_v = _limit(track.lateral_v + gain_v * off_l / dt, MAX_ACROSS_MPS)
      track.cut = cut
      track.t_ns, track.sightings, track.missed = t_ns, track.sightings + 1, 0
      self._rides(track, t_ns, forward)
      track.kind = "moto" if kind == "ped" and track.rides else kind
    self.tracks = {k: t for k, t in self.tracks.items() if t.missed < MISSED or t_ns - t.t_ns < MISSED_NS}
