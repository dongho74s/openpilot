"""GM front-camera object kinds and lead lamps for the Navdy overlay (display only, never control).

The stock front camera (Traverse SDGM object bus, panda bus 1) reports up to 12 tracked objects in
F_Vision_Obj_Track_1..12 (0x421-0x426, 0x441-0x446) and the lamps of track 1 in F_Vision_Obj_Track_1_B
(0x427), see gm_global_a_object.dbc. Field meanings were checked against road video (Nov 2026 CAN map):
object type 1 car, 2 truck/bus, 3 motorcycle, 4 pedestrian; track-1 brake lamp value 2 = lit; turn code
2 left, 3 right (4 hazard is unreliable and ignored). The same decoding drives the phone live view.

Frames come from the bridge's existing door-monitor CAN subscription (no extra msgq reader: readers are
never released, and more than 40 resets every reader of the 'can' queue, card included). Track 1's lamp
frame (B) is used only when it carries the same burst id as the newest track-1 frame (A) and arrives
within 20 ms of it; real logs: 8,888/8,888 B frames matched the preceding A burst, at most 13 ms later.
"""
from __future__ import annotations

import math
import threading
import time

OBJECT_BUS = 1
TRACK_ADDRESSES = (0x421, 0x422, 0x423, 0x424, 0x425, 0x426, 0x441, 0x442, 0x443, 0x444, 0x445, 0x446)
LAMP_ADDRESS = 0x427
# Front radar object header (13.5 Hz): byte3 bit3 = tunnel detected. Read here because it shares
# this bus-1 feed; only the dark-ambient tunnel exception uses it.
TUNNEL_ADDRESS = 0x460
TUNNEL_MAX_AGE = 1.0  # about a dozen bursts; this feed parses only the newest events per loop


def boottime_seconds() -> float:
  """The clock of the CAN events' logMonoTime (pandad nanos_since_boot); time.monotonic() lags it after a suspend."""
  return time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC))
# Front radar object list (same bus, one 13.5 Hz burst 0x460..0x47F sharing a 2-bit burst id): slots 1..20, slot 1 the
# nearest in-path target (Nov 2026 CAN map, TRAVERSE_CAN_BITMAP_APPENDIX). DynProp 1 stationary / 2 stopped (was moving)
# / 3 same direction / 4 oncoming. 0x475 byte1 bits7-2 = slot 1's cut-out potential, 0.02 per bit. 0x460 byte5 bit5 =
# FLRRSnsrBlckd (sensor blocked). Display only (radar_cues.py).
RADAR_TRACK_ADDRESSES = tuple(range(0x461, 0x475))
RADAR_INFO1_ADDRESS = 0x475
RADAR_MAX_AGE = 0.3          # about four bursts
RADAR_BLOCKED_HOLD = 2.0     # the blocked bit must stay set this long before the HUD is told
WANTED = frozenset(TRACK_ADDRESSES + (LAMP_ADDRESS, TUNNEL_ADDRESS, RADAR_INFO1_ADDRESS) + RADAR_TRACK_ADDRESSES)
KINDS = {1: 'car', 2: 'truck', 3: 'moto', 4: 'ped'}
OBJECT_MAX_AGE = 0.25  # tracks arrive at 25 Hz
TURN_HOLD = 1.2  # the code drops between flashes; keep the side while it keeps coming back
CAMERA_AHEAD_OF_RADAR = -1.6  # camera ranges are ~1.6 m longer than front-radar dRel
PARSE_EVENTS = 8  # newest 'can' events (10 ms each) fed per door-monitor loop (100 ms)
LAMP_PAIR_WINDOW = 0.02  # B must follow its A burst within this (seen: <= 13 ms)


def _signed(value: int, bits: int) -> int:
  return value - (1 << bits) if value & (1 << (bits - 1)) else value


def decode_track(data: bytes) -> dict | None:
  """One F_Vision_Obj_Track frame -> object in radar coordinates (distance, lateral right-positive)."""
  if len(data) != 8:
    return None
  ident = data[0] >> 2
  kind = KINDS.get((data[1] >> 3) & 0xF)
  if ident == 0 or kind is None:
    return None
  azimuth = math.radians(_signed(((data[1] & 7) << 7) | (data[2] >> 1), 10) * 0.1)
  rng = (((data[2] & 1) << 11) | (data[3] << 3) | (data[4] >> 5)) * 0.1
  if rng < 1.0:
    return None
  # Camera azimuth is left-positive like liveTracks yRel (checked on 1,026 matched pairs).
  return {'id': ident, 'kind': kind, 'distance': rng * math.cos(azimuth) + CAMERA_AHEAD_OF_RADAR,
          'lateral': -rng * math.sin(azimuth), 'width': (data[7] & 0x3F) * 0.25}


def decode_radar_track(data: bytes) -> dict | None:
  """One F_LRR_Obj_Track frame -> {'id', 'distance' (radar dRel), 'lateral' (right-positive), 'rangeRate', 'dyn'}."""
  if len(data) != 8 or (data[0] >> 6) == 0:
    return None
  rng = (((data[0] & 0x3F) << 5) | (data[1] >> 3)) * 0.125
  if rng > 255.0:
    return None
  range_rate = _signed(((data[1] & 7) << 8) | data[2], 11) * 0.125
  azimuth = math.radians(_signed(((data[4] & 0xF) << 8) | data[5], 12) * 0.125)   # left-positive
  return {'id': data[7] & 0x3F, 'distance': rng * math.cos(azimuth), 'lateral': -rng * math.sin(azimuth),
          'rangeRate': range_rate, 'dyn': (data[4] >> 4) & 7}


def decode_lamps(data: bytes) -> tuple[bool, int] | None:
  if len(data) != 8:
    return None
  return ((data[4] >> 5) & 3) == 2, ((data[3] & 3) << 1) | (data[4] >> 7)


class CameraObjects:
  """Latest camera frames; fed by the door-monitor thread, read by the bridge loop (locked)."""
  def __init__(self):
    self.lock = threading.Lock()
    self.frames: dict[int, tuple[float, bytes]] = {}
    self.track1 = (0, -1, -math.inf)       # (object id, burst id, time) of the newest track-1 frame A
    self.lamps = None                      # (time, brake, turn code, object id) from a B paired with A
    self.turn_seen = (0, -math.inf, 0)     # (code, time, object id) of the last left/right observation
    self.tunnel_seen = (-math.inf, False)  # (time, tunnel bit) of the newest radar header
    self.radar_header = (-math.inf, -1)    # (time, burst id) of the newest radar header
    self.radar_frames: dict[int, tuple[float, bytes]] = {}   # radar object slots and 0x475, newest frame each
    self.blocked_since = None              # radar time the blocked bit was first seen set, None while clear

  def clear(self):
    with self.lock:
      self.frames.clear()
      self.track1 = (0, -1, -math.inf)
      self.lamps = None
      self.turn_seen = (0, -math.inf, 0)
      self.tunnel_seen = (-math.inf, False)
      self.radar_header = (-math.inf, -1)
      self.radar_frames.clear()
      self.blocked_since = None

  def feed(self, frames, now: float) -> None:
    """frames: iterable of (address, data, src)."""
    with self.lock:
      for address, data, src in frames:
        if src != OBJECT_BUS or address not in WANTED or len(data) != 8:
          continue
        data = bytes(data)
        if address == TUNNEL_ADDRESS:
          if now >= self.tunnel_seen[0]:
            self.tunnel_seen = (now, bool(data[3] & 0x08))
            self.radar_header = (now, data[0] >> 6)
            if not data[5] & 0x20:
              self.blocked_since = None
            elif self.blocked_since is None:
              self.blocked_since = now
          continue
        if address == RADAR_INFO1_ADDRESS or address in RADAR_TRACK_ADDRESSES:
          self.radar_frames[address] = (now, data)
          continue
        if address == LAMP_ADDRESS:
          self._lamp_frame(data, now)
          continue
        self.frames[address] = (now, data)
        if address == TRACK_ADDRESSES[0]:
          ident = data[0] >> 2
          if ident != self.track1[0]:
            # Track 1 now carries another object (or none): nothing seen for its predecessor carries over.
            self.lamps = None
            self.turn_seen = (0, -math.inf, 0)
          self.track1 = (ident, data[0] & 3, now)

  def _lamp_frame(self, data: bytes, now: float) -> None:
    ident, burst, seen = self.track1
    if ident == 0 or (data[0] >> 6) != burst or not 0 <= now - seen <= LAMP_PAIR_WINDOW:
      return  # not this observation's B (late, early or from another burst): never attach it
    brake, code = decode_lamps(data)
    self.lamps = (now, brake, code, ident)
    if code in (2, 3):
      self.turn_seen = (code, now, ident)

  def _fresh(self, address: int, now: float) -> bytes | None:
    entry = self.frames.get(address)
    return entry[1] if entry is not None and 0 <= now - entry[0] <= OBJECT_MAX_AGE else None

  def _objects(self, now: float) -> list[dict]:
    out = []
    for address in TRACK_ADDRESSES:
      data = self._fresh(address, now)
      track = decode_track(data) if data is not None else None
      if track is not None:
        track['track1'] = address == TRACK_ADDRESSES[0]
        out.append(track)
    return out

  def tunnel(self, now: float | None = None) -> bool | None:
    """Front radar tunnel flag, or None when no header arrived within TUNNEL_MAX_AGE.

    Live callers pass no time: it is read on the CAN clock after the snapshot, so a header stored
    meanwhile is never "from the future". Replays and tests pass their own CAN-clock time.
    """
    with self.lock:
      seen, value = self.tunnel_seen
    if now is None:
      now = boottime_seconds()
    return value if 0 <= now - seen <= TUNNEL_MAX_AGE else None

  def radar(self, now: float | None = None) -> dict | None:
    """The newest radar burst: {'tracks': [...], 'cutOut1': slot 1's cut-out potential or None, 'slot1': its id or None,
    'blocked': sensor-blocked bit set for RADAR_BLOCKED_HOLD}, or None without a fresh header. Only frames carrying
    the header's burst id are used. Same clock rule as tunnel()."""
    with self.lock:
      seen, burst = self.radar_header
      frames = dict(self.radar_frames)
      blocked_since = self.blocked_since
    if now is None:
      now = boottime_seconds()
    if not 0 <= now - seen <= RADAR_MAX_AGE:
      return None

    def current(address, burst_of):
      entry = frames.get(address)
      return entry[1] if entry is not None and burst_of(entry[1]) == burst and 0 <= now - entry[0] <= RADAR_MAX_AGE else None

    tracks, slot1 = [], None
    for slot, address in enumerate(RADAR_TRACK_ADDRESSES, start=1):
      data = current(address, lambda d: d[7] >> 6)
      track = decode_radar_track(data) if data is not None else None
      if track is not None:
        track['slot'] = slot
        tracks.append(track)
        if slot == 1:
          slot1 = track['id']
    info = current(RADAR_INFO1_ADDRESS, lambda d: d[0] & 3)
    cut_out = (info[1] >> 2) * 0.02 if info is not None and slot1 is not None else None
    blocked = blocked_since is not None and now - blocked_since >= RADAR_BLOCKED_HOLD
    return {'tracks': tracks, 'cutOut1': cut_out, 'slot1': slot1, 'blocked': blocked}

  def snapshot(self, now: float) -> tuple[list[dict], dict | None]:
    """Objects and track-1 lamps from one consistent state (one lock), lamps tagged with their object id."""
    with self.lock:
      return self._objects(now), self._lead_lamps(now)

  def objects(self, now: float) -> list[dict]:
    with self.lock:
      return self._objects(now)

  def lead_lamps(self, now: float) -> dict | None:
    with self.lock:
      return self._lead_lamps(now)

  def _lead_lamps(self, now: float) -> dict | None:
    """Lamps of the object now in camera track 1, or None when there is no fresh paired lamp frame."""
    track1 = self._fresh(TRACK_ADDRESSES[0], now)
    if track1 is None or self.lamps is None:
      return None
    seen, brake, _, ident = self.lamps
    if ident != (track1[0] >> 2) or not 0 <= now - seen <= OBJECT_MAX_AGE:
      return None
    code, turn_at, turn_ident = self.turn_seen
    turn = {2: 'left', 3: 'right'}.get(code, '') if turn_ident == ident and 0 <= now - turn_at < TURN_HOLD else ''
    return {'brake': brake, 'turn': turn, 'id': ident}


def frames_from_events(events):
  """Parsed 'can' events -> [(seconds, [(address, data, src)])] for the camera addresses, valid events only."""
  out = []
  for event in events:
    if not event.valid:
      continue
    out.append((event.logMonoTime / 1e9, [(frame.address, frame.dat, frame.src) for frame in event.can if frame.address in WANTED]))
  return out
