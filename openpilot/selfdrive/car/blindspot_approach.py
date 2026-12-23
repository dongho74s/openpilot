"""Receive-only blind-spot target speed, for alerts and display.

Traverse reads it from the high-speed bus (below). The Trailblazer's high-speed bus never carries it, but the
Carrot B1 sniffer on the low-speed GMLAN posts the same radar payload's second byte (POST /api/b1/bsm raw):
signed km/h approach speed, 0x80 = beside us without a speed, 0 = already left (2026-12-23 drive: a car
closing 20 -> 13 km/h, then 0x80 beside us). B1BlindspotApproach decodes that with the same states, so the
monitor draws the car coming up from behind instead of a stand-in beside us from the first frame.

BCM 0x142 (BCMBlindSpotMonitor, bus 0, 10 Hz, 7 bytes) carries more than the lit bits that carstate reads
(byte0 bit6 left / bit7 right): byte4 (left) and byte5 (right) are that zone's lane-change threat approach
speed, signed km/h (target speed minus ours; + = coming up from behind), the low-speed bus's
LfLnChngThrtAprchSpd / RtLnChngThrtAprchSpd passed on by the BCM. While the zone is lit, 0x80 means a car is
there without a speed (mostly right beside us) and 0 means it has already left (the lamp's ~0.5 s tail).
Checked against the front radar on 45 Traverse cars (radar = 0.91 x value - 1.5 km/h, error median 4.4 km/h);
docs/traverse_bsm_can_20261202.md. There is no distance anywhere on the comma's buses.

A car that came up fast often turns to 0x80 once it is beside us, so each side also keeps the latest positive
speed for as long as its zone stays lit (lastApproachKph).
"""
from dataclasses import dataclass

BSM_ADDRESS = 0x142
BSM_BUS = 0
BSM_MAX_AGE_NS = 500_000_000  # 10 Hz frame; tolerate a few missed frames
NO_SPEED = 0x80

# car.CarState.BlindspotApproach.State
NONE, BESIDE, APPROACHING, RECEDING, LEAVING = range(5)
STATE_NAMES = ("none", "beside", "approaching", "receding", "leaving")
LIT_MASKS = (0x40, 0x80)  # left, right


@dataclass(frozen=True)
class SideReading:
  lit: bool = False
  state: int = NONE
  approach_kph: float = 0.0
  last_approach_kph: float = 0.0


def decode_side(data: bytes, side: int) -> tuple[bool, int, float]:
  """(lit, state, signed km/h) of one side (0 left, 1 right) of a 0x142 frame."""
  if not data[0] & LIT_MASKS[side]:
    return False, NONE, 0.0
  raw = data[4 + side]
  if raw == NO_SPEED:
    return True, BESIDE, 0.0
  kph = raw - 256 if raw > 127 else raw
  if kph > 0:
    return True, APPROACHING, float(kph)
  if kph < 0:
    return True, RECEDING, float(kph)
  return True, LEAVING, 0.0


class TraverseBlindspotApproach:
  def __init__(self):
    self.sample_ns = -1
    self.sides = [SideReading(), SideReading()]

  def _feed(self, data: bytes):
    for side in (0, 1):
      lit, state, kph = decode_side(data, side)
      last = self.sides[side].last_approach_kph if lit else 0.0
      if state == APPROACHING:
        last = kph
      self.sides[side] = SideReading(lit, state, kph, last)

  def update(self, can_packets, now_ns: int) -> tuple[SideReading, SideReading] | None:
    for sample_ns, frames in can_packets:
      if not self.sample_ns <= sample_ns <= now_ns or now_ns - sample_ns > BSM_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if address == BSM_ADDRESS and bus == BSM_BUS and len(data) == 7:
          self._feed(data)
          self.sample_ns = sample_ns
    if self.sample_ns >= 0 and 0 <= now_ns - self.sample_ns <= BSM_MAX_AGE_NS:
      return self.sides[0], self.sides[1]
    # Stale: forget the latched speeds so an old car never comes back after a gap.
    self.sides = [SideReading(), SideReading()]
    return None


def decode_b1_side(lit: bool, raw) -> tuple[bool, int, float]:
  """(lit, state, signed km/h) of one B1 side: lit bit plus the raw radar payload's second byte.

  No raw byte (older firmware posts lit bits only) reads as beside us, the old stand-in behaviour."""
  if not lit:
    return False, NONE, 0.0
  if not (isinstance(raw, (list, tuple)) and len(raw) == 2 and type(raw[1]) is int and 0 <= raw[1] <= 255):
    return True, BESIDE, 0.0
  byte = raw[1]
  if byte == NO_SPEED:
    return True, BESIDE, 0.0
  kph = byte - 256 if byte > 127 else byte
  if kph > 0:
    return True, APPROACHING, float(kph)
  if kph < 0:
    return True, RECEDING, float(kph)
  return True, LEAVING, 0.0


class B1BlindspotApproach:
  """The Traverse tracker fed from B1 readings instead of CAN frames (freshness is the caller's)."""

  def __init__(self):
    self.sides = [SideReading(), SideReading()]

  def update(self, state: dict | None) -> tuple[SideReading, SideReading] | None:
    if state is None:
      # Stale/absent board: forget the latched speeds so an old car never comes back after a gap.
      self.sides = [SideReading(), SideReading()]
      return None
    for side, name in enumerate(("left", "right")):
      lit, zone_state, kph = decode_b1_side(bool(state.get(name)), state.get(f"{name}_raw"))
      last = self.sides[side].last_approach_kph if lit else 0.0
      if zone_state == APPROACHING:
        last = kph
      self.sides[side] = SideReading(lit, zone_state, kph, last)
    return self.sides[0], self.sides[1]


def fill_blindspot_approach(msg, reading: tuple[SideReading, SideReading] | None, can_ok: bool) -> None:
  msg.valid = reading is not None and can_ok
  for name, side in (("left", 0), ("right", 1)):
    out = getattr(msg, name)
    r = reading[side] if msg.valid else SideReading()
    out.lit = r.lit
    out.state = STATE_NAMES[r.state]
    out.approachKph = r.approach_kph
    out.lastApproachKph = r.last_approach_kph
