"""Receive-only Traverse hazard lights, for display (Navdy turn-signal arrows).

BCM 0x140 (BCMTurnSignals, bus 0, 1 Hz and on change) byte2 bit7 is the hazard switch: set in 420 of the 422 s with
both lamps lit and in none of the 481 s with one lamp lit (TRAVERSE_CAN_MAP.md 0x140, confirmed). During hazards the
DBC TurnSignals field (byte2 bits3-2) stays 0, so carState.leftBlinker/rightBlinker are both false and the Navdy
showed nothing. The Malibu's 0x140 is three bytes without this bit (its hazards are only on bus1 0x106), so this is
the Traverse only. Never used for control: carState.leftBlinker/rightBlinker are unchanged.
"""

HAZARD_ADDRESS = 0x140
HAZARD_BUS = 0
HAZARD_MAX_AGE_NS = 3_000_000_000  # 1 Hz frame plus every change; tolerate a missed frame


def decode_hazard(data: bytes) -> bool | None:
  return bool(data[2] & 0x80) if len(data) >= 3 else None


class TraverseHazardLights:
  def __init__(self):
    self.sample_ns = -1
    self.on = False

  def update(self, can_packets, now_ns: int) -> bool | None:
    for sample_ns, frames in can_packets:
      if not self.sample_ns <= sample_ns <= now_ns or now_ns - sample_ns > HAZARD_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if address == HAZARD_ADDRESS and bus == HAZARD_BUS:
          value = decode_hazard(data)
          if value is not None:
            self.on = value
            self.sample_ns = sample_ns
    if self.sample_ns >= 0 and 0 <= now_ns - self.sample_ns <= HAZARD_MAX_AGE_NS:
      return self.on
    return None
