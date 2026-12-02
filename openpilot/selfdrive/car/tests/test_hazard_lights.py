"""Traverse hazard switch, BCM 0x140 byte2 bit7 (display only)."""
from openpilot.selfdrive.car.hazard_lights import HAZARD_ADDRESS, HAZARD_MAX_AGE_NS, TraverseHazardLights, decode_hazard

MS = 1_000_000


def frame(hazard, turn=0):
  return bytes([0x00, 0x00, (0x80 if hazard else 0x00) | (turn << 2)])


def test_decode():
  assert decode_hazard(frame(True)) is True
  assert decode_hazard(frame(False)) is False
  assert decode_hazard(frame(False, turn=1)) is False and decode_hazard(frame(False, turn=2)) is False  # a turn signal is not a hazard
  assert decode_hazard(b"\x00\x00") is None


def test_track_and_stale():
  h = TraverseHazardLights()
  assert h.update([], 0) is None
  t = 1000 * MS
  assert h.update([(t, [(HAZARD_ADDRESS, frame(True), 0)])], t) is True
  assert h.update([], t + HAZARD_MAX_AGE_NS) is True               # 1 Hz frame: hold between frames
  assert h.update([], t + HAZARD_MAX_AGE_NS + 1) is None           # gone
  t2 = t + HAZARD_MAX_AGE_NS + 2
  assert h.update([(t2, [(HAZARD_ADDRESS, frame(True), 1), (0x141, frame(True), 0)])], t2) is None  # other bus / address
  assert h.update([(t2, [(HAZARD_ADDRESS, frame(False), 0)])], t2) is False
  assert h.update([(t2 - MS, [(HAZARD_ADDRESS, frame(True), 0)])], t2) is False  # older than the last frame used
