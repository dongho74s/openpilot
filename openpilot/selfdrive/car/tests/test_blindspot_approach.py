"""Traverse 0x142 blind-spot approach speed: decoding, the latched speed, staleness, and the carState fill."""
from openpilot.cereal import car
from openpilot.selfdrive.car.blindspot_approach import (APPROACHING, BESIDE, BSM_ADDRESS, BSM_MAX_AGE_NS, LEAVING, NONE,
                                                        RECEDING, B1BlindspotApproach, SideReading,
                                                        TraverseBlindspotApproach, decode_b1_side, decode_side,
                                                        fill_blindspot_approach)

MS = 1_000_000


def frame(left=None, right=None, extra=b"\x00\x00\x00"):
  """A 0x142 payload: None = zone dark, else the byte4/5 value while lit (0x80 = beside, signed km/h)."""
  lit = (0x40 if left is not None else 0) | (0x80 if right is not None else 0)
  return bytes([lit]) + extra + bytes([(left or 0) & 0xFF, (right or 0) & 0xFF, 0x00])


def test_decode_states():
  assert decode_side(frame(), 0) == (False, NONE, 0.)
  assert decode_side(frame(left=0x80), 0) == (True, BESIDE, 0.)
  assert decode_side(frame(left=23), 0) == (True, APPROACHING, 23.)
  assert decode_side(frame(left=-7), 0) == (True, RECEDING, -7.)
  assert decode_side(frame(left=0), 0) == (True, LEAVING, 0.)
  assert decode_side(frame(right=53), 1) == (True, APPROACHING, 53.)
  assert decode_side(frame(right=127), 1) == (True, APPROACHING, 127.)
  assert decode_side(frame(right=-127), 1) == (True, RECEDING, -127.)
  # each side reads only its own lit bit and byte
  assert decode_side(frame(left=20), 1) == (False, NONE, 0.)
  assert decode_side(frame(right=20), 0) == (False, NONE, 0.)
  # the speed byte means nothing while the zone is dark
  assert decode_side(bytes([0, 0, 0, 0, 30, 30, 0]), 0) == (False, NONE, 0.)


def run(tracker, frames, step_ms=100, start_ms=1000):
  out = []
  for i, f in enumerate(frames):
    t = (start_ms + i * step_ms) * MS
    packets = [] if f is None else [(t, [(BSM_ADDRESS, f, 0)])]
    out.append(tracker.update(packets, t))
  return out


def test_latched_speed_survives_beside_and_clears_when_dark():
  out = run(TraverseBlindspotApproach(), [frame(left=18), frame(left=22), frame(left=0x80), frame(left=0x80),
                                          frame(left=0), frame()])
  left = [r[0] for r in out]
  assert [s.state for s in left] == [APPROACHING, APPROACHING, BESIDE, BESIDE, LEAVING, NONE]
  assert [s.approach_kph for s in left] == [18., 22., 0., 0., 0., 0.]
  assert [s.last_approach_kph for s in left] == [18., 22., 22., 22., 22., 0.]
  assert all(r[1] == SideReading() for r in out)


def test_receding_keeps_earlier_positive_and_beside_alone_has_none():
  left = [r[0] for r in run(TraverseBlindspotApproach(), [frame(left=0x80), frame(left=-5), frame(left=9), frame(left=-3)])]
  assert [s.last_approach_kph for s in left] == [0., 0., 9., 9.]


def test_stale_frames_reset_and_return_none():
  t = TraverseBlindspotApproach()
  assert t.update([], 0) is None
  run(t, [frame(right=25)])
  assert t.update([], 1000 * MS + BSM_MAX_AGE_NS)[1].last_approach_kph == 25.
  assert t.update([], 1000 * MS + BSM_MAX_AGE_NS + 1) is None
  # after the gap the old car is gone even if the zone is lit again with only 0x80
  t2 = 1000 * MS + BSM_MAX_AGE_NS + 2
  assert t.update([(t2, [(BSM_ADDRESS, frame(right=0x80), 0)])], t2)[1].last_approach_kph == 0.


def test_ignores_other_buses_addresses_lengths_and_old_samples():
  t = TraverseBlindspotApproach()
  now = 5000 * MS
  assert t.update([(now, [(BSM_ADDRESS, frame(left=30), 1), (0x143, frame(left=30), 0),
                          (BSM_ADDRESS, frame(left=30) + b"\x00", 0)])], now) is None
  assert t.update([(now - BSM_MAX_AGE_NS - 1, [(BSM_ADDRESS, frame(left=30), 0)])], now) is None
  assert t.update([(now, [(BSM_ADDRESS, frame(left=30), 0)])], now)[0].last_approach_kph == 30.
  # a sample older than the last one used is skipped
  assert t.update([(now - MS, [(BSM_ADDRESS, frame(left=0x80) , 0)])], now)[0].state == APPROACHING


def test_fill_carstate():
  CS = car.CarState.new_message()
  fill_blindspot_approach(CS.blindspotApproach, (SideReading(True, BESIDE, 0., 21.), SideReading(True, RECEDING, -4., 0.)), True)
  ba = CS.blindspotApproach
  assert ba.valid and ba.left.lit and ba.left.state == "beside" and ba.left.lastApproachKph == 21.
  assert ba.right.state == "receding" and ba.right.approachKph == -4.
  # survives serialization as the enum the consumers compare against
  State = car.CarState.BlindspotApproach.State
  with car.CarState.from_bytes(CS.to_bytes()) as read:
    assert read.blindspotApproach.left.state == State.beside
    assert read.blindspotApproach.right.state == State.receding


def test_fill_invalid_clears_sides():
  CS = car.CarState.new_message()
  fill_blindspot_approach(CS.blindspotApproach, (SideReading(True, APPROACHING, 20., 20.), SideReading()), False)
  assert not CS.blindspotApproach.valid
  assert not CS.blindspotApproach.left.lit and CS.blindspotApproach.left.state == "none"
  assert CS.blindspotApproach.left.lastApproachKph == 0.
  fill_blindspot_approach(CS.blindspotApproach, None, True)
  assert not CS.blindspotApproach.valid


def test_b1_decode_states():
  # raw[1] is the same signed approach speed as the Traverse byte4/5 (2026-12-23 Trailblazer drive)
  assert decode_b1_side(False, [16, 20]) == (False, NONE, 0.)
  assert decode_b1_side(True, [16, 20]) == (True, APPROACHING, 20.)
  assert decode_b1_side(True, [16, 13]) == (True, APPROACHING, 13.)
  assert decode_b1_side(True, [16, 0x80]) == (True, BESIDE, 0.)
  assert decode_b1_side(True, [16, 0]) == (True, LEAVING, 0.)
  assert decode_b1_side(True, [16, 249]) == (True, RECEDING, -7.)
  # older firmware posts lit bits only: beside us, the old stand-in behaviour
  assert decode_b1_side(True, None) == (True, BESIDE, 0.)
  assert decode_b1_side(True, [16]) == (True, BESIDE, 0.)


def test_b1_tracker_latches_speed_and_clears_when_stale():
  t = B1BlindspotApproach()
  assert t.update(None) is None
  right = [t.update({'left': False, 'right': True, 'right_raw': [1, kph]})[1] for kph in (20, 13, 0x80, 0)]
  assert [s.state for s in right] == [APPROACHING, APPROACHING, BESIDE, LEAVING]
  assert [s.last_approach_kph for s in right] == [20., 13., 13., 13.]
  assert t.update(None) is None
  # after the gap the old car is gone even if the zone lights again beside-only
  assert t.update({'left': False, 'right': True, 'right_raw': [1, 0x80]})[1].last_approach_kph == 0.
  dark = t.update({'left': False, 'right': False})
  assert dark == (SideReading(), SideReading())
