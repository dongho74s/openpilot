import math

import pytest

from openpilot.selfdrive.car.stock_lane_markings import (
  LANE_CURVATURE_PER_COUNT, STOCK_LANE_MAX_AGE_NS, TRAVERSE_LANE_ADDRESS, TRAVERSE_LANE_BUS, TRAVERSE_RIGHT_LANE_ADDRESS,
  UNKNOWN_LANES, TraverseStockLaneMarkings, lane_boottime_ns, stock_lane_codes, stock_lane_sample_fresh,
)


def frame(left, right, *, bus=TRAVERSE_LANE_BUS, address=TRAVERSE_LANE_ADDRESS):
  return address, bytes([0, 0, 0, 0, 0, 0, 0xC0 | left << 3 | right, 0]), bus


@pytest.mark.parametrize("left,right,expected", [
  (1, 2, (1, 0)), (2, 1, (0, 1)), (0, 1, (-1, 1)), (2, 0, (0, -1)),
  (3, 7, UNKNOWN_LANES), (0, 0, UNKNOWN_LANES),
])
def test_stock_markings_decode_each_side(left, right, expected):
  lane = TraverseStockLaneMarkings()
  assert lane.update([(10, [frame(left, right)])], 10) == expected


def test_freshness_is_independent_of_other_can_frames():
  lane = TraverseStockLaneMarkings()
  now = 1_000_000_000
  assert lane.update([], now) == UNKNOWN_LANES
  assert lane.update([(now, [frame(1, 2)])], now) == (1, 0)
  expired = now + STOCK_LANE_MAX_AGE_NS + 1
  assert lane.update([], expired - 1) == (1, 0)
  bad_length = TRAVERSE_LANE_ADDRESS, bytes(7), TRAVERSE_LANE_BUS
  wrong = [frame(2, 1, bus=0), frame(2, 1, bus=129), frame(2, 1, address=0x354), bad_length]
  assert lane.update([(expired, wrong)], expired) == UNKNOWN_LANES
  assert lane.update([(expired, [frame(2, 1)])], expired) == (0, 1)


def test_batch_rejects_stale_reordered_and_future_frames():
  lane = TraverseStockLaneMarkings()
  now = 1_000_000_000
  assert lane.update([(now - STOCK_LANE_MAX_AGE_NS - 1, [frame(2, 1)])], now) == UNKNOWN_LANES
  assert lane.update([(now, [frame(1, 2)]), (now - 1, [frame(2, 1)]), (now + 1, [frame(2, 1)])], now) == (1, 0)
  assert lane.update([(now + 2, [frame(2, 1), frame(0, 0)])], now + 2) == UNKNOWN_LANES


def test_publisher_rebases_recorded_sample_age_without_renewing_it():
  lane = TraverseStockLaneMarkings()
  sample_ns = 10_000_000_000
  live_ns = 900_000_000_000
  assert lane.update([(sample_ns, [frame(1, 2)])], sample_ns + 80_000_000) == (1, 0)
  assert lane.publisher_sample_ns(sample_ns + 80_000_000, live_ns) == live_ns - 80_000_000
  assert lane.publisher_sample_ns(sample_ns + STOCK_LANE_MAX_AGE_NS + 1, live_ns) == 0


def test_receive_clock_matches_pandad_boot_clock(monkeypatch):
  from openpilot.selfdrive.car import stock_lane_markings

  monkeypatch.setattr(stock_lane_markings.time, "CLOCK_BOOTTIME", 42, raising=False)
  monkeypatch.setattr(stock_lane_markings.time, "clock_gettime_ns", lambda clock: 900_000 if clock == 42 else 100_000)
  assert lane_boottime_ns() == 900_000


def test_optional_capnp_field_preserves_legacy_and_control_lane_values():
  from opendbc.car import structs

  state = structs.CarState.new_message(leftLaneLine=24, rightLaneLine=10)
  assert stock_lane_codes(state) is None
  state.stockLaneMarkings.supported = True
  assert stock_lane_codes(state) == UNKNOWN_LANES
  state.stockLaneMarkings.left, state.stockLaneMarkings.right = 0, 1
  assert not stock_lane_sample_fresh(state, 1)
  state.stockLaneMarkings.sampleMonoTime = 10
  with structs.CarState.from_bytes(state.to_bytes()) as decoded:
    assert stock_lane_codes(decoded) == (0, 1)
    assert (decoded.leftLaneLine, decoded.rightLaneLine) == (24, 10)
    assert not stock_lane_sample_fresh(decoded, 9)
    assert stock_lane_sample_fresh(decoded, 10 + STOCK_LANE_MAX_AGE_NS)
    assert not stock_lane_sample_fresh(decoded, 11 + STOCK_LANE_MAX_AGE_NS)


def curvature_frames(left_counts, right_counts, *, left_invalid=False, right_invalid=False):
  left = bytearray(8)
  left[1] = 0x80 if left_invalid else 0x7F
  left[4:6] = (left_counts & 0xFFFF).to_bytes(2, "big")
  left[6] = 0xC0 | 1 << 3 | 2
  right = bytearray(8)
  right[0] = 0x01 if right_invalid else 0x00
  right[5:7] = (right_counts & 0xFFFF).to_bytes(2, "big")
  return [(TRAVERSE_LANE_ADDRESS, bytes(left), TRAVERSE_LANE_BUS), (TRAVERSE_RIGHT_LANE_ADDRESS, bytes(right), TRAVERSE_LANE_BUS)]


def test_line_curvature_is_negated_into_controlsd_sign():
  lane = TraverseStockLaneMarkings()
  now = 1_000_000_000
  assert lane.update([(now, curvature_frames(-5000, 2000))], now) == (1, 0)
  left, right = lane.curvatures(now)
  assert left == pytest.approx(5000 * LANE_CURVATURE_PER_COUNT)
  assert right == pytest.approx(-2000 * LANE_CURVATURE_PER_COUNT)


def test_line_curvature_invalid_flag_and_age():
  lane = TraverseStockLaneMarkings()
  now = 1_000_000_000
  lane.update([(now, curvature_frames(-5000, -5000, left_invalid=True))], now)
  left, right = lane.curvatures(now)
  assert math.isnan(left) and right == pytest.approx(5000 * LANE_CURVATURE_PER_COUNT)
  lane.update([(now + 1, curvature_frames(-5000, -5000, right_invalid=True))], now + 1)
  left, right = lane.curvatures(now + 1)
  assert left == pytest.approx(5000 * LANE_CURVATURE_PER_COUNT) and math.isnan(right)
  stale = now + 1 + STOCK_LANE_MAX_AGE_NS + 1
  assert all(math.isnan(k) for k in lane.curvatures(stale))
  # older or wrong-bus frames do not overwrite newer ones
  wrong_bus = [(a, d, 0) for a, d, _ in curvature_frames(100, 100)]
  lane.update([(now, curvature_frames(100, 100)), (now + 2, wrong_bus)], now + 2)
  assert lane.curvatures(now + 2)[0] == pytest.approx(5000 * LANE_CURVATURE_PER_COUNT)


def test_frames_read_together_vouch_for_neither_line():
  now = 1_000_000_000
  k = LANE_CURVATURE_PER_COUNT
  lane = TraverseStockLaneMarkings()
  lane.update([(now, curvature_frames(-5000, -5000))], now)
  assert lane.curvatures(now) == pytest.approx((5000 * k, 5000 * k))
  # the reader fell behind: two frames of the left line (and one of the right) in one call
  later = now + 80_000_000
  lane.update([(now + 40_000_000, curvature_frames(-5000, -9000)[:1]), (later, curvature_frames(-5000, -5000))], later)
  assert all(math.isnan(x) for x in lane.curvatures(later))
  assert lane.left_curvature[0] == later and lane.right_curvature[0] == later
  # a call without new frames keeps that; the next single frame of each line is used again
  lane.update([], later + 10)
  assert all(math.isnan(x) for x in lane.curvatures(later + 10))
  lane.update([(later + 40_000_000, curvature_frames(-7000, -7000))], later + 40_000_000)
  assert lane.curvatures(later + 40_000_000) == pytest.approx((7000 * k, 7000 * k))


def test_curvature_publisher_time_keeps_each_lines_age():
  lane = TraverseStockLaneMarkings()
  now = 1_000_000_000
  lane.update([(now, curvature_frames(-5000, -5000))], now)
  lane.update([(now + 30_000_000, curvature_frames(-5000, -5000)[:1])], now + 30_000_000)   # only the left line
  # replay: input clock now + 40 ms maps to publisher clock 9e9
  assert lane.curvature_publisher_ns(now + 40_000_000, 9_000_000_000) == (9_000_000_000 - 10_000_000,
                                                                         9_000_000_000 - 40_000_000)
  stale = now + STOCK_LANE_MAX_AGE_NS + 1
  assert lane.curvature_publisher_ns(stale, 9_000_000_000)[1] == 0
