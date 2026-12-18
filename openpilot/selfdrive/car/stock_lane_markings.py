"""Receive-only Traverse stock camera lane classification."""

import math
import time

TRAVERSE_LANE_ADDRESS = 0x352  # F_Vision_Environment_3
TRAVERSE_RIGHT_LANE_ADDRESS = 0x351  # F_Vision_Environment_2
TRAVERSE_LANE_BUS = 1
STOCK_LANE_MAX_AGE_NS = 250_000_000
UNKNOWN_LANES = (-1, -1)
# Lane line curvature: 0x352 bytes 4-5 (left line), 0x351 bytes 5-6 (right line), signed big-endian, about 1.9e-6 1/m per
# count with + to the left; each frame carries its own line's invalid flag (0x352 byte 1 bit 7, 0x351 byte 0 bit 0).
# Measured 2026-11-27 (r 0.89 against the car's path in steady curves) and 2026-12-17: over 12/16-17 Traverse drives the
# negated value follows controlsState.curvature with r 0.97, slope 1.09. Published in controlsd's sign (negated).
LANE_CURVATURE_PER_COUNT = 1.9e-6
NO_CURVATURES = (math.nan, math.nan)


def _lane_code(raw: int) -> int:
  return 1 if raw == 1 else 0 if raw == 2 else -1


def _s16(data, i: int) -> int:
  v = (data[i] << 8) | data[i + 1]
  return v - 0x10000 if v & 0x8000 else v


def lane_boottime_ns() -> int:
  # Match pandad's nanos_since_boot(), including time spent suspended.
  clock = getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)
  return time.clock_gettime_ns(clock)


class TraverseStockLaneMarkings:
  def __init__(self):
    self.sample_ns = -1
    self.codes = UNKNOWN_LANES
    # per line: (sample time, curvature or nan when the camera flags the line invalid)
    self.left_curvature = (-1, math.nan)
    self.right_curvature = (-1, math.nan)

  def update(self, can_packets, now_ns: int) -> tuple[int, int]:
    # every new frame of each line since the last call
    new_left: list[tuple[int, float]] = []
    new_right: list[tuple[int, float]] = []
    for sample_ns, frames in can_packets:
      if not 0 <= now_ns - sample_ns <= STOCK_LANE_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if bus != TRAVERSE_LANE_BUS or len(data) != 8:
          continue
        if address == TRAVERSE_LANE_ADDRESS:
          if sample_ns >= self.sample_ns:
            marking = data[6]
            self.codes = (_lane_code((marking >> 3) & 7), _lane_code(marking & 7))
            self.sample_ns = sample_ns
          if sample_ns > self.left_curvature[0]:
            invalid = bool(data[1] & 0x80)
            new_left.append((sample_ns, math.nan if invalid else -_s16(data, 4) * LANE_CURVATURE_PER_COUNT))
        elif address == TRAVERSE_RIGHT_LANE_ADDRESS and sample_ns > self.right_curvature[0]:
          invalid = bool(data[0] & 0x01)
          new_right.append((sample_ns, math.nan if invalid else -_s16(data, 5) * LANE_CURVATURE_PER_COUNT))
    if len(new_left) > 1 or len(new_right) > 1:
      # the reader fell behind (frames come every 40 ms): a frame between two publishes would be lost, and with it which
      # left and right frames went together, so neither line is vouched for until its next frame
      self.left_curvature = (max([ns for ns, _ in new_left] + [self.left_curvature[0]]), math.nan)
      self.right_curvature = (max([ns for ns, _ in new_right] + [self.right_curvature[0]]), math.nan)
    else:
      if new_left:
        self.left_curvature = new_left[0]
      if new_right:
        self.right_curvature = new_right[0]
    return self.codes if 0 <= now_ns - self.sample_ns <= STOCK_LANE_MAX_AGE_NS else UNKNOWN_LANES

  def curvatures(self, now_ns: int) -> tuple[float, float]:
    """(left, right) line curvature in controlsd's sign, nan for a line that is invalid or older than the max age."""
    return tuple(k if 0 <= now_ns - ns <= STOCK_LANE_MAX_AGE_NS else math.nan
                 for ns, k in (self.left_curvature, self.right_curvature))

  def curvature_publisher_ns(self, input_now_ns: int, publisher_now_ns: int) -> tuple[int, int]:
    """Each line's newest frame time in the publisher's boot clock (0 when none is within the max age), so the reader
    can check the age again when it uses the value."""
    out = []
    for ns, _ in (self.left_curvature, self.right_curvature):
      age = input_now_ns - ns
      out.append(max(0, publisher_now_ns - age) if ns > 0 and 0 <= age <= STOCK_LANE_MAX_AGE_NS else 0)
    return out[0], out[1]

  def publisher_sample_ns(self, input_now_ns: int, publisher_now_ns: int) -> int:
    age = input_now_ns - self.sample_ns
    if self.sample_ns > 0 and 0 <= age <= STOCK_LANE_MAX_AGE_NS:
      return max(0, publisher_now_ns - age)
    return 0


def stock_lane_codes(car_state) -> tuple[int, int] | None:
  """None is legacy/unsupported; a supported car never falls back to ONNX."""
  markings = getattr(car_state, "stockLaneMarkings", None)
  if getattr(markings, "supported", False):
    return markings.left, markings.right
  return None


def stock_lane_sample_fresh(car_state, now_ns: int | None = None) -> bool:
  markings = getattr(car_state, "stockLaneMarkings", None)
  sample_ns = getattr(markings, "sampleMonoTime", 0)
  if sample_ns <= 0:
    return False
  if now_ns is None:
    now_ns = lane_boottime_ns()
  return 0 <= now_ns - sample_ns <= STOCK_LANE_MAX_AGE_NS
