"""Receive-only Traverse inputs for the current-lane estimate (logged, never used for control).

All frames are on bus1 (TRAVERSE_CAN_BITMAP_APPENDIX.md, 2026-11-05/11-27 log checks):
- 0x354 / 0x355 (second line left / right, 25 Hz): byte0 bits4-2 marker type, 0 none / 1 solid / 2 dashed /
  6 a barrier or road-edge structure (likely) / 5 rare, unknown. byte7 bits7-1 quality, seen as 0, 42 or 127.
  The second-left line is often the oncoming lane's line beyond the centre line, not a lane of ours.
- 0x47E / 0x47F (radar road edge right / left, ~14 Hz): byte7 signed x0.1 m lateral distance to the edge, right
  negative and left positive (the left value saturates at 12.7 m). byte0 bits5-2 preview distance, 0 = no edge.

The estimate (selfdrive/carrot/lane_index.py) uses the second-left line and the right edge. The second-right line
and the left edge are logged for later analysis only.
"""
from dataclasses import dataclass

SECOND_LINE_ADDRESSES = (0x354, 0x355)  # left, right
ROAD_EDGE_ADDRESSES = (0x47F, 0x47E)    # left, right
LANE_CONTEXT_BUS = 1
LINE_MAX_AGE_NS = 250_000_000
EDGE_MAX_AGE_NS = 500_000_000


@dataclass(frozen=True)
class LaneContextValues:
  left_line: tuple | None = None   # (type, quality)
  right_line: tuple | None = None
  left_edge: float | None = None   # metres, left +
  right_edge: float | None = None  # metres, right -
  left_line_ns: int = 0            # CAN receive time of the 0x354 frame behind left_line (0: stale)
  right_edge_ns: int = 0           # CAN receive time of the latest fresh 0x47E frame, with or without an edge (0: stale)


def _signed8(value: int) -> int:
  return value - 256 if value > 127 else value


def decode_second_line(data: bytes) -> tuple[int, int] | None:
  """(marker type 0..7, quality 0..127) or None for a frame of the wrong length."""
  if len(data) != 8:
    return None
  return (data[0] >> 2) & 7, data[7] >> 1


def decode_road_edge(data: bytes) -> float | None:
  """Lateral distance to the radar road edge in metres (left +, right -), or None when the radar has no edge."""
  if len(data) != 8 or (data[0] >> 2) & 15 == 0:
    return None
  return _signed8(data[7]) * 0.1


class TraverseLaneContext:
  def __init__(self):
    self.lines = [None, None]       # (type, quality) left, right
    self.line_ns = [-1, -1]
    self.edges = [None, None]       # metres, left, right; None also when the latest frame had no edge
    self.edge_ns = [-1, -1]

  def update(self, can_packets, now_ns: int) -> LaneContextValues:
    for sample_ns, frames in can_packets:
      if sample_ns > now_ns or now_ns - sample_ns > EDGE_MAX_AGE_NS:
        continue
      for address, data, bus in frames:
        if bus != LANE_CONTEXT_BUS:
          continue
        if address in SECOND_LINE_ADDRESSES:
          side = SECOND_LINE_ADDRESSES.index(address)
          line = decode_second_line(data)
          if line is not None and sample_ns >= self.line_ns[side]:
            self.lines[side], self.line_ns[side] = line, sample_ns
        elif address in ROAD_EDGE_ADDRESSES and len(data) == 8:
          side = ROAD_EDGE_ADDRESSES.index(address)
          if sample_ns >= self.edge_ns[side]:
            self.edges[side], self.edge_ns[side] = decode_road_edge(data), sample_ns

    lines = [self.lines[i] if 0 <= now_ns - self.line_ns[i] <= LINE_MAX_AGE_NS else None for i in range(2)]
    edge_fresh = [0 <= now_ns - self.edge_ns[i] <= EDGE_MAX_AGE_NS for i in range(2)]
    return LaneContextValues(lines[0], lines[1], self.edges[0] if edge_fresh[0] else None,
                             self.edges[1] if edge_fresh[1] else None,
                             self.line_ns[0] if lines[0] is not None else 0,
                             self.edge_ns[1] if edge_fresh[1] else 0)


def fill_lane_context(context, values: LaneContextValues | None, can_ok: bool) -> None:
  values = values if can_ok and values is not None else LaneContextValues()
  context.valid = can_ok
  context.secondLeftType, context.secondLeftQuality = values.left_line if values.left_line is not None else (-1, 0)
  context.secondRightType, context.secondRightQuality = values.right_line if values.right_line is not None else (-1, 0)
  context.leftRoadEdgeValid = values.left_edge is not None
  context.leftRoadEdgeM = values.left_edge if values.left_edge is not None else 0.0
  context.rightRoadEdgeValid = values.right_edge is not None
  context.rightRoadEdgeM = values.right_edge if values.right_edge is not None else 0.0
  context.secondLeftMonoTime = max(0, values.left_line_ns)
  context.rightRoadEdgeMonoTime = max(0, values.right_edge_ns)


def clear_lane_context(context) -> None:
  fill_lane_context(context, None, False)
