import capnp
import pytest
from pathlib import Path

from openpilot.selfdrive.car.lane_context import (
  EDGE_MAX_AGE_NS, LINE_MAX_AGE_NS, LaneContextValues, TraverseLaneContext, clear_lane_context, decode_road_edge, decode_second_line,
  fill_lane_context,
)

NOW = 10_000_000_000


def line(address, kind, quality, bus=1):
  return address, bytes([kind << 2 | 0x01, 0, 0, 0, 0, 0, 0, quality << 1]), bus


def edge(address, raw, preview=6, bus=1):
  return address, bytes([2 << 6 | preview << 2, 0, 0, 0, 0, 0, 0, raw & 0xFF]), bus


def test_decoders():
  assert decode_second_line(line(0x354, 6, 127)[1]) == (6, 127)
  assert decode_second_line(bytes(7)) is None
  assert decode_road_edge(edge(0x47E, -48)[1]) == pytest.approx(-4.8)
  assert decode_road_edge(edge(0x47F, 127)[1]) == pytest.approx(12.7)
  assert decode_road_edge(edge(0x47E, -48, preview=0)[1]) is None   # radar has no edge


def test_update_sides_buses_and_freshness():
  context = TraverseLaneContext()
  frames = [line(0x354, 2, 127), line(0x355, 1, 42), edge(0x47F, 87), edge(0x47E, -61),
            line(0x354, 1, 127, bus=0), edge(0x47E, -20, bus=2)]
  values = context.update([(NOW, frames)], NOW)
  assert (values.left_line, values.right_line) == ((2, 127), (1, 42))
  assert values.left_edge == pytest.approx(8.7) and values.right_edge == pytest.approx(-6.1)
  assert values.left_line_ns == NOW and values.right_edge_ns == NOW
  # Lines and edges age out separately.
  later = NOW + LINE_MAX_AGE_NS + 1
  values = context.update([], later)
  assert (values.left_line, values.right_line, values.left_line_ns) == (None, None, 0)
  assert values.right_edge == pytest.approx(-6.1) and values.right_edge_ns == NOW
  assert context.update([], NOW + EDGE_MAX_AGE_NS + 1) == LaneContextValues()


def test_edge_loss_clears_and_old_frames_do_not_win():
  context = TraverseLaneContext()
  context.update([(NOW, [edge(0x47E, -61)])], NOW)
  values = context.update([(NOW + 1, [edge(0x47E, -61, preview=0)])], NOW + 1)
  assert values.right_edge is None and values.right_edge_ns == NOW + 1   # an observation of "no edge"
  # A late batch older than the latest sample changes nothing.
  values = context.update([(NOW, [edge(0x47E, -30)])], NOW + 2)
  assert values.right_edge is None and values.right_edge_ns == NOW + 1


@pytest.fixture(scope='module')
def car():
  base = Path(__file__).resolve().parents[4] / 'opendbc_repo/opendbc/car'
  # Own parser: another test module may already hold these schema ids in the global loader.
  return capnp.SchemaParser().load(str(base / 'car.capnp'), imports=[str(base), str(base / 'include')])


def test_fill_and_clear(car):
  state = car.CarState.new_message()
  assert state.laneContext.secondLeftType == -1 and state.laneContext.secondRightType == -1
  values = LaneContextValues((2, 127), None, 8.7, -6.1, NOW, NOW + 5)
  fill_lane_context(state.laneContext, values, True)
  context = state.laneContext
  assert context.valid and (context.secondLeftType, context.secondLeftQuality) == (2, 127)
  assert (context.secondRightType, context.secondRightQuality) == (-1, 0)
  assert context.leftRoadEdgeValid and context.rightRoadEdgeValid
  assert context.rightRoadEdgeM == pytest.approx(-6.1, abs=1e-5)
  assert (context.secondLeftMonoTime, context.rightRoadEdgeMonoTime) == (NOW, NOW + 5)
  fill_lane_context(context, values, False)   # CAN invalid
  assert not context.valid and context.secondLeftType == -1 and not context.rightRoadEdgeValid
  assert (context.secondLeftMonoTime, context.rightRoadEdgeMonoTime) == (0, 0)
  fill_lane_context(context, values, True)
  clear_lane_context(context)
  assert not context.valid and not context.leftRoadEdgeValid and context.leftRoadEdgeM == 0.0
