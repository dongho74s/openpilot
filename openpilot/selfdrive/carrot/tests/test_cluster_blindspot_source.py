"""Only the car's own blind-spot signal lights the zone on the monitor."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_route_replay as R


def lead(x, y, prob=0.95):
  return NS(x=[x], y=[y], v=[15.0], a=[0.0], t=[0.0], xStd=[1.0], yStd=[0.3], vStd=[1.0], aStd=[1.0], prob=prob, probTime=0.0)


def frame(signal, *leads):
  parser = next(c for c in vars(R).values() if isinstance(c, type) and hasattr(c, "_frame_from_car_state"))()
  parser._update_model_v2(NS(leadsV3=list(leads)), 10.0)
  return parser, parser._frame_from_car_state(NS(vEgo=15.0, leftBlindspot=signal == "left", rightBlindspot=signal == "right"), 10.01)


@pytest.mark.parametrize("x,y", [(8.0, -3.4), (30.0, 3.4), (45.0, -3.4)])
def test_a_car_ahead_in_the_next_lane_is_not_in_the_blind_spot(x, y):
  parser, shown = frame(None, lead(x, y))
  assert parser.model_detections                       # it is seen, and drawn where it is
  assert not shown.left_blindspot and not shown.right_blindspot


@pytest.mark.parametrize("side", ["left", "right"])
def test_the_cars_own_signal_lights_its_side(side):
  _, shown = frame(side)
  assert (shown.left_blindspot, shown.right_blindspot) == (side == "left", side == "right")
