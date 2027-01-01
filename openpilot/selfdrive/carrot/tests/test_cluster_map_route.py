"""The route's line on the monitor's road map: it does not blink, and it ends when the route does."""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cluster"))

import cluster_map as MAP
from cluster_map_feed import WAY, MapSource

M = 1 / 110540   # a metre of latitude


class Drive:
  """The feed along a 3 km route to the north."""

  def __init__(self):
    self.source, self.now = MapSource(start=False), 100.0
    self.sm = NS(valid={"navRoute": True}, recv_time={"navRoute": 0.0}, route=None)
    self.message(7)

  def message(self, route_id, count=31):
    points = [NS(latitude=37.5 + i * 100 * M, longitude=127.0) for i in range(count)] if route_id else []
    self.sm.route = NS(carrotRouteId=route_id, coordinates=points, navigationSource="network-v2")
    self.sm.recv_time["navRoute"] = self.now

  def at(self, metres, *, side=0.0, told=True, position=True):
    """2 s on: how many points of the way are told."""
    self.now += 2.0
    if told:
      self.sm.recv_time["navRoute"] = self.now
    sm = type("SM", (), {"valid": self.sm.valid, "recv_time": self.sm.recv_time, "__getitem__": lambda _, name: self.sm.route})()
    here = NS(latitude=37.5 + metres * M, longitude=127.0 + side * M / np.cos(np.radians(37.5))) if position else None
    self.source._way(sm, here, self.now)
    raw = self.source.take()
    assert raw[:4] == WAY
    return (len(raw) - 4) // 16


@pytest.mark.parametrize("gap", [{"told": False}, {"side": 70.0}, {"position": False}])
def test_a_short_gap_does_not_take_the_way_off(gap):
  drive = Drive()
  assert drive.at(500) > 5
  assert all(drive.at(500 + 20 * i, **gap) > 5 for i in range(1, 5))
  assert drive.at(600) > 5


@pytest.mark.parametrize("gap,seconds", [({"told": False}, 10), ({"side": 70.0}, 10), ({"position": False}, 30)])
def test_a_long_one_does(gap, seconds):
  drive = Drive()
  drive.at(500)
  told = [drive.at(500, **gap) for _ in range(seconds // 2 + 3)]
  assert told[-1] == 0


def test_the_end_of_the_route():
  drive = Drive()
  drive.at(500)
  drive.message(0)
  told = [drive.at(500) for _ in range(8)]
  assert told[0] > 5 and told[-1] == 0


def test_a_new_route_is_there_at_once():
  drive = Drive()
  drive.at(500)
  drive.message(8, count=6)
  assert drive.at(100) == 6


def test_one_position_too_far_ahead_does_not_hide_it():
  drive = Drive()
  drive.at(500)
  drive.at(590)                                 # wrong by 90 m
  drive.at(505)
  assert drive.source.part_at == drive.now      # found anew, not only held


def car_beside(metres):
  car = MAP.CarOnMap()
  car.latitude, car.heading = 37.5, 0.0
  car.place = np.array([2000.5 + metres / MAP.metres_per_tile(37.5), 1000.5])
  return car


def test_the_line_stays_for_a_moment_beside_the_route():
  route, line = np.array([[2000.5, 1000.6], [2000.5, 999.5]]), MAP.SteadyRoute()
  assert line(car_beside(70), route, 0.0) is None          # never been on it
  assert line(car_beside(5), route, 1.0) is not None
  assert line(car_beside(70), route, 5.0) is not None
  assert line(car_beside(200), route, 6.0) is None
  assert line(car_beside(70), route, 12.0) is None


def test_every_mode_has_the_same_line():
  pytest.importorskip("pyray")
  import cluster_map_draw
  from hlv import cluster_ar_draw, view
  view.set_map_route(MAP.ROUTE_COLOR, MAP.SteadyRoute)
  assert cluster_map_draw.MAP_ROUTE == cluster_ar_draw.MAP_ROUTE == MAP.ROUTE_COLOR
  assert type(cluster_ar_draw.MAP.route_ahead).__name__ == "SteadyRoute"
