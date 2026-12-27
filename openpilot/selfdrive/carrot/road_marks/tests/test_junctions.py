"""The junctions read in the road map: made up roads, in metres around the car, instead of the map."""
import json
import math
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks import junctions
from openpilot.selfdrive.carrot.road_marks.junctions import Junctions, Reader

LAT, LON, ZOOM = 37.5, 127., 15
SIZE = 40075016.686 * math.cos(math.radians(LAT)) / (1 << ZOOM)


class Map(Junctions):
  """roads: (kind, level, points in metres to the east and north of the car)"""
  def __init__(self, *roads):
    super().__init__(SimpleNamespace(max_zoom=ZOOM))
    s, n = math.sin(math.radians(LAT)), 1 << ZOOM
    x, y = (LON + 180) / 360 * n, (.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)) * n
    self.tile = int(x), int(y)
    self.lines = lambda a, b: [((np.array(p, float) * (1, -1) / SIZE + (x % 1, y % 1)), kind, level)
                               for kind, level, p in roads] if (a, b) == self.tile else []

  def north(self):
    return self.ahead(LAT, LON, 0.)


OURS = 'tertiary', 0, [(0, -100), (0, 0), (0, 200)]


def test_a_road_that_crosses_is_one_junction_with_two_sides():
  (s, arms, on), = Map(OURS, ('primary', 0, [(-100, 60), (100, 60)])).north()
  assert s == pytest.approx(60, abs=1.5) and on == pytest.approx(0, abs=.05)
  assert sorted(round(a, 1) for a, _, _ in arms) == [-1.6, 1.6] and {a[1:] for a in arms} == {(20., 4)}


def test_a_road_in_two_halves_is_one_junction():
  halves = [('primary', 0, [(-100, 52), (100, 52)]), ('primary', 0, [(100, 68), (-100, 68)])]
  (s, arms, _), = Map(OURS, *halves).north()
  assert s == pytest.approx(60, abs=1.5) and all(24 < wide < 30 for _, wide, _ in arms) and len(arms) == 2


def test_it_ends_at_a_road_across():
  (s, arms, on), = Map(('tertiary', 0, [(0, -100), (0, 50)]), ('secondary', 0, [(-100, 50), (0, 50), (100, 50)])).north()
  assert s == pytest.approx(50, abs=1.5) and on is None and len(arms) == 2


def test_a_bend_and_a_road_over_it_are_no_junctions():
  assert Map(('tertiary', 0, [(0, -100), (0, 50)]), ('tertiary', 0, [(0, 50), (60, 120), (120, 190)])).north() == []
  assert Map(OURS, ('primary', 1, [(-100, 60), (100, 60)])).north() == []


def test_the_car_the_other_way_round():
  (s, arms, _), = Map(OURS, ('residential', 0, [(0, -40), (80, -40)])).ahead(LAT, LON, 180.)
  assert s == pytest.approx(40, abs=1.5) and [round(a[0], 1) for a in arms] == [1.6]      # east is on the left


def test_no_road_nearby_and_a_motorway():
  assert Map(('tertiary', 0, [(50, -100), (50, 200)])).north() == []
  assert Map(('motorway', 0, OURS[2]), ('tertiary', 0, [(-100, 60), (100, 60)])).north() == []


@pytest.fixture
def comma(monkeypatch):
  """A comma that drives north with 10 m/s, and what its reader got."""
  now = SimpleNamespace(speed=10., opened=0, closed=0, map=True)
  sm = SimpleNamespace(update=lambda timeout: None)

  def position(sm):
    t = time.monotonic()
    return SimpleNamespace(latitude=LAT, longitude=LON, bearing=0., speed=now.speed, time=t - .2, fix_time=t - .2)

  def roads(latitude, longitude, path):
    now.opened += now.map
    return SimpleNamespace(source=SimpleNamespace(close=lambda: setattr(now, 'closed', now.closed + 1))) if now.map else None
  for name, module in {'openpilot.cereal.messaging': SimpleNamespace(SubMaster=lambda names: sm),
                       'openpilot.common.swaglog': SimpleNamespace(cloudlog=SimpleNamespace(exception=lambda text: None)),
                       'openpilot.selfdrive.navigation.helpers': SimpleNamespace(navigation_position=position),
                       'openpilot.selfdrive.navigation.local_roads': SimpleNamespace(KOREA_ROADS=None, local_roads=roads)}.items():
    monkeypatch.setitem(sys.modules, name, module)
    parent, _, child = name.rpartition('.')
    monkeypatch.setattr(sys.modules[parent] if parent in sys.modules else __import__(parent, fromlist=['x']), child, module, raising=False)
  monkeypatch.setattr(junctions, 'Junctions', lambda archive: Map(OURS, ('primary', 0, [(-100, 60), (100, 60)])))
  monkeypatch.setattr(Reader, 'EVERY', .01)
  monkeypatch.setattr(Reader, 'UNASKED', .3)
  return now


def wait(check, seconds=3.):
  end = time.monotonic() + seconds
  while not check() and time.monotonic() < end:
    time.sleep(.01)
  return check()


def test_the_reader_reads_only_while_somebody_asks(comma):
  reader = Reader()
  assert reader.read(False) is None and reader.thread is None
  assert wait(lambda: reader.read(True)) and comma.opened == 1
  told = json.loads(json.dumps(reader.read(True)))                     # it goes to the Jetson so
  (s, arms, on), = told['at']
  assert s == pytest.approx(58, abs=1.5) and len(arms) == 2 and abs(told['t'] - time.monotonic()) < .5      # 0.2 s since the fix
  thread = reader.thread
  assert wait(lambda: not thread.is_alive()) and comma.closed == 1
  assert wait(lambda: reader.read(True)) and reader.thread is not thread


def test_the_reader_without_a_map_or_in_a_car_that_stands(comma):
  comma.map = False
  assert not wait(lambda: Reader().read(True), .2)
  comma.map, comma.speed = True, 0.
  assert not wait(lambda: Reader().read(True), .2)
