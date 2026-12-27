"""The junctions read in the road map: made up roads, in metres around the car, instead of the map."""
import json
import math
import sys
import time
from collections import defaultdict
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


def test_a_bridge_of_ours_crosses_only_what_is_on_its_level():
  """The road's level is the one it has where the other one comes, not where the car is."""
  ours = [('tertiary', 0, [(0, -100), (0, 40)]), ('tertiary', 1, [(0, 40), (0, 80)]), ('tertiary', 0, [(0, 80), (0, 200)])]
  river, street = ('primary', 0, [(-100, 60), (100, 60)]), ('primary', 0, [(-100, 110), (100, 110)])
  assert [round(s) for s, _, _ in Map(*ours, river, street).north()] == [110]
  (s, _, _), = Map(*ours, ('primary', 1, [(-100, 60), (100, 60)])).north()
  assert s == pytest.approx(60, abs=1.5)


@pytest.mark.parametrize('begins', [(0., 20.), (.4, 5.), (0., 49.)])
def test_a_road_goes_on_in_the_next_tile_wherever_its_points_are(begins):
  """The next tile has the same road once more, from somewhere before the end of this one."""
  ours, cross = ('tertiary', 0, [(0, -100), (0, 50)]), ('primary', 0, [(-100, 90), (100, 90)])
  (s, _, on), = Map(ours, ('tertiary', 0, [begins, (0, 200)]), cross).north()
  assert s == pytest.approx(90, abs=1.5) and on is not None


def test_two_alleys_are_no_wide_road():
  """Two arms at one side are one road only if they are the halves of a divided one."""
  alleys = [('residential', 0, [(0, y), (80, y)]) for y in (52, 74)]
  assert [round(s) for s, _, _ in Map(OURS, *alleys).north()] == [52, 74]
  assert all(wide < 10 for _, arms, _ in Map(OURS, *alleys).north() for _, wide, _ in arms)


@pytest.mark.parametrize('back', [False, True])
def test_two_alleys_are_two_whichever_way_they_were_drawn(back):
  second = [(0, 70), (60, 70)]
  told = Map(OURS, ('residential', 0, [(0, 45), (60, 45)]), ('residential', 0, second[::-1] if back else second)).north()
  assert [(round(s), [wide for _, wide, _ in arms]) for s, arms, _ in told] == [(45, [6.5]), (70, [6.5])]


@pytest.mark.parametrize('order', [1, -1])
def test_the_car_right_where_one_piece_of_the_road_ends(order):
  pieces = [('tertiary', 0, [(0, -100), (0, 0)]), ('tertiary', 0, [(0, 0), (0, 200)])]
  (s, arms, on), = Map(*pieces[::order], ('primary', 0, [(-100, 50), (100, 50)])).north()
  assert s == pytest.approx(50, abs=1.5) and len(arms) == 2 and on is not None


def test_a_road_of_too_many_pieces_is_none(monkeypatch):
  """Only those beside ours are compared with it, and never more than so many."""
  far = ('primary', 0, [(4000 * t, 60) for t in np.linspace(0, 1, 50000)])
  assert [round(s) for s, _, _ in Map(OURS, far).north()] == [60]
  monkeypatch.setattr(junctions, 'MOST', 3)
  assert Map(('tertiary', 0, [(0, y) for y in range(-100, 201, 20)]), ('primary', 0, [(-100, 60), (100, 60)])).north() == []


def test_an_archive_with_too_fine_tiles_is_not_read():
  with pytest.raises(ValueError):
    Junctions(SimpleNamespace(max_zoom=20))


def test_the_car_the_other_way_round():
  (s, arms, _), = Map(OURS, ('residential', 0, [(0, -40), (80, -40)])).ahead(LAT, LON, 180.)
  assert s == pytest.approx(40, abs=1.5) and [round(a[0], 1) for a in arms] == [1.6]      # east is on the left


def test_no_road_nearby_and_a_motorway():
  assert Map(('tertiary', 0, [(50, -100), (50, 200)])).north() is None                   # that says nothing about the road
  assert Map(('motorway', 0, OURS[2]), ('tertiary', 0, [(-100, 60), (100, 60)])).north() == []


@pytest.fixture
def comma(monkeypatch):
  """A comma that drives north with 10 m/s, and what its reader got."""
  now = SimpleNamespace(speed=10., opened=0, closed=0, map=True)
  sm = SimpleNamespace(update=lambda timeout: None, recv_time=defaultdict(float), logMonoTime=defaultdict(int))

  def position(sm):
    t = time.monotonic()
    return SimpleNamespace(latitude=LAT, longitude=LON, bearing=0., speed=now.speed, time=t - .2, fix_time=t - .2)

  def roads(latitude, longitude, path):
    now.opened += now.map
    return SimpleNamespace(source=SimpleNamespace(close=lambda: setattr(now, 'closed', now.closed + 1))) if now.map else None
  for name, module in {'openpilot.cereal.messaging': SimpleNamespace(SubMaster=lambda names: sm),
                       'openpilot.common.swaglog': SimpleNamespace(cloudlog=SimpleNamespace(exception=lambda text: None)),
                       'openpilot.selfdrive.navigation.helpers': SimpleNamespace(navigation_position=position, latest_gps_source=lambda sm: 'gpsLocation'),
                       'openpilot.selfdrive.navigation.local_roads': SimpleNamespace(KOREA_ROADS=None, local_roads=roads)}.items():
    monkeypatch.setitem(sys.modules, name, module)
    parent, _, child = name.rpartition('.')
    monkeypatch.setattr(sys.modules[parent] if parent in sys.modules else __import__(parent, fromlist=['x']), child, module, raising=False)
  monkeypatch.setattr(junctions, 'Junctions', lambda archive: Map(OURS, ('primary', 0, [(-100, 60), (100, 60)])))
  monkeypatch.setattr(Reader, 'EVERY', .01)
  monkeypatch.setattr(Reader, 'UNASKED', .3)
  monkeypatch.setattr(Reader, 'START', .01)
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


def test_a_thread_that_cannot_be_started_is_tried_again_later(comma, monkeypatch):
  begun = []

  def start(self):
    begun.append(time.monotonic())
    raise RuntimeError("can't start new thread")
  monkeypatch.setattr(junctions.threading.Thread, 'start', start)
  monkeypatch.setattr(Reader, 'START', .1)
  reader = Reader()
  assert not wait(lambda: reader.read(True), .35) and 2 <= len(begun) <= 4 and min(np.diff(begun)) >= .1


def test_a_place_of_the_gps_is_as_old_as_the_gps_says(comma, monkeypatch):
  """The comma's position counts from when it was read here."""
  def position(sm):
    now = time.monotonic()
    sm.recv_time['gpsLocation'], sm.logMonoTime['gpsLocation'] = now, int((now - comma.late) * 1e9)
    return SimpleNamespace(latitude=LAT, longitude=LON, bearing=0., speed=10., time=now, fix_time=now)
  monkeypatch.setattr(sys.modules['openpilot.selfdrive.navigation.helpers'], 'navigation_position', position)
  comma.late = .8
  reader = Reader()
  assert wait(lambda: reader.read(True)) and reader.latest['at'][0][0] == pytest.approx(52., abs=1.6)
  for comma.late in (1.2, 61., -5.):
    assert not wait(lambda: Reader().read(True), .3)


def test_the_time_is_that_of_the_receiver_whose_place_it_is(comma, monkeypatch):
  """Two receivers are read at the same moment. The one that says no more than that it has no place is the newer one."""
  def position(sm):
    now = time.monotonic()
    for name, late in (('gpsLocation', .8), ('gpsLocationExternal', .02)):
      sm.recv_time[name], sm.logMonoTime[name] = now, int((now - late) * 1e9)
    return SimpleNamespace(latitude=LAT, longitude=LON, bearing=0., speed=15., time=now, fix_time=now)
  monkeypatch.setattr(sys.modules['openpilot.selfdrive.navigation.helpers'], 'navigation_position', position)
  reader = Reader()
  assert wait(lambda: reader.read(True)) and reader.latest['at'][0][0] == pytest.approx(48., abs=1.6)
