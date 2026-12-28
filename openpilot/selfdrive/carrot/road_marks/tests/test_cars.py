"""Boxes in a picture become places on the road: here cars that are known are looked at through the camera's own geometry."""
import itertools
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.basedir import BASEDIR
from openpilot.common.transformations.camera import get_view_frame_from_road_frame
from openpilot.selfdrive.carrot.road_marks import cars as C

ROOT = Path(BASEDIR)
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster') if str(ROOT / part) not in sys.path]
import hud_marks  # noqa: E402
from cluster_ar import FOCAL  # noqa: E402
from cluster_roadmarks import read_message  # noqa: E402

C4, C3X = sorted(FOCAL)
STEP = .15


def camera(size=C4, nod=0.):
  return C.Camera(get_view_frame_from_road_frame(0., .03 + nod, 0., 1.3), FOCAL[size], *size)


def box(cam, x, y, size, way=0., kind='car', sure=.9):
  """as the network would tell of one whose near end is at x, y (left), who looks into that direction"""
  at = C.corners(size)
  at[:, 0] -= size[0] / 2 * (way != 0)
  c, s = math.cos(way), math.sin(way)
  at = np.stack([at[:, 0] * c - at[:, 1] * s + x + size[0] / 2 * (way != 0), at[:, 0] * s + at[:, 1] * c + y, at[:, 2]], 1)
  seen = cam.see(at)
  low, high = np.maximum(seen.min(0), 0), np.minimum(seen.max(0), (cam.width, cam.height))
  return kind, sure, *low, *high


def look(cars, cam, n, *boxes, speed=15., turn=0., way=None):
  return cars.see(100 + n * STEP, [one for one in boxes if one[4] > one[2] and one[5] > one[3]], cam, speed, turn, way)


@pytest.mark.parametrize('size', [C4, C3X], ids=str)
@pytest.mark.parametrize('x, y', [(8., 0.), (15., 3.4), (25., -3.4), (45., 3.4), (70., 0.)])
def test_a_car_is_where_it_is(size, x, y):
  cars, cam = C.Cars(), camera(size)
  if abs(y) > (x + .5) * size[0] / 2 / FOCAL[size]:
    pytest.skip('not in the picture')
  for n in range(12):
    said = look(cars, cam, n, box(cam, x + 2. * n * STEP, y, (4.6, 1.9, 1.55)))
    assert bool(said) == (n >= 1)                          # one look may be wrong
  one, = said
  assert one['kind'] == 'car' and one['x'] == pytest.approx(x + 22 * STEP, rel=.08) and one['y'] == pytest.approx(-y, abs=.35)
  assert one['speed'] == pytest.approx(17., abs=1.5) and abs(one['across']) < 1.


def test_a_nod_of_the_camera_moves_nobody_far():
  for nod in (-.005, .005):                                 # by the road alone it would be 40 m or 90 m
    cars = C.Cars()
    for n in range(6):
      said = look(cars, camera(), n, box(camera(nod=nod), 55., 0., (4.6, 1.9, 1.55)))
    assert said[0]['x'] == pytest.approx(55., rel=.12)


def test_who_crosses_fast_is_one_all_the_time():
  """15 m/s across our way: he has moved by half his length from one look to the next"""
  cars, cam, names, said = C.Cars(), camera(), set(), []
  for n in range(10):
    y = 12. - 15. * n * STEP
    said = look(cars, cam, n, box(cam, 25., y, (4.6, 1.9, 1.55), math.pi / 2), speed=0.)
    names |= {one['id'] for one in said}
  assert len(names) == 1 and said[0]['across'] == pytest.approx(15., abs=3.) and abs(said[0]['speed']) < 3.


def test_two_beside_each_other_keep_their_numbers():
  cars, cam, seen = C.Cars(), camera(), {}
  for n in range(20):
    both = [box(cam, 30. - n * .3, 3.4, (4.6, 1.9, 1.55)), box(cam, 30. + n * .3, -3.4, (4.6, 1.9, 1.55))]
    for one in look(cars, cam, n, *(both if n % 2 else both[::-1])):
      seen.setdefault(one['id'], set()).add(one['y'] > 0)
  assert len(seen) == 2 and all(len(sides) == 1 for sides in seen.values())


def test_a_lorry_and_a_person_are_told_as_such_and_a_bollard_is_not_told():
  cars, cam = C.Cars(), camera()
  for n in range(6):
    said = look(cars, cam, n, box(cam, 30., 3.4, (9., 2.4, 3.2), kind='truck'), box(cam, 14., -4., (.5, .6, 1.7), kind='ped', sure=.6),
                box(cam, 12., 4.5, (.2, .2, .9), kind='ped', sure=.6), speed=0.)
  assert {one['kind'] for one in said} == {'truck', 'ped'} and len(said) == 2
  assert next(one for one in said if one['kind'] == 'ped')['x'] == pytest.approx(14., rel=.1)


def test_one_that_is_cut_off_by_the_edge_does_not_come_nearer_or_wider():
  cars, cam, at = C.Cars(), camera(), []
  for n in range(20):                                       # we pass him, he leaves the picture on the left
    x = 14. - n * .6
    said = look(cars, cam, n, box(cam, x, 3.4, (4.6, 1.9, 1.55)), speed=15.)
    at += [(x, one['x'], one['y']) for one in said if x > 4]
  assert len(at) > 10 and all(told == pytest.approx(x, abs=.25 * x) and abs(y + 3.4) < 1.2 for x, told, y in at)


def test_who_is_lost_for_a_moment_is_the_same_and_who_is_gone_is_not():
  cars, cam = C.Cars(), camera()
  one = box(cam, 20., 0., (4.6, 1.9, 1.55))
  first = [look(cars, cam, n, one) for n in range(5)][-1][0]['id']
  assert look(cars, cam, 5) == [] and look(cars, cam, 6, one)[0]['id'] == first
  assert all(look(cars, cam, n) == [] for n in range(7, 14)) and cars.all == []
  assert look(cars, cam, 14, one) == [] and look(cars, cam, 15, one)[0]['id'] != first


def test_what_the_network_is_not_sure_of_begins_nothing():
  cars, cam = C.Cars(), camera()
  assert all(look(cars, cam, n, box(cam, 20., 0., (4.6, 1.9, 1.55), sure=.4)) == [] for n in range(6))
  look(cars, cam, 6, box(cam, 20., 0., (4.6, 1.9, 1.55)))
  assert look(cars, cam, 7, box(cam, 20., 0., (4.6, 1.9, 1.55), sure=.3))      # but goes on with one


def test_a_time_that_goes_back_begins_anew():
  cars, cam = C.Cars(), camera()
  for n in itertools.chain(range(5), (-900,)):
    said = look(cars, cam, n, box(cam, 20., 0., (4.6, 1.9, 1.55)))
  assert said == [] and len(cars.all) == 1


def test_what_was_seen_goes_with_the_road_as_long_as_it_is_fresh():
  """hud_marks.Finder: the boxes come after the picture, and nothing is said of them when they are old."""
  finder, cam = hud_marks.Finder(None), camera()
  finder.view = None, get_view_frame_from_road_frame(0., .03, 0., 1.3)
  finder.model = [None] * 6
  finder.model[-2] = np.stack([np.linspace(0, 60, 33), np.zeros(33)])
  finder.marks = SimpleNamespace(time=None, speed=15., turn=0., message=lambda: dict(laneCount=0), signal=0, changes=0)
  boxes = [box(cam, 20., -3.4, (4.6, 1.9, 1.55))]
  finder.see(100., C4, boxes)                                # nothing is known of the road yet
  assert finder.others_seen == ([], None)
  for n in range(4):
    finder.marks.time = 100. + n * STEP
    finder.see(100. + n * STEP, C4, boxes)
  finder.see(100.7, (640, 480), boxes)                       # a camera that nobody knows
  others, when = finder.others_seen
  assert len(others) == 1 and when == pytest.approx(100.45)
  message = log.Event.new_message(roadMarks=dict(valid=True, timestampEof=round(100.5e9), others=others, othersEof=round(when * 1e9))).roadMarks
  message = read_message(message, 7., .1, 7.)
  assert message.others[0].x == pytest.approx(20., rel=.1) and message.others[0].y == pytest.approx(3.4, abs=.4) and message.others_t == pytest.approx(100.45)
