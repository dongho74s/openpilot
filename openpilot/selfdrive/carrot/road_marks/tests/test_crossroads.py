"""Junctions of the map in the tidy road: on a straight road with kerbs 6 m beside the car, which drives along the x axis."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.marks import RoadMarks
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Row, Tidy

X = np.linspace(0, 192, 33)
CROSS = [(1.57, 14., 3), (-1.57, 14., 3)]


class Drive:
  def __init__(self, kerb=lambda x: np.full(len(x), 6.)):
    self.kerb, self.tidy, self.time, self.pose = kerb, Tidy(), 0., np.zeros(3)
    self.road, self.light, self.things, self.lines = SimpleNamespace(count=2, index=1), 100., [], []
    self.posts = SimpleNamespace(posts=[])

  world, ahead = RoadMarks.world, RoadMarks.ahead

  def go(self, seconds, speed=10., told=None, turn=0.):
    """told: the junctions by their place in the world"""
    out = None
    for _ in range(round(seconds * 10)):
      self.time += .1
      self.pose = self.pose + (speed * .1 * math.cos(self.pose[2]), speed * .1 * math.sin(self.pose[2]), turn * .1)
      self.tidy.carry(self)
      if self.tidy.middle is None:
        self.tidy.middle = np.zeros(len(ALONG))
      self.tidy.pose, self.tidy.want = self.pose.copy(), {0, 1}
      at = self.pose[0]
      for edge in self.tidy.edges:
        edge.see(X, self.kerb(X + at), .3, 1.7, False)
      if told is not None:
        self.tidy.crossroads.hear([(s - at, arms, on) for s, arms, on in told], self.tidy, self)
      self.tidy.crossroads.settle(self.tidy, self)
      out = self.tidy.tell(self)
    return out

  def walk(self, x, length=4.):
    self.tidy.rows.append(Row(9, np.array([x, 0.]), kind='crosswalk', bad=0, good=9, tilted=False, length=length, skew=0., color='white', left=0, right=1))


def points(values):
  return np.array(values).reshape(-1, 2)


def test_without_a_map_there_is_none():
  said = Drive().go(2.)
  assert (said['sides'], said['leftOpen'], said['rightOpen'], said['roadEnd'], said['open']) == ([], [], [], 0., [])


def test_two_sides_begin_and_end_at_our_kerb():
  drive = Drive()
  said = drive.go(3., told=[(80., CROSS, 0.)])
  assert len(said['sides']) == 2 and all(s['alpha'] == 1. and s['centerLine'] for s in said['sides'])
  for side in said['sides']:
    near, far = points(side['near']), points(side['far'])
    sign = np.sign(near[0, 1])
    assert len(near) == len(far) and near[0, 1] == pytest.approx(sign * 6, abs=.1) == pytest.approx(far[0, 1], abs=.1)
    opened = said['rightOpen' if sign > 0 else 'leftOpen']
    assert opened == pytest.approx([near[0, 0], far[0, 0]], abs=.1)
    assert near[-1, 0] == pytest.approx(50 - 7, abs=.3) and far[-1, 0] == pytest.approx(50 + 7, abs=.3)      # as wide as the map says
    assert abs(near[-1, 1]) == pytest.approx(abs(far[-1, 1]), abs=.1) and abs(near[-1, 1]) > 30
    assert (np.diff(near[:, 0]) >= -.03).all() and (np.diff(far[:, 0]) <= .03).all() and near[0, 0] < far[0, 0]
  assert len(said['open']) == 2 and said['open'][0] < 50 < said['open'][1] and said['roadEnd'] == 0.


def test_it_stays_where_it_is_on_the_ground():
  drive = Drive()
  first = drive.go(3., told=[(80., CROSS, 0.)])
  before = drive.pose[0]
  then = drive.go(2., told=[(80. + 3 * (n % 2), CROSS, 0.) for n in range(1)])
  for a, b in zip(first['sides'], then['sides'], strict=True):
    assert a['id'] == b['id'] and np.abs(points(a['near']) + (before, 0) - points(b['near']) - (drive.pose[0], 0)).max() < .3


def test_a_crosswalk_tells_where_it_begins():
  drive = Drive()
  drive.go(2., told=[(80., CROSS, 0.)])
  drive.walk(58.)
  said = drive.go(1.5, told=[(80., CROSS, 0.)])
  near = points(said['sides'][0]['near'])
  assert near[0, 0] + drive.pose[0] == pytest.approx(61., abs=.5)
  low, high = said['open'][:2]
  assert low + drive.pose[0] < 56.5 and high + drive.pose[0] > 94.5 and len(said['open']) == 2      # one opening from the crosswalk on


def test_our_road_ends_at_the_far_kerb():
  drive = Drive()
  said = drive.go(3., told=[(80., CROSS, None)])
  assert said['roadEnd'] == pytest.approx(57., abs=.3)
  for side in said['sides']:
    assert np.ptp(points(side['far'])[:, 0]) < .2                 # straight across
  assert said['leftOpen'][1] == said['rightOpen'][1] == said['open'][-1] == 1000.
  assert len(Drive().go(3., told=[(80., CROSS[:1], None)])['rightOpen']) == 2      # nor a kerb on the side without a road


def test_a_lane_beside_a_house_only_where_the_kerb_is_open():
  service = [(80., [(1.57, 5., 0)], 0.)]
  assert Drive().go(3., told=service)['sides'] == []
  said = Drive(lambda x: np.where((x > 74) & (x < 86), 25., 6.)).go(3., told=service)
  side, = said['sides']
  assert not side['centerLine'] and points(side['near'])[0, 1] < 0 and said['rightOpen'] == [] == said['open']


def test_what_the_map_no_longer_tells_goes():
  drive = Drive()
  assert drive.go(2.5, told=[(90., CROSS, 0.)])['sides']
  assert drive.go(1.5, told=[])['sides'] == []


def test_it_goes_once_the_car_is_through():
  drive = Drive()
  drive.go(7., told=[(80., CROSS, 0.)])
  assert drive.go(1.2, told=[])['sides'] and drive.go(3., told=[])['sides'] == []


def test_in_a_turn_the_ground_is_still_there():
  drive = Drive()
  drive.go(3., speed=20., told=[(80., CROSS, None)])
  drive.tidy.middle, drive.tidy.carry = None, lambda marks: None
  drive.pose = np.array([72., 0., .8])
  said = drive.tidy.tell(drive)
  assert said['center'] == [] == said['leftOpen'] and said['roadEnd'] != 0. and len(said['sides']) == 2
  inner = points(said['sides'][0]['inner'])
  assert inner.shape == (2, 2) and np.hypot(*(inner[1] - inner[0])) == pytest.approx(87 - 64.7, abs=2.)
