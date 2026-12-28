"""Junctions of the map in the tidy road: on a straight road with kerbs 6 m beside the car, which drives along the x axis."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.calm import Calm
from openpilot.selfdrive.carrot.road_marks.marks import RoadMarks
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Row, Tidy

X = np.linspace(0, 192, 33)
CROSS = [(1.57, 14., 3), (-1.57, 14., 3)]


class Drive:
  def __init__(self, kerb=lambda x: np.full(len(x), 6.)):
    self.kerb, self.tidy, self.time, self.pose = kerb, Tidy(), 0., np.zeros(3)
    self.road, self.light, self.things, self.lines = SimpleNamespace(count=2, index=1), 100., [], []
    self.posts, self.speed, self.turn, self.plan, self.signal = SimpleNamespace(posts=[]), 0., 0., None, 0
    self.way = None                               # what the model means to do, in the world

  world, ahead = RoadMarks.world, RoadMarks.ahead

  def go(self, seconds, speed=10., told=None, turn=0.):
    """told: the junctions by their place in the world"""
    out, self.speed, self.turn = None, speed, turn
    for _ in range(round(seconds * 10)):
      self.time += .1
      self.pose = self.pose + (speed * .1 * math.cos(self.pose[2]), speed * .1 * math.sin(self.pose[2]), turn * .1)
      self.tidy.carry(self)
      if self.tidy.middle is None:
        self.tidy.middle = np.zeros(len(ALONG))
      self.tidy.pose, self.tidy.want = self.pose.copy(), {0, 1}
      at = self.pose[0]
      self.plan = None if self.way is None else (self.time, self.way[np.argmin(np.hypot(*(self.way - self.pose[:2]).T)):])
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


@pytest.mark.parametrize('begins', [90., 34.])
def test_what_the_map_no_longer_tells_goes(begins):
  drive = Drive()
  assert drive.go(2.5, told=[(begins, CROSS, 0.)])['sides']
  assert drive.go(1.5, told=[])['sides'] == []


def test_it_goes_once_the_car_is_through():
  drive, cross = Drive(), [(80., CROSS, 0.)]
  drive.go(7., told=cross)
  assert drive.go(1.2, told=cross)['sides'] and drive.go(3., told=cross)['sides'] == []


def test_one_side_that_is_not_there_after_all_goes_alone():
  drive = Drive()
  assert len(drive.go(3., told=[(80., CROSS, 0.)])['sides']) == 2
  assert len(drive.go(.1, told=[(80., CROSS[:1], 0.)])['sides']) == 2       # said once
  said = drive.go(2., told=[(80., CROSS[:1], 0.)])
  assert len(said['sides']) == 1 and points(said['sides'][0]['near'])[0, 1] < 0 and said['rightOpen'] == []


def test_a_junction_on_a_bend_is_told_by_the_way_to_it():
  """The map tells m along the road; the road here bends, so that it is less straight ahead."""
  drive = Drive()
  drive.tidy.middle = ALONG ** 2 / 200
  drive.tidy.crossroads.hear([(60., CROSS, 0.)], drive.tidy, drive)
  x, y = drive.tidy.crossroads.all[0].p
  way = np.linspace(0, x, 500)
  assert np.hypot(np.diff(way), np.diff(way ** 2 / 200)).sum() == pytest.approx(60, abs=.6) and y == pytest.approx(x * x / 200, abs=.2)


def test_in_a_turn_the_ground_is_still_there():
  drive = Drive()
  drive.go(3., speed=20., told=[(80., CROSS, None)])
  drive.tidy.middle, drive.tidy.carry = None, lambda marks: None
  drive.pose = np.array([72., 0., .8])
  said = drive.tidy.tell(drive)
  assert said['center'] == [] == said['leftOpen'] and said['roadEnd'] != 0. and len(said['sides']) == 2
  inner = points(said['sides'][0]['inner'])
  assert inner.shape == (2, 2) and np.hypot(*(inner[1] - inner[0])) == pytest.approx(87 - 64.7, abs=2.)


@pytest.mark.parametrize(('turn', 'begins', 'off'), [(-.5, 9., 0.), (-.5, 9., 8.), (-.5, 9., -6.), (.35, 6., 0.), (.35, 6., 8.), (.35, 6., -7.)])
def test_a_junction_comes_to_where_the_car_turns_off(turn, begins, off):
  """off: how far the map has it from where it is; in the end the car is on the right half of the side road, and all the way on the ground"""
  drive = Drive()
  drive.go(3., speed=10., told=[(60. + off, CROSS, 0.)])
  drive.go((60. - begins - 7. - drive.pose[0]) / 5, speed=5., told=[(60. + off, CROSS, 0.)])
  drive.tidy.middle, drive.tidy.blind = None, 9.
  sign, most = math.copysign(1, turn), 0.
  for n in range(round(1.5 / abs(turn) * 10)):
    before = drive.tidy.crossroads.all[0].p.copy()
    drive.time, drive.speed, drive.turn = drive.time + .1, 5., turn
    drive.pose = drive.pose + (.5 * math.cos(drive.pose[2]), .5 * math.sin(drive.pose[2]), turn * .1)
    said = drive.tidy.tell(drive)
    c = drive.tidy.crossroads.all[0]
    most = max(most, np.hypot(*(c.p - before)))
    near, far, _ = c.sides[sign]
    y = drive.pose[1] * sign
    if y > near[0, 1] * sign and n > 8:
      low, high = (float(np.interp(y, e[:, 1] * sign, e[:, 0])) for e in (near, far))
      assert low + 1 < drive.pose[0] < high - 1
  assert said['sides'] and most < .8
  middle = (near[-1, 0] + far[-1, 0]) / 2
  assert (drive.pose[0] - middle) * sign > (1 if off * sign <= 0 else -.5) and abs(c.p[1]) < .1      # it is still in the corner there


def turns_off(at, side, radius=9., on=25., lane=0.):
  """a way that turns off by 90 degrees, onto a line at x = at, as the model gives it; side: 1 left"""
  a = np.linspace(0, math.pi / 2, 20)
  arc = np.stack([at - radius + radius * np.sin(a), side * radius * (1 - np.cos(a))], 1)
  return np.vstack([np.stack([np.arange(0, at - radius, .5), np.zeros(len(np.arange(0, at - radius, .5)))], 1), arc,
                    arc[-1] + np.stack([np.zeros(50), side * np.linspace(.5, on, 50)], 1)]) + (0, lane)


def crosses(said, drive, side):
  """whether the car's way, 1 m to either side of it, is over the kerb of the side road it turns into, or over ours beside that"""
  way = drive.ahead(drive.plan[1]) * (1, -1)
  one = next(s for s in said['sides'] if np.sign(s['near'][1]) == -side)
  near, far = points(one['near']), points(one['far'])
  gap = points(said['leftOpen' if side > 0 else 'rightOpen'])
  for m in (-1, 1):
    h = np.arctan2(*np.gradient(way, axis=0).T[::-1])
    p = way + m * np.stack([-np.sin(h), np.cos(h)], 1)
    y = p[:, 1] * -side
    over = np.interp(p[(y > near[0, 1] * -side + .1), 1] * -side, near[:, 1] * -side, near[:, 0]) - p[y > near[0, 1] * -side + .1, 0]
    beyond = p[y > far[0, 1] * -side + .1, 0] - np.interp(p[y > far[0, 1] * -side + .1, 1] * -side, far[:, 1] * -side, far[:, 0])
    kerb = p[np.argmax(y > near[0, 1] * -side), 0]
    if max(over.max(), beyond.max()) > 0 or not (gap[:, 0] - .1 < kerb).any() or not (gap[:, 1] > kerb).any():
      return True
  return False


@pytest.mark.parametrize('off', [-9., 0., 9., 14.])
@pytest.mark.parametrize(('side', 'arms', 'on'), [(-1, CROSS, 0.), (1, CROSS, 0.), (-1, CROSS, None), (-1, [(-1.57, 5., 0)], 0.)])
def test_the_corner_is_where_the_car_means_to_turn_off(side, arms, on, off):
  """Long before it turns; off: how much farther the map has it. The way is not over the kerb, which goes there without a jump."""
  drive, told = Drive(), [(75. + off, arms, on)]
  drive.way, drive.signal = turns_off(75 + (3.5 if side > 0 and len(arms) > 1 else -3.5 if len(arms) > 1 else 0.), side), side
  drive.go(2.5, speed=8., told=told)
  last, most, over = None, 0., 0
  for _ in range(40):
    said = drive.go(.1, speed=8., told=told)
    one = next(s for s in said['sides'] if np.sign(s['near'][1]) == -side)
    p = drive.world(*(points(one['near']) * (1, -1)).T)
    most, last = max(most, np.hypot(*(p - last).T).max() if last is not None else 0.), p
    over += crosses(said, drive, side)
  assert over == 0 and most < 1.2


def test_a_small_road_is_drawn_for_the_car_that_turns_into_it():
  small = [(60., [(-1.57, 5., 0)], 0.)]
  plain, signals, only = (Drive() for _ in range(3))
  assert plain.go(3., told=small)['sides'] == []
  signals.signal = -1
  assert signals.go(3., told=small)['sides'] == []            # to change lanes, or for one farther on
  only.way, only.signal = turns_off(60., -1), -1
  said = only.go(3., told=small)
  assert len(said['sides']) == 1 and said['sides'][0]['alpha'] == 1. and said['rightOpen']


@pytest.mark.parametrize('signal', [-1, 0, 1])
def test_where_the_map_has_none_the_driver_must_say_so_too(signal):
  drive = Drive()
  drive.way, drive.signal = turns_off(50., -1), signal
  said = drive.go(3., told=[])
  assert bool(said['sides']) == (signal == -1) == bool(said['rightOpen'])
  if signal == -1:
    assert not crosses(said, drive, -1)
    drive.way, drive.signal = None, 0                         # it goes straight on after all
    assert drive.go(2.5, speed=2., told=[])['sides'] == []


def test_a_way_no_car_can_take_is_where_the_model_means_to_stop():
  """There it often ends in a hook."""
  drive, same = Drive(), Drive()
  drive.way, drive.signal = turns_off(45., -1, radius=2., on=4.), -1
  said, plain = (d.go(3., told=[(80., CROSS, 0.)]) for d in (drive, same))
  assert len(said['sides']) == 2 and said['sides'] == plain['sides']


def test_the_road_stays_until_the_car_has_turned_off():
  """In a turn no line is seen any more."""
  for signal in (0, -1):
    drive = Drive()
    drive.way, drive.signal = turns_off(60., -1) if signal else None, signal
    drive.go(2.5, told=[(60., CROSS, 0.)])
    drive.tidy.blind = 35.
    assert bool(drive.tidy.lost) != bool(signal)


def straight_on(drive, metres=80.):
  x, y, h = drive.pose
  return np.stack([x + np.arange(0, metres, 2.) * math.cos(h), y + np.arange(0, metres, 2.) * math.sin(h)], 1)


def test_the_junction_it_takes_does_not_become_another_one_of_the_map():
  """The map tells no more of the crossroads, only of a road that ends 25 m farther on, with nothing to that side."""
  drive = Drive()
  drive.way, drive.signal = turns_off(43., -1), -1
  drive.go(3., speed=4., told=[(45., CROSS, 0.)])
  for _ in range(3):
    drive.go(.1, speed=3., told=[(70., CROSS[:1], None)])
    said = drive.go(.9, speed=3.)
  assert said['roadEnd'] == 0. or said['roadEnd'] + drive.pose[0] > 65.
  assert any(abs(c.p[0] - 70) < 6 and c.on is None for c in drive.tidy.crossroads.all)


@pytest.mark.parametrize('stands', [0., 20.])
def test_a_road_that_only_the_way_told_of_goes_when_the_car_goes_straight_on(stands):
  """also when it had turned a little already, and stands there"""
  drive = Drive()
  drive.way, drive.signal = turns_off(35., -1), -1
  drive.go(1.5, speed=5., told=[])
  drive.go(1., speed=5., told=[], turn=-.22)
  drive.signal, drive.way = 0, straight_on(drive)
  drive.go(1., speed=5., told=[], turn=.22)
  drive.way = straight_on(drive)
  said = drive.go(stands, speed=0., told=[]) if stands else drive.go(3., speed=2., told=[])
  assert (said['sides'], said['rightOpen']) == ([], [])


def test_a_junction_that_the_map_tells_of_later_stays():
  drive = Drive()
  drive.way, drive.signal = turns_off(40., -1), -1
  drive.go(2., speed=5., told=[])
  drive.go(2., speed=5., told=[(40., CROSS, 0.)])
  drive.way, drive.signal = None, 0
  said = drive.go(2., speed=5., told=[(40., CROSS, 0.)])
  assert len(said['sides']) == 2 and all(side['alpha'] == 1. for side in said['sides'])


def test_our_own_road_that_bends_is_no_turning_off():
  """The driver signals to change lanes, and the lanes bend with the way."""
  drive, a = Drive(), np.linspace(0, 1, 40)
  bend = np.vstack([np.stack([np.arange(0, 28, 1.), np.zeros(28)], 1), np.stack([28 + 27 * np.sin(a), 27 * (1 - np.cos(a))], 1)])
  bend = np.vstack([bend, bend[-1] + np.arange(1, 40)[:, None] * (math.cos(1.), math.sin(1.))])
  drive.tidy.middle, drive.tidy.pose = np.interp(ALONG, *bend.T), drive.pose.copy()
  drive.way, drive.signal = bend, 1
  assert drive.go(3., speed=4., told=[])['sides'] == []


@pytest.mark.parametrize('drives', [0., 2.])
def test_a_small_road_stays_while_the_car_waits_before_it(drives):
  drive, told = Drive(), [(35., [(-1.57, 5., 0)], 0.)]
  drive.way, drive.signal = turns_off(35., -1), -1
  assert len(drive.go(3., speed=5., told=told)['sides']) == 1
  shown = [len(drive.go(.1, speed=0., told=told)['sides']) for _ in range(40)] + [len(drive.go(.1, speed=drives, told=told)['sides']) for _ in range(15)]
  assert set(shown) == {1}


def test_the_road_stays_also_near_the_end_of_the_turn():
  """There what is left of the way does not turn by much, and the car may have to wait for people."""
  drive = Drive()
  drive.way, drive.signal = turns_off(40., -1), -1
  drive.go(5., speed=5., told=[(45., CROSS, 0.)])
  drive.tidy.blind = 30.
  for speed, turn, seconds in ((5., 0., .7), (5., -5 / 9, 1.4), (0., 0., 3.), (5., -5 / 9, .5)):
    for _ in range(round(seconds * 10)):
      before, drive.time, drive.speed, drive.turn = drive.pose.copy(), drive.time + .1, speed, turn
      drive.pose = before + (speed * .1 * math.cos(before[2]), speed * .1 * math.sin(before[2]), turn * .1)
      drive.plan = drive.time, drive.way[np.argmin(np.hypot(*(drive.way - drive.pose[:2]).T)):]
      said = drive.tidy.tell(drive)
      assert not drive.tidy.lost and len(said['sides']) == 2, (drive.time, drive.pose)
  assert drive.pose[2] < -.95


def test_no_middle_is_told_that_goes_across():
  """The screens take a whole answer for broken with such a one (soundMiddle in the web's state.js). The road the car was on must not be
  followed to there, also not while its new one has been seen once or twice only, or when it stands at the end of the turn."""
  for speeds in ([5.] * 70, [max(5. - 1.56 * n / 10, 0.) for n in range(110)]):
    drive, calm, turned = Drive(), Calm(), 0.
    drive.way, drive.signal = turns_off(40., -1), -1
    drive.go(7., speed=5., told=[(45., CROSS, 0.)])
    drive.tidy.blind = 24.
    for n, speed in enumerate(speeds):
      turn = -speed / 9 if turned > -1.45 else 0.
      turned += turn * .1
      before, drive.time, drive.speed, drive.turn = drive.pose.copy(), drive.time + .1, speed, turn
      drive.pose = before + (speed * .1 * math.cos(before[2]), speed * .1 * math.sin(before[2]), turn * .1)
      if n % 5 == 0:
        drive.tidy.carry(drive)
        drive.tidy.measure(X[:20], [np.full(20, y) for y in (5.1, 1.7, -1.7, -5.1)], (.1, .95, .95, .1) if turned < -1.18 and speed else (.05,) * 4, 2.5)
        if drive.tidy.middle is not None:
          drive.tidy.pose = drive.pose.copy()
      middle = points(calm(drive.tidy.tell(drive), drive, ALONG)['center'])
      assert (np.abs(np.diff(middle[:, 1])) < 4.8 * np.diff(middle[:, 0])).all(), (n, turned)


def test_no_middle_goes_across_where_a_bend_is_left():
  """nor does the way over from the last one to the next (Calm)"""
  drive, calm, turned = Drive(), Calm(), 0.
  drive.way, drive.signal = turns_off(45., -1), -1
  drive.go(2.1, speed=5., told=[(45., CROSS, 0.)])
  s = 25.

  def bend(x):                                    # by the place where the car turns off
    return .006 * np.clip(x, 0, 80) ** 2
  for n in range(150):
    turn = -5 / 9 if s <= 0 and turned > -1.5 else 0.
    turned += turn * .1
    before, drive.time, drive.speed, drive.turn = drive.pose.copy(), drive.time + .1, 5., turn
    drive.pose = before + (.5 * math.cos(before[2]), .5 * math.sin(before[2]), turn * .1)
    s -= .5
    drive.tidy.carry(drive)
    if n % 5 == 0:
      if s > 0:
        drive.tidy.measure(X, [bend(X - s) * (s <= 10) + y for y in (5.1, 1.7, -1.7, -5.1)], (.95,) * 4, 2.5)
      else:
        drive.tidy.measure(X[:20], [np.full(20, y) for y in (5.1, 1.7, -1.7, -5.1)], (.95,) * 4 if turned < -1.4 else (.05,) * 4, 2.5)
      if drive.tidy.middle is not None:
        drive.tidy.pose = drive.pose.copy()
    middle = points(calm(drive.tidy.tell(drive), drive, ALONG)['center'])
    assert (np.abs(np.diff(middle[:, 1])) < 4.8 * np.diff(middle[:, 0])).all(), (n, turned)


@pytest.mark.parametrize('blinks', [2.5, 2.6, 2.7])
@pytest.mark.parametrize('bend', [0., .006])
def test_a_road_that_only_the_way_told_of_goes_whichever_ends_first(blinks, bend):
  """the blinker, or the way that turns off; then the car stands"""
  drive = Drive()
  off = turns_off(35., -1)
  drive.way, drive.signal = off, -1
  drive.tidy.middle, drive.tidy.pose = bend * np.clip(ALONG - 18., 0, 80) ** 2, drive.pose.copy()
  drive.go(1.5, speed=5., told=[])
  drive.go(1., speed=5., told=[], turn=-.22)
  drive.signal = 0 if blinks < 2.6 else -1
  drive.go(.1, speed=5., told=[], turn=.22)
  drive.signal, drive.way = 0 if blinks < 2.7 else -1, straight_on(drive)
  drive.go(.1, speed=5., told=[], turn=.22)
  drive.signal = 0
  drive.go(.8, speed=5., told=[], turn=.22)
  drive.way = straight_on(drive)
  assert drive.go(20., speed=0., told=[])['sides'] == []


def test_a_bend_whose_lines_were_not_seen_for_a_moment_leaves_no_road_behind():
  drive, a = Drive(), np.linspace(0, 1, 40)
  bend = np.vstack([np.stack([np.arange(0, 28, 1.), np.zeros(28)], 1), np.stack([28 + 27 * np.sin(a), 27 * (1 - np.cos(a))], 1)])
  bend = np.vstack([bend, bend[-1] + np.arange(1, 40)[:, None] * (math.cos(1.), math.sin(1.))])
  drive.tidy.middle, drive.tidy.pose = np.interp(ALONG, *bend.T), drive.pose.copy()
  drive.way, drive.signal = bend, 1
  drive.go(1., speed=4., told=[])
  drive.tidy.blind = 4.8
  drive.go(1., speed=4., told=[])
  drive.tidy.blind = 0.
  drive.way, drive.signal = None, 0
  assert drive.go(3., speed=4., told=[])['sides'] == []


def test_a_small_road_stays_when_the_driver_signals_only_after_the_car_has_stopped():
  drive, told = Drive(), [(35., [(-1.57, 5., 0)], 0.)]
  drive.way = turns_off(35., -1)
  assert len(drive.go(3., speed=5., told=told)['sides']) == 1
  drive.signal = -1
  shown = [len(drive.go(.1, speed=0., told=told)['sides']) for _ in range(30)] + [len(drive.go(.1, speed=2., told=told)['sides']) for _ in range(15)]
  assert set(shown) == {1}


@pytest.mark.parametrize('askew', [0., .18])
def test_a_junction_is_square_again_when_the_car_does_not_turn_off_there(askew):
  drive, told = Drive(), [(39., CROSS, 0.)]
  a = np.linspace(0, 1.1, 24)
  drive.way = np.vstack([np.stack([np.arange(0, 33, .5), np.zeros(66)], 1), np.stack([33 + 9 * np.sin(a), 9 * (1 - np.cos(a))], 1)])
  drive.way, drive.signal = np.vstack([drive.way, drive.way[-1] + np.arange(1, 25)[:, None] * (math.cos(1.1), math.sin(1.1))]), 1
  drive.go(2.2, speed=4., told=told)
  drive.go(.8, speed=4., told=told, turn=askew / .8)
  drive.way, drive.signal = straight_on(drive), 0
  said = drive.go(6., speed=1., told=told)
  one, other = (drive.world(*(points(side['near'])[-1] * (1, -1)))[0] for side in said['sides'])
  assert abs(one - other) < 1.5


def test_a_way_with_a_single_point_beside_the_road_gives_numbers():
  heading = np.concatenate([np.zeros(10), np.linspace(.15, 1.1, 7), np.linspace(1.05, .7, 4), np.full(10, .7), [1.]])
  steps = np.append(np.full(31, 1.5), .9)[:, None] * np.stack([np.cos(heading), np.sin(heading)], 1)
  drive = Drive()
  drive.way, drive.signal = np.vstack([np.zeros(2), np.cumsum(steps, axis=0)]).astype(np.float32).astype(float), 1
  with np.errstate(all='raise', under='ignore'):
    for _ in range(20):
      drive.plan, said = None, drive.go(.1, speed=3., told=[(24., CROSS, 0.)])
      assert all(np.isfinite(np.concatenate([side['near'], side['far']])).all() for side in said['sides'])
      assert np.isfinite(said.get('leftOpen', [])).all()


def test_a_broken_way_is_no_work():
  drive = Drive()
  drive.way = np.stack([np.resize([0., 900.], 2000), np.zeros(2000)], 1)
  drive.go(.2)
  assert drive.tidy.crossroads.way is None or len(drive.tidy.crossroads.way[0]) < 500


def test_a_car_that_goes_straight_on_moves_no_junction():
  drive = Drive()
  drive.go(3., told=[(60., CROSS, 0.)])
  p = drive.tidy.crossroads.all[0].p.copy()
  for turn in (.05, -.05):
    drive.go(1., speed=10., turn=turn)
  assert np.abs(drive.tidy.crossroads.all[0].p - p).max() < .2


def test_once_a_second_is_often_enough_to_take_a_junction_back():
  """At 12 m/s, 55 m before a road's end the map tells twice; then that there is none."""
  drive, end = Drive(), [(55., CROSS, None)]
  for told in (end, end, [], [], []):
    drive.go(.1, speed=12., told=told)
    said = drive.go(.9, speed=12.)
  assert (said['sides'], said['roadEnd'], said['open']) == ([], 0., [])


def test_when_the_map_moves_a_junction_its_corners_and_gaps_move_with_it():
  drive, places = Drive(), []
  for n in range(50):
    said = drive.go(.1, speed=6., told=[(80. if n < 20 else 90., CROSS, 0.)] if n % 10 == 0 else None)
    if said['sides'] and n > 12:
      near, far = (points(said['sides'][0][k]) for k in ('near', 'far'))
      places.append(np.array([near[0, 0], near[-1, 0], far[0, 0], said['open'][0], said['open'][1]]) + drive.pose[0])
  steps = np.diff(places, axis=0)
  assert np.ptp(places, axis=0).min() > 1. and np.abs(steps).max() < 1. and np.ptp(steps, axis=1).max() < .35


# ---- as it goes out: with the last step, calm.py ----
class Calmed(Drive):
  def __init__(self, **kwargs):
    super().__init__(**kwargs)
    self.calm, self.said = Calm(), []

  def go(self, seconds, speed=10., told=None, turn=0.):
    """told as the map does: once a second"""
    for _ in range(round(seconds * 10)):
      once = told if len(self.said) % 10 == 0 else None
      self.said.append(self.calm(dict(super().go(.1, speed, once, turn)), self, ALONG))
    return self.said[-1]


def meets(said):
  """[(the kerbs' gap, where the side road's corners are)] of each side"""
  out = []
  for side in said['sides']:
    near, far = points(side['near']), points(side['far'])
    gaps = points(said['rightOpen' if near[0, 1] > 0 else 'leftOpen'])
    out.append((gaps, near[0, 0], far[0, 0], side['alpha']))
  return out


def test_an_end_of_the_road_that_was_none_leaves_nothing_behind():
  drive = Calmed()
  drive.go(2., speed=12., told=[(55., CROSS, None)])
  assert any(s['roadEnd'] for s in drive.said) and any(s['open'] and s['open'][-1] >= 900 for s in drive.said)
  drive.go(3., speed=12., told=[])
  assert all(not s[k] for s in drive.said[-8:] for k in ('sides', 'open', 'leftOpen', 'rightOpen', 'roadEnd'))
  gone = next(n for n, s in enumerate(drive.said) if n > 20 and not s['sides'])
  assert all(not drive.said[gone + 9][k] for k in ('open', 'leftOpen', 'rightOpen', 'roadEnd'))


def test_nothing_goes_on_beyond_the_end_of_the_road():
  drive = Calmed()
  said = drive.go(2.5, speed=12., told=[(55., CROSS, None)])
  corner = min(points(s['near'])[0, 0] for s in said['sides'])
  assert said['open'][-1] >= 900 and said['open'][0] < corner + .5
  for name in ('leftOpen', 'rightOpen'):
    assert len(said[name]) == 2 and said[name][0] == pytest.approx(corner, abs=.1) and said[name][1] >= 900
  assert said['roadEnd'] == pytest.approx(max(points(s['far'])[0, 0] for s in said['sides']), abs=.1)


def test_the_end_of_the_road_goes_by_with_its_sides():
  drive = Calmed()
  drive.go(8.5, told=[(55., CROSS, None)])
  ends = [(s['roadEnd'], points(s['sides'][0]['far'])[0, 0]) for s in drive.said[25:] if s['sides'] and s['center'] and s['sides'][0]['alpha'] == 1.]
  assert len(ends) > 30 and min(e for e, _ in ends) < -1 and all(e == pytest.approx(f, abs=.35) for e, f in ends)


def test_the_kerbs_end_where_the_corners_begin():
  """The map tells of another place, then that there is no road to the right."""
  drive = Calmed()
  drive.go(2., speed=6., told=[(80., CROSS, 0.)])
  drive.go(2., speed=6., told=[(90., CROSS, 0.)])
  drive.go(4., speed=6., told=[(90., CROSS[:1], 0.)])
  assert max(len(s['sides']) for s in drive.said) == 2 and len(drive.said[-1]['sides']) == 1
  whole = 0
  for said in drive.said:
    for gaps, near, far, alpha in meets(said):
      middle, half = (near + far) / 2, (far - near) / 2 * alpha
      assert gaps.tolist() == [pytest.approx([middle - half, middle + half], abs=.12)]
      whole += alpha == 1.
    for sign, name in ((-1, 'leftOpen'), (1, 'rightOpen')):
      assert bool(said.get(name)) == any(points(s['near'])[0, 1] * sign > 0 for s in said['sides'])
  assert whole > 80


def test_the_map_corrects_how_wide_a_side_road_is():
  alley = [(1.57, 6.5, 1)]
  first, then = Calmed(), Calmed()
  first.go(2., told=[(80., [(1.57, 14., 3), (-1.57, 14., 3)], 0.)])
  first.go(3., told=[(80., alley, 0.)])
  then.go(5., told=[(80., alley, 0.)])
  assert first.said[-1]['leftOpen'] == pytest.approx(then.said[-1]['leftOpen'], abs=.3) and first.said[-1]['rightOpen'] == []


@pytest.mark.parametrize('skew', [0., .6])
def test_the_bars_of_a_crosswalk_stay_when_the_lanes_are_counted_anew(skew):
  drive = Calmed()
  drive.go(.3)
  drive.walk(22 + drive.pose[0])
  drive.tidy.rows[0].skew, drive.tidy.rows[0].tilted = skew, skew > 0
  drive.tidy.rows[0].left, drive.tidy.rows[0].right = -1, 2
  drive.go(1., speed=0.)

  def bars():
    return {m['id']: points(m['xy']).mean(0) for m in drive.said[-1]['marks'] if m['alpha'] > 0}
  before = bars()
  tidy, there = drive.tidy, np.array([0., 9., 20., 80.])
  lines = [np.full(4, y) for y in (tidy.width * 2.5, tidy.width * 1.5, tidy.width * .5, -tidy.width * .5)]
  tidy.recount(drive, tidy.measure(there, lines, (.9, .9, .9, .9), 0.))  # the lane to the left is the car's now
  assert tidy.rows[0].left == 0 and tidy.rows[0].right == 3
  drive.go(.6, speed=0.)
  after = bars()
  assert len(before) == len(after) > 9 and set(before) == set(after) and max(np.abs(before[k] - after[k]).max() for k in before) < .15


def test_no_line_comes_back_on_a_crosswalk_when_the_road_is_told_to_end_behind_it():
  drive = Calmed()
  drive.go(.3, speed=5.)
  drive.walk(40.)
  drive.go(1., speed=5.)
  drive.go(2.2, speed=5., told=[(65., CROSS, None)])
  drive.go(2., speed=5.)
  drive.go(4., speed=1., told=[])
  for said in drive.said[20:]:                    # its bars are whole by now
    at = [points(m['xy'])[:, 0] for m in said['marks']]
    a, b = min(v.min() for v in at), max(v.max() for v in at)
    assert any(low <= a + .1 and b - .1 <= high for low, high in points(said['open'])), (a, b, said['open'])
  assert any(s['open'][-1] >= 900 for s in drive.said[20:]) and drive.said[-1]['open'][-1] < 900


def test_a_corner_goes_with_the_kerb_it_begins_at():
  """One more lane is seen beside it: the kerb makes way, and the side road with it."""
  drive = Calmed(kerb=lambda x: np.full(len(x), 2.4))
  drive.go(2., speed=5., told=[(65., CROSS, 0.)])
  drive.kerb = lambda x: np.full(len(x), 5.35)
  drive.go(2., speed=5.)
  whole = 0
  for said in drive.said[10:]:
    for side in said['sides']:
      kerb = said['leftEdge' if side['id'] % 2 else 'rightEdge']
      for name in ('near', 'far'):
        p = points(side[name])
        assert abs(p[0, 1]) == pytest.approx(np.interp(p[0, 0], ALONG, kerb), abs=.06) and (np.diff(np.abs(p[:, 1])) > 0).all()
        whole += side['alpha'] == 1.
  assert whole > 60 and np.interp(20, ALONG, drive.said[-1]['leftEdge']) > 4.5


def test_the_road_it_has_turned_into_is_known_after_a_few_looks():
  """The car drives away from the road it was on, whose lines nobody has seen since."""
  drive, there = Drive(), np.linspace(0, 100, 33)
  drive.go(1., speed=8.)
  tidy = drive.tidy
  for _ in range(5):
    drive.go(1., speed=5., turn=-.22)                         # to the right, by 63 degrees
  assert not tidy.lost
  for _ in range(6):                                          # a look every half a second
    drive.go(.5, speed=8.)
    tidy.measure(there, [np.full(33, v) for v in (5.1, 1.7, -1.7, -5.1)], (.1, .9, .9, .1), 4.)
    tidy.pose = drive.pose.copy()
  assert np.abs(tidy.middle).max() < .3


def test_the_road_is_not_given_up_for_one_odd_look():
  """All of the model's lines 10 m aside once, while the car stands before a crosswalk it does not see any more."""
  drive = Calmed()
  drive.go(.3)
  drive.walk(9 + drive.pose[0])
  drive.go(1., speed=0.)
  tidy, there, usual = drive.tidy, np.array([0., 9., 20., 80.]), np.array([1.5, .5, -.5, -1.5])
  lines = [np.full(4, y * tidy.width) for y in usual]
  assert tidy.measure(there, lines, (.9,) * 4, 0.) == 0
  assert tidy.measure(there, [y + 10 for y in lines], (.9,) * 4, 0.) is None
  assert tidy.measure(there, lines, (.9,) * 4, 0.) == 0
  assert len(tidy.rows) == 1 and np.abs(tidy.middle).max() < .1 and tidy.odd == []
  once = [y + 10 for y in lines]
  for _ in range(4):                              # one answer of the model for some pictures
    assert tidy.measure(there, once, (.9,) * 4, 0.) is None
  for aside in (-12, 15, -14):                    # and each time elsewhere
    assert tidy.measure(there, [y + aside for y in lines], (.9,) * 4, 0.) is None
  assert len(tidy.rows) == 1
  for _ in range(3):                              # but it may really be elsewhere
    tidy.measure(there, [y + 10 for y in lines], (.9,) * 4, 0.)
  assert not tidy.rows and tidy.middle == pytest.approx(10, abs=.1)


def test_a_side_road_stays_where_it_is_while_the_car_turns_into_it():
  drive = Calmed(kerb=lambda x: np.full(len(x), 6.))
  drive.go(8.6, speed=5., told=[(60., CROSS, 0.)])
  was, most, seen = {}, 0., 0
  for _ in range(45):
    said = drive.go(.1, speed=5., turn=-.6 if drive.pose[2] > -math.pi / 2 else 0.)
    now = {(s['id'], name): drive.world(*points(s[name])[:4].T * [[1], [-1]]) for s in said['sides'] if s['alpha'] > .3 for name in ('near', 'far')}
    for key in now.keys() & was.keys():
      most, seen = max(most, np.linalg.norm(now[key] - was[key], axis=-1).max()), seen + 1
    was = now
  assert seen > 60 and most < .8


def test_a_junction_told_anew_at_the_same_moment_breaks_nothing():
  drive = Calmed()
  drive.go(2., speed=5., told=[(75., CROSS, 0.)])
  once = drive.said[-1]['open']
  assert once and once[-1] < 900
  within = [once[0], 1000.]
  assert drive.calm.holes(within, 0., 0.) == once                       # no time has gone by
  assert drive.calm.holes(within, .05, 0.)[0] == pytest.approx(once[0], abs=.1)
  assert drive.calm.holes(within, 1., 0.)[:2] == pytest.approx(once[:2], abs=.2)
