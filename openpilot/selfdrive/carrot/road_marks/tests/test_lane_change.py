"""The road beside us while we change lanes: it goes to the other side, one lane and no more, without a leap and without a gap."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.road import AT, Road
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG, Tidy

WIDTH, SPEED, STEP = 3.4, 15., .2
X = np.linspace(0, 100, 33)


class Drive:
  """Over to the next lane in some seconds. The model: right about where the lines are, as long as it is sure of them; that they run across
  it tells too little of it, and in the midst of the change it has them where they would be in the middle of a lane, not sure at all."""
  def __init__(self, to, told='model', back=False, paint=False, seconds=4.):
    self.tidy, self.to, self.told, self.back, self.paint, self.seconds = Tidy(), to, told, back, paint, seconds
    self.time, self.pose, self.speed, self.signal, self.changes, self.plan = 0., np.zeros(3), SPEED, 0, 0, None
    self.lines, self.posts = [('solid', 'white')] * 4, SimpleNamespace(posts=[])
    self.road = SimpleNamespace(shown={}, count=0, index=0, found=[])

  def ahead(self, p):
    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
    d = np.asarray(p, float) - self.pose[:2]
    return np.stack([c * d[..., 0] + s * d[..., 1], c * d[..., 1] - s * d[..., 0]], -1)

  def world(self, x, y):
    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
    return np.stack([self.pose[0] + c * x - s * y, self.pose[1] + s * x + c * y], -1)

  def lane(self, line):
    return line

  def side(self, t):
    """m to the left that the car is of where it was, at t s of the change"""
    if self.back:                                 # as far as onto the line, and back; not that far when nobody tells of it
      return self.to * WIDTH * (.35 if self.told == 'nobody' else .45) * np.sin(np.pi * np.clip(t / self.seconds, 0, 1)) ** 2
    s = np.clip(t / self.seconds, 0, 1)
    return self.to * WIDTH * s * s * (3 - 2 * s)

  def go(self):
    """(how far to the left of the car the middle of the lane it was in is told; how far it is; how many lanes over), at each look"""
    said, over = [], 0
    for n in range(60):
      t = n * STEP - 3
      y, slope = self.side(t), float(self.side(t + .05) - self.side(t - .05)) / .1 / SPEED
      self.time, self.pose = n * STEP, np.array([SPEED * n * STEP, y, slope])
      on = 0 < t < self.seconds
      self.signal, self.changes = self.to * (on and self.told == 'driver'), self.to * (on and self.told == 'model')
      off = y - WIDTH * round(y / WIDTH)          # of the lane we are in now
      sure = abs(off) < .3 * WIDTH
      at = [(1.5 - k) * WIDTH - (off if sure else 0.) for k in range(4)]
      lines = [v - (.4 if on else 1.) * slope * X for v in at]
      self.road.found = [(v * WIDTH - y, .5, .5) for v in (-1.5, -.5, .5, 1.5)] if self.paint else []
      far = np.full(33, 40.)
      over += self.tidy.follow(self, X, lines, [.1, .9, .9, .1] if sure else [.05] * 4, [far, -far], [2., 2.], SPEED * STEP)
      told = self.tidy.tell(self)
      if t < -1:                                  # it is only coming up
        continue
      center = np.array(told['center']).reshape(-1, 2)
      assert len(told['lines']) >= 2
      here = -float(np.interp(0., ALONG, center[:, 1]))
      said.append((here - over * WIDTH, -y, over))
    return np.array(said)


@pytest.mark.parametrize('paint', [False, True])
@pytest.mark.parametrize('told', ['model', 'driver', 'nobody'])
@pytest.mark.parametrize('to', [1, -1])
def test_the_road_goes_to_the_other_side_with_the_change(to, told, paint):
  said = Drive(to, told, paint=paint).go()
  assert said[-1, 2] == to and (np.diff(said[:, 2]) * to >= 0).all()      # one lane, once
  assert np.abs(said[:, 0] - said[:, 1]).max() < (.5 if paint else 1.2) and np.abs(np.diff(said[:, 0])).max() < .6
  assert abs(said[-1, 0] - said[-1, 1]) < .15


@pytest.mark.parametrize('told', ['model', 'driver', 'nobody'])
@pytest.mark.parametrize('to', [1, -1])
def test_a_change_that_is_given_up_counts_nothing(to, told):
  said = Drive(to, told, back=True).go()
  assert not said[:, 2].any() and abs(said[-1, 0]) < .15


@pytest.mark.parametrize('to', [1, -1])
def test_what_looks_like_a_line_does_not_hold_the_road_back(to):
  """The bars of a crosswalk: a line that is always a little beside ours, on the side that we go to."""
  drive = Drive(to)
  follow = drive.tidy.follow

  def misled(marks, *args):
    if marks.changes:
      drive.road.found = [(drive.tidy.at(0.)[0] + WIDTH / 2 + to * .25 * WIDTH, .5, .5)]
    return follow(marks, *args)
  drive.tidy.follow = misled
  assert drive.go()[-1, 2] == to


def test_a_turn_is_no_change_of_lanes():
  tidy = Tidy()
  tidy.middle, tidy.pose = .3 * ALONG, np.zeros(3)
  tidy.changing(SimpleNamespace(time=1., speed=SPEED, signal=1, changes=0))
  assert not tidy.over


def test_the_marks_of_the_road_are_counted_from_the_next_lane():
  road = Road.__new__(Road)
  road.votes, road.count, road.index = np.zeros((2, 6)), 3, 2
  road.votes[0, 1], road.votes[1, 2] = 1., 1.
  road.changed(1)                                 # to the left: one less there, one more to the right
  assert road.votes[0].tolist() == [1, 0, 0, 0, 0, 0] and road.votes[1].tolist() == [0, 0, 0, 1, 0, 0] and (road.count, road.index) == (3, 1)
  road.changed(1)                                 # there was no lane: it is not known then
  assert (road.count, road.index) == (0, 0)


def test_the_paint_goes_with_the_road():
  road = Road.__new__(Road)
  road.paint = np.exp(-(AT - 1.) ** 2 / .02)
  road.tint, road.known = np.zeros(len(AT)), np.ones(len(AT))
  road.move(.8)
  assert AT[np.argmax(road.paint)] == pytest.approx(1.8, abs=.06)
