"""The kerb beside the lanes: smooth and in its place, whatever the model's road edge does from picture to picture."""
import numpy as np
import pytest

from openpilot.selfdrive.carrot.road_marks.edges import BESIDE, Edge, PLACES
from openpilot.selfdrive.carrot.road_marks.tidy import ALONG

X = np.linspace(0, 192, 33)
LINE = 1.7


def drive(edge, kerb, seconds=8., speed=10., doubt=.5, noise=.4, line=LINE, ends=False, start=0.):
  """kerb: m to the side at places in the world. What is told every 0.1 s, with the place of the car."""
  rng, told = np.random.default_rng(1), []
  for n in range(round(seconds * 10)):
    at = start + n * speed / 10
    if n:
      edge.move(speed / 10)
    if n % 3 == 0:
      edge.see(X, kerb(X + at) + rng.normal(0, noise) + rng.normal(0, .1, len(X)), doubt, line, ends)
    told.append((at, *edge.tell(ALONG, line, .1)))
  return told


def test_a_shaking_edge_is_a_smooth_kerb():
  told = drive(Edge(), lambda x: np.full(len(x), 4.))[40:]
  far = np.array([v[1] for v in told])
  assert np.abs(far[:, 2:15] - 4).max() < .7 and np.abs(np.diff(far[:, 2:11], axis=0)).max() < .1      # 0 to 60, 40 m ahead
  assert np.abs(np.diff(far, 2, axis=1)).max() < .1 and min(v[2][:14].min() for v in told) > .95


def test_a_bay_is_followed_where_it_is():
  told = drive(Edge(), lambda x: np.where((x > 90) & (x < 130), 6., 3.), 14, noise=.15)
  at, far, _ = min(told, key=lambda v: abs(v[0] - 100))
  assert np.interp(10, ALONG, far) == pytest.approx(6., abs=.5) and np.interp(-10, ALONG, far) < 5.2
  at, far, alpha = told[-1]
  assert at > 138 and np.interp(20, ALONG, far) == pytest.approx(3., abs=.3)


def test_nothing_is_drawn_across_a_side_street():
  told = drive(Edge(), lambda x: np.where((x > 60) & (x < 85), 25., 3.), 6.2, noise=.1)
  at, _, alpha = told[-1]
  assert np.interp(72 - at, ALONG, alpha) < .1 and np.interp(-5, ALONG, alpha) > .6


def test_a_kerb_is_never_inside_the_lanes():
  for kerb in (1., 1.8, 9.):
    _, far, alpha = drive(Edge(), lambda x, k=kerb: np.full(len(x), k), 3, line=5.1)[-1]
    assert (far >= 5.1 + BESIDE - 1e-6).all()


@pytest.mark.parametrize('ends', [True, False])
def test_without_an_edge_the_last_line_tells(ends):
  """The model does not know, but the lanes have been counted to the end of the road."""
  _, far, alpha = drive(Edge(), lambda x: np.full(len(x), 12.), 4, doubt=3., ends=ends)[-1]
  assert (alpha[:12] > .9).all() == ends == bool(alpha.any())
  assert not ends or np.abs(far - LINE).max() < .6


def test_it_stays_while_the_car_stands():
  edge = Edge()
  _, far, alpha = drive(edge, lambda x: np.full(len(x), 4.), 5)[-1]
  for _ in range(300):
    edge.see(X, np.full(len(X), 9.), 2., LINE, False)              # standing at a crossing the model sees none
    later, there = edge.tell(ALONG, LINE, .1)
  assert np.abs(later - far).max() < .2 and np.abs(there - alpha).max() < .05


def test_into_the_next_lane_the_road_stays():
  edge = Edge()
  drive(edge, lambda x: np.full(len(x), 4.), 5)
  before = edge.tell(ALONG, LINE, .1)[0]
  edge.aside(3.4)
  assert edge.tell(ALONG, LINE, 0.)[0] == pytest.approx(before + 3.4, abs=.05)


def test_an_opening_is_where_it_is_right_after_the_car_moved():
  edge = Edge()
  at = drive(edge, lambda x: np.where((x > 60) & (x < 85), 30., 4.), 4.6, noise=0.)[-1][0]
  middle, length = edge.hole(72.5 - at, 10.)
  assert middle == pytest.approx(72.5 - at, abs=3.) and 15 <= length <= 30
  edge.move(5.)
  assert edge.hole(67.5 - at, 10.)[0] == pytest.approx(middle - 5, abs=.01)


def test_a_car_that_goes_back_sees_its_kerb_where_it_was():
  edge = Edge()
  edge.w[:] = 5.
  edge.y[:] = 4. + np.arange(len(PLACES)) / 10
  there = edge.y.copy()
  edge.move(-6.)
  assert (edge.y[3:] == there[:-3]).all() and (edge.w[:3] == 0).all() and edge.rest == pytest.approx(1.5)
  edge.move(7.)
  assert (edge.y[:-3] == there[:-3]).all() and (edge.w[:-3] == 5).all() and edge.rest == pytest.approx(1.) and (edge.w[-3:] == 0).all()
  edge.move(1e4)
  edge.move(-1e4)
  assert not edge.w.any()
