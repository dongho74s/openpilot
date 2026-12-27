"""The road camera's pictures are drawn here, of a road that is known, and what is found in them has to be that road."""
import hashlib
import math
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.common.transformations.camera import get_view_frame_from_road_frame

ROOT = Path(BASEDIR)
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster') if str(ROOT / part) not in sys.path]
import hud_marks  # noqa: E402
from cluster_ar import FOCAL, Picture  # noqa: E402
from openpilot.selfdrive.carrot.road_marks import marks  # noqa: E402

HERE = Path(marks.__file__).parent
PREBUILT = HERE / 'road_marks_aarch64.so'
ANGLES, HEIGHT, LANE, SPEED = (0., .067, .01), 1.27, 3.4, 9.
WHITE, YELLOW = (190, 128, 128), (150, 88, 146)


@pytest.fixture(scope='session')
def core(tmp_path_factory):
  compiler = shutil.which('clang++') or shutil.which('g++')
  if compiler is None:
    pytest.skip('no compiler')
  output = tmp_path_factory.mktemp('core') / 'core.so'
  extra = []
  if sys.platform == 'darwin':
    sdk = subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip()
    extra = ['-isysroot', sdk, f'-I{sdk}/usr/include/c++/v1']
  subprocess.run([compiler, '-std=c++17', '-O2', '-ffast-math', '-fno-finite-math-only', '-fPIC', '-shared', *extra, str(HERE / 'core.cc'), '-o', str(output)],
                 check=True)
  return marks.library(output)


def test_the_jetsons_file_was_made_from_this_source():
  data = PREBUILT.read_bytes()
  assert data[:5] == b'\x7fELF\x02' and data[18:20] == b'\xb7\0'  # 64 bit, aarch64
  assert hashlib.sha256((HERE / 'core.cc').read_bytes()).hexdigest().encode() in data, 'core.cc has changed: run build.sh on a Jetson'
  import re
  assert max(tuple(map(int, v.split(b'.'))) for v in re.findall(rb'GLIBC_([0-9.]+)', data)) <= (2, 35)  # Ubuntu 22.04


class Road:
  """A straight road, x along it, y to the left of the middle of the car's lane: dashes to the right, a yellow double line to the left, a
  crosswalk with its stop line, and an arrow to the left in the car's lane."""
  def __init__(self, size, crosswalk=46., arrow=30., gutter=False):
    self.size, self.crosswalk, self.arrow, self.gutter = size, crosswalk, arrow, gutter
    width, height = size
    self.view = np.array([[FOCAL[size], 0, width / 2], [0, FOCAL[size], height / 2], [0, 0, 1.]]) @ get_view_frame_from_road_frame(*ANGLES, HEIGHT)
    v, u = np.mgrid[0:height, 0:width]
    ground = np.linalg.inv(self.view[:, [0, 1, 3]]) @ np.stack([u.ravel(), v.ravel(), np.ones(u.size)])
    good = (ground[2] > 0) & (ground[0] / ground[2] > 0) & (ground[0] / ground[2] < 90)
    self.at = np.flatnonzero(good)
    self.x, self.y = ground[0, good] / ground[2, good], ground[1, good] / ground[2, good]

  def picture(self, frame, t, way):
    width, height = self.size
    x, y = self.x + way, self.y
    grain = 4 * np.sin(x * 9.1) * np.sin(y * 7.3)
    full = np.tile(np.array([60, 128, 128], np.float32), (width * height, 1))
    color = np.stack([85 + grain, np.full(len(x), 127.), np.full(len(x), 128.)], 1)

    def paint(where, what):
      color[where] = what
    if self.gutter:                                        # one line, and pale concrete beside it
      paint(np.abs(y - LANE / 2) < .075, YELLOW)
      paint((y > LANE / 2 + .22) & (y < LANE / 2 + .45), (150, 127, 128))
      paint(y > LANE / 2 + .45, (60, 128, 128))
    else:
      paint(np.abs(np.abs(y - LANE / 2) - .15) < .075, YELLOW)
    for line, solid in ((-LANE / 2, False), (-1.5 * LANE, True)):
      paint((np.abs(y - line) < .075) & (solid | (x % 8 < 3)), WHITE)
    inside = (y < LANE / 2 - .4) & (y > -1.5 * LANE + .3)
    paint((np.abs(x - self.crosswalk) < 2) & (((y + 20) % .9) < .45) & inside, WHITE)
    paint((np.abs(x - self.crosswalk + 4.5) < .2) & inside, WHITE)
    from openpilot.selfdrive.carrot.road_marks.shapes import SHAPES, inside as within
    for ring in SHAPES['left']:
      paint(within(ring, x - self.arrow, y), WHITE)
    full[self.at] = color
    full = full.reshape(height, width, 3)
    small = full.reshape(height // 2, 2, width // 2, 2, 3).mean((1, 3))
    planes = tuple(np.ascontiguousarray(p).astype(np.uint8).ravel() for p in (full[..., 0], small[..., 1], small[..., 2]))
    return Picture(frame, t, self.size, planes, (width, width // 2, width // 2))


class Car(dict):
  def __init__(self, t, speed=SPEED, edge=LANE / 2 + 7.5):
    x = np.array([192. * (n / 32) ** 2 for n in range(33)])

    def lines(places):
      return [SimpleNamespace(x=x, y=np.full(33, -y)) for y in places]
    super().__init__(
      carState=SimpleNamespace(standstill=speed == 0), liveCalibration=SimpleNamespace(rpyCalib=ANGLES, height=[HEIGHT]),
      cameraOdometry=SimpleNamespace(trans=[speed, 0., 0.], rot=[0., 0., 0.], timestampEof=round(t * 1e9)), liveTracks=SimpleNamespace(points=[]),
      modelV2=SimpleNamespace(laneLines=lines((1.5 * LANE, LANE / 2, -LANE / 2, -1.5 * LANE)), roadEdges=lines((edge, -1.5 * LANE - .5)),
                              laneLineProbs=[.3, .95, .95, .9], roadEdgeStds=[.3, .3], leadsV3=[]))
    self.updated = dict.fromkeys(self, True)


def drive(road, finder):
  """What it says in 6.5 s, with the way at that time."""
  said = []
  for n in range(0, 130, 2):                              # the other pictures are not looked at, so do not draw them
    t = 100 + n * .05
    finder.car(Car(t, edge=LANE / 2 + (.6 if road.gutter else 7.5)))
    answer = finder.picture(road.picture(n, t, SPEED * n * .05))
    if answer is not None:
      said.append((SPEED * n * .05, answer))
  return said


@pytest.fixture(params=sorted(FOCAL), ids=str)
def driven(request, core):
  road = Road(request.param)
  return road, drive(road, hud_marks.Finder(core))


def test_a_line_beside_a_pale_gutter_is_no_double_line(core):
  last = drive(Road(min(FOCAL), gutter=True), hud_marks.Finder(core))[-1][1]
  line, = (line for line in last['lines'] if line['place'] == 0)
  assert (line['style'], line['color'], line['alpha']) == ('solid', 'yellow', 1.)


def test_the_road_is_found_as_it_is(driven):
  road, said = driven
  assert len(said) >= 60                                   # ten a second
  way, last = said[-1]
  assert last['speed'] == SPEED and last['valid'] and last['frameId'] == 128
  assert last['laneWidth'] == pytest.approx(LANE, abs=.15)
  assert max(map(abs, last['center'][3:21:2])) < .2        # 0 to 40 m ahead
  lines = {line['place']: line for line in last['lines'] if line['alpha'] > .5}
  assert (lines[0]['style'], lines[0]['color']) == ('doubleSolid', 'yellow')
  assert (lines[1]['style'], lines[1]['color']) == ('dashed', 'white')
  assert (lines[2]['style'], lines[2]['color'], lines[2]['edge']) == ('solid', 'white', True)
  assert (last['laneIndex'], last['laneCount']) == (1, 2)


def test_what_is_painted_is_found_in_its_place(driven):
  road, said = driven
  found = {}
  for way, answer in said:
    for mark in answer['marks']:
      if mark['alpha'] > .9:
        xy = np.array(mark['xy']).reshape(-1, 2)
        found.setdefault(mark['kind'], []).append((way + xy[:, 0].min(), way + xy[:, 0].max(), xy[:, 1].min(), xy[:, 1].max(), way))
  assert set(found) == {'crosswalk', 'stopLine', 'arrow'}
  bars = np.array(found['crosswalk'])
  assert np.median(bars[:, :2]) == pytest.approx(road.crosswalk, abs=1.2)
  assert bars[0, 4] < road.crosswalk - 15                  # soon enough to be of use
  assert np.median(bars[:, 3] - bars[:, 2]) == pytest.approx(.45, abs=.05)
  line = np.array(found['stopLine'])
  assert np.all(line[:, 1] < road.crosswalk - 2) and np.all(line[:, 0] > road.crosswalk - 8)
  arrow = np.array(found['arrow'])
  assert np.median(arrow[:, :2]) == pytest.approx(road.arrow, abs=1.)
  assert abs(np.median(arrow[:, 2:4])) < .6


def test_it_looks_less_while_the_car_stands(core):
  finder, looks = hud_marks.Finder(core), []
  finder._look = lambda picture: looks.append(picture.frame_id)
  finder.marks.message = dict
  for speed, first in ((12., 0), (0., 100)):
    for n in range(first, first + 100):
      finder.car(Car(100 + n * .05, speed))
      finder.picture(SimpleNamespace(frame_id=n, t=100 + n * .05))
  assert 18 <= len([n for n in looks if n < 100]) <= 21 and 9 <= len([n for n in looks if n >= 100]) <= 11


def test_nothing_is_said_of_what_is_not_known(core):
  finder = hud_marks.Finder(core)
  picture = SimpleNamespace(frame_id=1, t=100.)
  assert finder.known is None and finder.picture(picture) is None
  finder.car(Car(98.))                                      # the car's data stopped 2 s ago
  assert finder.picture(picture) is None
  finder.car(Car(100.))
  finder._look = lambda picture: None
  assert finder.picture(picture) is None                    # nothing has been looked at yet
  assert math.isclose(finder.known, 100.)
