"""The process of the side views (views.py) and modeld's side of it (link.py), without a GPU: its nets are the NumPy ones here."""
import functools
import os
from multiprocessing.connection import Connection
from pathlib import Path
import sys
import textwrap
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.transformations.camera import DEVICE_CAMERAS
from .. import link, views
from ..context.indexes import SIDE_LOOKS
from ..context.runtime import SidePictures
from ..heads import v4
from ..vision import cabin, sidenet
from ..vision.side import SideStrips

CAMERAS = DEVICE_CAMERAS[('mici', 'os04c10')]
RPY, K, FOCAL = np.array([.01, .02, -.03]), CAMERAS.ecam.intrinsics, CAMERAS.dcam.focal_length
SHAPE = 760, 1344


class Camera:
  """A camera's VisionIpc client that has these frames. The picture of a frame depends on its number."""
  def __init__(self, frames, connects=True):
    self.frames, self.connects, self.frame_id = list(frames), connects, -1

  def is_connected(self):
    return self.connects

  def connect(self, wait):
    return self.connects

  def recv(self, timeout_ms):
    if not self.frames:
      return None
    self.frame_id = self.frames.pop(0)
    return SimpleNamespace(data=luma(self.frame_id), stride=1408, width=SHAPE[1], height=SHAPE[0])


@functools.lru_cache(maxsize=64)
def luma(frame):
  coarse = np.random.default_rng(frame).integers(0, 256, (SHAPE[0] // 8, 1408 // 8), np.uint8)
  return np.kron(coarse, np.ones((8, 8), np.uint8)).ravel()


def grey(frame):
  return luma(frame).reshape(SHAPE[0], 1408)[:, :SHAPE[1]]


class Net:
  """GpuNet's place"""
  def __init__(self, w):
    self.net = sidenet.SideNet(w)

  def run(self, pictures):
    self.pictures = pictures.copy()
    return self.net(pictures)


@pytest.fixture(scope='module')
def nets():
  return {name: Net(w) for name, w in views.net_weights().items()}


def test_the_nets_are_those_of_the_weights(nets):
  w = views.net_weights()
  assert all(sidenet.is_wide(x) and 'raw' in x and sidenet.side_numbers(x) is None for x in w.values())  # what views.build() can make
  assert sidenet.width(w['side']) == 304 and sidenet.width(w['cabin']) == 384


def test_side_answers(nets):
  p = views.Pictures(nets, wide=Camera(range(1100, 1120)), driver=Camera([]))
  cut, kept, encoder = SideStrips(K), SidePictures(), v4.side_encoder(v4.weights())
  cut.calibrate(RPY)
  for f in range(100, 120):  # the wide camera counts for itself
    kept.add_strips(f, *cut.extract(grey(f + 1000), True))
    if f == 115:
      continue  # not asked for, and still seen by the ones after it
    answer, tokens = p.side(f, f + 1000, RPY, K)
    np.testing.assert_array_equal(nets['side'].pictures, kept.wide_pictures(f))
    np.testing.assert_array_equal(answer, nets['side'].net(kept.wide_pictures(f)))
    np.testing.assert_array_equal(tokens, encoder.tokens(kept.side_pair(f)))
  assert p.side(120, 1120, RPY, K) is None  # no picture of that frame


def test_side_after_a_restart_of_the_cameras(nets):
  p = views.Pictures(nets, wide=Camera([500, 501, 3, 4]), driver=Camera([]))
  assert p.side(500, 500, RPY, K) is not None and p.side(501, 501, RPY, K) is not None
  assert p.side(3, 3, RPY, K) is not None
  assert set(p.kept.wides) == {3}


def test_cabin_answers(nets):
  p = views.Pictures(nets, wide=Camera([]), driver=Camera([100, 101, 102, 104, 105]))
  cut = cabin.CabinWindows()
  cut.calibrate(RPY, FOCAL, SHAPE)
  seen = {}
  for f in (100, 101, 102, 104, 105):
    answer = p.cabin(f, RPY, FOCAL)
    seen[f] = cut.extract(grey(f))
    expected = np.stack([seen.get(f - back, np.zeros_like(seen[f])) for back in SIDE_LOOKS])
    np.testing.assert_array_equal(nets['cabin'].pictures, expected)
    np.testing.assert_array_equal(answer, nets['cabin'].net(expected))
  assert p.cabin(106, RPY, FOCAL) is None


def test_no_camera_no_answer(nets, monkeypatch):
  monkeypatch.setattr(views, 'WIDE_WAIT', .002)
  monkeypatch.setattr(views, 'CABIN_WAIT', .002)
  p = views.Pictures(nets, wide=Camera([5], connects=False), driver=Camera([5], connects=False))
  assert p.side(5, 5, RPY, K) is None and p.cabin(5, RPY, FOCAL) is None


def serve(pictures):
  """views.serve in a thread, and modeld's side of it"""
  import socket
  ours, theirs = socket.socketpair()
  there = Connection(theirs.detach())

  def run():
    try:
      views.serve(there, pictures)
    except (EOFError, ConnectionError):
      there.close()
  threading.Thread(target=run, daemon=True).start()
  v = link.Views.__new__(link.Views)
  v.process, v.connection, v.data, v.ready, v.closed, v.busy = None, Connection(ours.detach()), bytearray(), False, False, 0.
  v.starts, v.lock = 1, threading.Lock()
  return v


def collect(v, seconds=5.):
  """all of the job it has"""
  found, end = [], time.monotonic() + seconds
  while (v.busy or not v.ready) and time.monotonic() < end:
    found += v.collect(.05)
  assert v.ready and not v.busy
  return found


def test_a_job_and_its_answers():
  calls = []

  def side(frame, wide_frame, rpy, intrinsics):
    calls.append((frame, wide_frame, rpy, intrinsics))
    return np.arange(3.), np.full((50, 64), 2.)

  def look(frame, rpy, focal):
    calls.append(focal)
    if frame == 7:
      raise ValueError('a bad picture')
    return np.arange(4.)
  v = serve(SimpleNamespace(side=side, cabin=look))
  assert v.send(1, 2, RPY, K, FOCAL)  # not ready yet: nothing is asked
  assert collect(v) == [] and not calls
  assert v.send(6, 1006, RPY, K, FOCAL) and v.busy
  assert not v.send(7, 1007, RPY, K, FOCAL)  # one at a time
  found = collect(v)
  assert [(kind, frame, x.dtype, x.size) for kind, frame, x in found] == [
    (link.SIDE, 6, np.float32, 3), (link.TOKENS, 6, np.float32, 3200), (link.CABIN, 6, np.float32, 4)]
  frame, wide_frame, rpy, intrinsics = calls[0]
  assert (frame, wide_frame, calls[1]) == (6, 1006, FOCAL)
  np.testing.assert_array_equal(rpy, RPY)
  np.testing.assert_array_equal(intrinsics, K)
  assert v.send(7, 1007, RPY, K, FOCAL)
  assert [x[0] for x in collect(v)] == [link.SIDE, link.TOKENS]  # one of them failed
  v.connection.close()


def test_half_a_message_is_not_waited_for():
  import socket
  ours, theirs = socket.socketpair()
  v = link.Views.__new__(link.Views)
  v.process, v.connection, v.data, v.ready, v.closed, v.busy = None, Connection(ours.detach()), bytearray(), True, False, time.monotonic()
  body = link.HEAD.pack(link.SIDE, 5) + np.arange(20000, dtype=np.float32).tobytes()
  whole = link.SIZE.pack(len(body)) + body
  start = time.monotonic()
  for part in (whole[:2], whole[2:4], whole[4:9], whole[9:4000]):
    theirs.sendall(part)
    assert v.collect(.006) == []
  assert time.monotonic() - start < .2
  rest = whole[4000:] + link.SIZE.pack(link.HEAD.size) + link.HEAD.pack(link.DONE, 5)
  threading.Thread(target=theirs.sendall, args=(rest,), daemon=True).start()  # more than the socket holds
  (kind, frame, answer), = v.collect(2.)
  assert (kind, frame) == (link.SIDE, 5) and not v.busy and not v.data
  np.testing.assert_array_equal(answer, np.arange(20000))
  failed = []
  v._failed = lambda why: failed.append(why) or setattr(v, 'connection', None)
  theirs.sendall(link.SIZE.pack(-1))
  assert v.collect(.1) == [] and isinstance(failed[0], ValueError)


@pytest.mark.parametrize('what', ('dies', 'hangs'))
def test_a_process_that_dies_or_hangs_is_started_once_more(tmp_path, monkeypatch, what):
  script = tmp_path / 'child.py'
  script.write_text(textwrap.dedent(f'''
    import sys, time
    from multiprocessing.connection import Connection
    from openpilot.selfdrive.modeld.parallax.link import HEAD, JOB, READY
    c = Connection(int(sys.argv[1]))
    c.send_bytes(HEAD.pack(READY, 0))
    c.recv_bytes(JOB.size)
    {'sys.exit(1)' if what == 'dies' else 'time.sleep(60)'}
  '''))
  monkeypatch.setattr(link, 'HANGS', .2)
  v = link.Views([sys.executable, str(script)])
  processes, end = set(), time.monotonic() + 30
  while time.monotonic() < end and (v.starts < link.STARTS or v.connection is not None or len(processes) < link.STARTS):
    assert v.collect() == []
    v.send(1, 1, RPY, K, FOCAL)
    if v.process is not None:
      processes.add(v.process)
    time.sleep(.01)
  assert len(processes) == v.starts == link.STARTS and v.connection is None
  time.sleep(.1)
  assert all(p.poll() is not None for p in processes)  # none is left
  assert v.send(1, 1, RPY, K, FOCAL) and v.collect(.01) == []


def test_close_leaves_no_process(tmp_path):
  script = tmp_path / 'child.py'
  script.write_text('import time\ntime.sleep(60)\n')
  v = link.Views([sys.executable, str(script)])
  end = time.monotonic() + 10
  while v.process is None and time.monotonic() < end:
    time.sleep(.01)
  process = v.process
  v.close()
  assert process.wait(5) is not None
  v = link.Views([sys.executable, str(script)])  # closed while it starts
  v.close()
  time.sleep(1.)
  assert v.process is None


def test_the_process_goes_with_modeld(tmp_path):
  """views.main() ends when its connection does. With programs that are never ready."""
  script = tmp_path / 'child.py'
  script.write_text(textwrap.dedent('''
    import sys
    from openpilot.selfdrive.modeld.parallax import views
    views.programs = lambda connection: None if connection.poll(20) else sys.exit(3)
    views.main()
  '''))
  v = link.Views([sys.executable, str(script)])
  end = time.monotonic() + 10
  while v.process is None and time.monotonic() < end:
    time.sleep(.01)
  process = v.process
  v.connection.close()
  assert process.wait(20) == 0


def test_environment():
  assert link.MODULE == views.__name__ and Path(views.__file__).is_file() and os.environ.get('DEV') != 'QCOM'
