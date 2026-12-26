"""Parallax beside the Jetson's model (drive.py): when it runs, what it gets, what goes into modelV2.action, and that nothing of it stops modeld."""
from collections import deque
import gc
import time
from types import SimpleNamespace as NS
import weakref

import numpy as np
import pytest

from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.selfdrive.modeld.jetlink import noo_v8
from .. import drive
from ..context.v4 import V4Context
from ..heads.v4 import V4Head
from ..link import CABIN, SIDE, TOKENS
from ..runner import ParallaxRunner

CAMERA, RPY = DEVICE_CAMERAS[('mici', 'os04c10')], np.zeros(3)
ROW = np.random.default_rng(3).normal(0, .1, 22206).astype(np.float32)


class Params(dict):
  def get_bool(self, name):
    return self.get(name, False)


class Views:
  def __init__(self):
    self.jobs, self.answers, self.closed, self.busy = [], [], False, False

  def send(self, *job):
    if not self.busy:
      self.jobs.append(job)
    return not self.busy

  def collect(self, wait=0.):
    self.busy = False if wait else self.busy
    answers, self.answers = self.answers, []
    return answers

  def close(self):
    self.closed = True


class Ears:
  def listen(self, sm):
    return ['a message'], 5

  def features(self, messages, now):
    assert (messages, now) == (['a message'], 5)
    return 'sound'


class Runner:
  """what drive.py uses of ParallaxRunner"""
  lag = 50_000_000  # ns from the picture whose features it read

  def __init__(self):
    self.context = NS(last_frame_id=None, tokens=deque([0] * 31, maxlen=31), side_answers={}, cabin_answers={}, rhd=None)
    self.heads, self.calls, self.rows, self.resets, self.error = NS(name='fake'), [], [], 0, None

  def set_blindspot(self, left, right):
    self.blindspot = left, right

  def begin(self, *args, audio=None, history_only=False):
    if self.error:
      raise self.error
    self.calls.append((args, audio, history_only))
    self.context.last_frame_id = args[0]
    return None if history_only else NS(acceleration=-.5, curvature=.01, should_stop=False, source_timestamp_ns=args[1] - self.lag)

  def finish_later(self, row):
    self.rows.append(row)

  def reset(self):
    self.resets += 1
    self.context.last_frame_id = None


class SM(dict):
  def __init__(self, now=None):
    now = (time.monotonic() if now is None else now) - .001  # sent a while ago
    super().__init__(
      carState=NS(gearShifter='drive', vEgo=10., standstill=False, leftBlinker=True, rightBlinker=False, leftBlindspot=False, rightBlindspot=True,
                  gasPressed=False, brakePressed=False, softHoldActive=False),
      carControl=NS(currentCurvature=.002, longActive=True, latActive=True),
      liveCalibration=NS(calStatus='calibrated'), driverMonitoringState=NS(isRHD=False), selfdriveState=NS(alertSound=NS(raw=0)))
    self.valid = self.alive = dict.fromkeys(self, True)
    self.recv_time, self.logMonoTime = dict.fromkeys(self, now), dict.fromkeys(self, int(now * 1e9))


def meta(frame, skew=0):
  eof = int(noo_v8.camera_clock() * 1e9) - 40_000_000
  return NS(frame_id=frame, timestamp_eof=eof, timestamp_sof=eof - 10_000_000 + skew)


class Rig:
  def __init__(self, monkeypatch, runner=None, on=True):
    monkeypatch.setattr(drive, 'leave_realtime', lambda: None)
    self.params, self.runner, self.made = Params(ParallaxDrive=on), runner or Runner(), []

    def views():
      self.made.append(Views())
      return self.made[-1]
    self.p = drive.ParallaxDrive(self.params, load=lambda: self.runner, views=views, ears=Ears)
    self.frame = 0

  def observe(self, sm=None, connected=True, drives=True, skew=0, camera=CAMERA):
    self.frame += 1
    self.p.observe(connected, drives, sm or SM(), meta(self.frame), meta(self.frame + 1000, skew), RPY, camera)

  def start(self):
    sm = SM()
    sm['carControl'].longActive = sm['carControl'].latActive = False
    end = time.monotonic() + 5
    while self.p.runner is None and time.monotonic() < end:
      self.p.next_poll = 0.
      self.observe(sm)
      time.sleep(.005)
    assert self.p.runner is self.runner
    self.p.reset()
    self.runner.resets = 0
    return self

  def step(self, noo=None, **kw):
    self.observe(**kw)
    if self.p.wanted:
      self.p.begin()
      self.p.received(ROW)
    action = NS(parallaxMode=0)
    self.p.write(action, noo)
    return action


def noo(command=None, metres=0., turning=False):
  return NS(turning=turning, maneuver=None if command is None else (command, metres))


@pytest.fixture
def rig(monkeypatch):
  return Rig(monkeypatch).start()


def test_off_loads_nothing(monkeypatch):
  r = Rig(monkeypatch, on=False)
  for _ in range(5):
    r.p.next_poll = 0.
    assert r.step().parallaxMode == 0 and not r.p.wanted
  assert r.p.state == 'off' and r.p.loading is None and not r.made


def test_another_model_loads_nothing(monkeypatch):
  r = Rig(monkeypatch)
  r.step(connected=False, drives=False)
  assert r.p.state == 'off' and not r.made


def test_it_loads_only_while_nothing_is_controlled_or_the_car_stands(monkeypatch):
  r = Rig(monkeypatch)
  r.step()
  assert not r.p.on
  sm = SM()
  sm['carState'].standstill = True
  r.p.next_poll = 0.
  r.step(sm=sm)
  assert r.p.on and r.p.state == 'loading'


def test_a_frame(rig):
  action = rig.step()
  assert (action.parallaxMode, action.parallaxAcceleration, action.parallaxCurvature, action.parallaxShouldStop) == (2, -.5, .01, False)
  (frame, eof, speed, curvature, left, right), audio, history_only = rig.runner.calls[-1]
  assert (frame, speed, curvature, left, right, audio, history_only) == (rig.frame, 10., .002, True, False, 'sound', False)
  assert rig.runner.blindspot == (False, True) and rig.runner.context.rhd is False
  job = rig.made[-1].jobs[-1]
  assert job[:2] == (rig.frame, rig.frame + 1000) and job[4] == CAMERA.dcam.focal_length
  np.testing.assert_array_equal(job[3], CAMERA.ecam.intrinsics)
  row = rig.runner.rows[-1]
  assert row.shape == (22040,) and row.base is None  # noo_v8 writes into the outputs before the next frame reads this
  np.testing.assert_array_equal(row, ROW[:22040])


def test_the_pedals_belong_to_the_driver(rig):
  for name in ('gasPressed', 'brakePressed', 'softHoldActive'):
    sm = SM()
    setattr(sm['carState'], name, True)
    assert rig.step(sm=sm).parallaxMode == 0 and rig.runner.calls[-1][2]  # the history goes on
  sm = SM()
  sm['carControl'].longActive = False
  assert rig.step(sm=sm).parallaxMode == 0 and rig.runner.calls[-1][2]
  assert rig.step().parallaxMode == 2 and rig.runner.resets == 0


@pytest.mark.parametrize('what', ('gear', 'calibration', 'skew', 'camera', 'old', 'not driving'))
def test_no_forecast_and_a_new_history(rig, what):
  rig.step()
  sm, kw = SM(), {}
  if what == 'gear':
    sm['carState'].gearShifter = 'reverse'
  elif what == 'calibration':
    sm['liveCalibration'].calStatus = 'uncalibrated'
  elif what == 'skew':
    kw['skew'] = 20_000_001
  elif what == 'camera':
    kw['camera'] = None
  elif what == 'old':
    sm = SM(time.monotonic() - .2)
  else:
    kw['drives'] = False
  n = len(rig.runner.calls)
  assert rig.step(sm=sm, **kw).parallaxMode == 0 and len(rig.runner.calls) == n and rig.runner.resets == 1
  assert rig.step(skew=13_000_000).parallaxMode == 2  # as much as modeld itself takes


def test_turning_it_off_and_on(rig):
  rig.params['ParallaxDrive'] = False
  assert rig.step().parallaxMode == 2  # read once a second
  rig.p.next_poll = 0.
  assert rig.step().parallaxMode == 0 and rig.p.state == 'off' and rig.made[-1].closed
  rig.params['ParallaxDrive'] = True
  rig.p.next_poll = 0.
  rig.start()
  assert rig.step().parallaxMode == 2 and len(rig.made) == 2 and not rig.made[-1].closed


def test_the_jetson_goes(rig):
  rig.step()
  assert rig.step(connected=False, drives=False).parallaxMode == 0 and rig.p.state == 'off' and rig.made[-1].closed  # at once


def test_switched_off_while_it_loads(monkeypatch):
  r = Rig(monkeypatch)
  load = r.p.load
  r.p.load = lambda: time.sleep(.2) or load()
  sm = SM()
  sm['carState'].standstill = True
  r.step(sm=sm)
  assert r.p.state == 'loading'
  r.step(sm=sm, connected=False, drives=False)
  end = time.monotonic() + 5
  while not (r.made and r.made[0].closed) and time.monotonic() < end:
    time.sleep(.01)
  assert r.made[0].closed and r.p.state == 'off' and r.p.runner is None


def test_what_cannot_be_loaded_stays_off(monkeypatch):
  r = Rig(monkeypatch)

  def fail():
    raise ValueError('damaged weights')
  r.p.load = fail
  sm = SM()
  sm['carState'].standstill = True
  end = time.monotonic() + 5
  while r.p.state != 'failed' and time.monotonic() < end:
    r.p.next_poll = 0.
    assert r.step(sm=sm).parallaxMode == 0
    time.sleep(.005)
  assert r.p.state == 'failed' and not r.p.on


def test_an_error_costs_the_forecast_and_nothing_else(rig):
  rig.runner.error = ValueError('nonfinite')
  assert rig.step().parallaxMode == 0 and not rig.p.begun and rig.p.sample is None
  rig.runner.error = None
  assert rig.step().parallaxMode == 2


def test_an_old_forecast_is_not_sent(rig, monkeypatch):
  rig.observe()
  rig.p.begin()
  rig.p.received(ROW)
  now = time.monotonic()
  monkeypatch.setattr(noo_v8.time, 'monotonic', lambda: now + .2)
  action = NS(parallaxMode=0)
  rig.p.write(action, None)
  assert action.parallaxMode == 0


def test_a_forecast_from_old_features_is_not_sent(rig):
  rig.runner.lag = 100_000_000  # one frame was missing
  assert rig.step().parallaxMode == 2
  rig.runner.lag = 170_000_000
  assert rig.step().parallaxMode == 0


def test_a_failed_link_drops_the_frame(rig):
  rig.observe()
  rig.p.begin()
  rig.p.reset()  # JoiningModel, before it falls back
  action = NS(parallaxMode=0)
  rig.p.write(action, None)
  assert action.parallaxMode == 0 and rig.runner.resets == 1


def test_too_slow_for_too_long_turns_it_off(rig, monkeypatch):
  monkeypatch.setattr(drive, 'SLOW', 0.)
  modes = []
  while not rig.p.given_up:
    modes.append(rig.step().parallaxMode)
  assert modes[:-1] == [2] * (len(modes) - 1) and modes[-1] == 0 and len(modes) in (drive.SLOW_FRAMES, drive.SLOW_FRAMES + 1)
  assert rig.p.state == 'failed' and rig.made[-1].closed
  rig.p.next_poll = 0.
  assert rig.step().parallaxMode == 0 and rig.p.state == 'failed'


def test_single_slow_frames_do_not(rig, monkeypatch):
  for i in range(600):  # one in 60
    monkeypatch.setattr(drive, 'SLOW', 0. if i % 60 == 0 else 1.)
    assert rig.step().parallaxMode == 2


def test_the_views_reach_the_context(rig):
  got = []
  rig.runner.context.add_side_answer = lambda f, x: got.append((SIDE, f, x.shape))
  rig.runner.context.add_side_tokens = lambda f, x: got.append((TOKENS, f, x.shape))
  rig.runner.context.add_cabin_answer = lambda f, x: got.append((CABIN, f, x.shape))
  views = rig.made[-1]
  views.answers = [(SIDE, 7, np.zeros(100)), (TOKENS, 7, np.zeros(1600)), (CABIN, 7, np.zeros(90))]
  rig.step()
  assert got == [(SIDE, 7, (100,)), (TOKENS, 7, (50, 32)), (CABIN, 7, (90,))]
  # still at the frame before: waited for in begin(), and then this one is sent
  views.busy, n = True, len(views.jobs)
  rig.observe()
  assert len(views.jobs) == n and rig.p.job is not None
  rig.p.begin()
  assert views.jobs[-1][0] == rig.frame and rig.p.job is None


@pytest.mark.parametrize('command, metres, mode', (
  (None, 0., 2), (8, 5., 2), (10, 99., 1), (15, 119., 1), (10, 121., 2), (20, 80., 1), (24, 100., 1), (26, 50., 1), (10, 2000., 2)))
def test_noo_v8_steers_the_route(rig, command, metres, mode):
  assert rig.step(noo=noo(command, metres)).parallaxMode == mode  # 10 m/s: 12 s are 120 m


def test_one_change_of_the_wheel_for_one_turn(rig):
  """Slowing down for it: 12 s are fewer and fewer metres (Codex review 2026-12-27)."""
  modes, metres, speed, gaps = [], 330., 25., (9, 10, 30)
  while metres > 0:
    sm = SM()
    sm['carState'].vEgo = speed
    modes.append(rig.step(noo=noo() if len(modes) in gaps else noo(20, metres), sm=sm).parallaxMode)
    metres, speed = metres - speed * .25, max(8., speed - .4)
  assert modes[0] == 2 and modes[-1] == 1 and sum(a != b for a, b in zip(modes, modes[1:], strict=False)) == 1
  rig.p.turn_until = 0.
  assert rig.step(noo=noo(20, 400.)).parallaxMode == 2  # the next one, of the same kind


def test_a_route_turn_ends_when_the_car_is_out_of_the_bend(rig, monkeypatch):
  start = clock = time.monotonic()
  offset = [0.]
  monkeypatch.setattr(drive.time, 'monotonic', lambda: clock + offset[0])
  camera = noo_v8.camera_clock()
  monkeypatch.setattr(noo_v8, 'camera_clock', lambda: camera + offset[0])

  def mode(noo, curvature):
    sm = SM(clock + offset[0])
    sm['carControl'].currentCurvature = curvature
    rig.frame += 1
    now = int((camera + offset[0]) * 1e9) - 40_000_000
    m = NS(frame_id=rig.frame, timestamp_eof=now, timestamp_sof=now)
    rig.p.observe(True, True, sm, m, m, RPY, CAMERA)
    if rig.p.wanted:
      rig.p.begin()
      rig.p.received(ROW)
    action = NS(parallaxMode=0)
    rig.p.write(action, noo)
    offset[0] += .05
    return action.parallaxMode
  assert [mode(noo(10, 5.), .0) for _ in range(5)] == [1] * 5
  bend = [mode(noo(), .05) for _ in range(60)]  # 3 s
  assert bend == [1] * 60
  after = [mode(noo(), .001) for _ in range(60)]
  assert after[:38] == [1] * 38 and after[42:] == [2] * 18
  # a long bend is not the turn any more
  mode(noo(10, 5.), .0)
  assert 395 <= sum(m == 1 for m in (mode(noo(), .05) for _ in range(500))) <= 445
  assert start == clock


def test_a_fast_ramp_is_a_bend(rig):
  """.003 at 25 m/s are 1.9 m/s^2"""
  rig.p.sample = NS(motion=NS(speed=25., curvature=.003))
  rig.p.turn_seen, rig.p.turn_until = time.monotonic(), time.monotonic() + .5
  assert rig.p._route_turn(noo()) and rig.p.turn_until > time.monotonic() + 1.9
  rig.p.sample.motion.curvature, rig.p.turn_until = .001, time.monotonic() + .5
  assert rig.p._route_turn(noo()) and rig.p.turn_until < time.monotonic() + .6


def test_its_history_is_freed_without_a_garbage_collector(monkeypatch):
  """modeld has none (config_realtime_process)."""
  r = Rig(monkeypatch, runner=ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head()))
  monkeypatch.setattr(Ears, 'features', lambda self, messages, now: None)
  r.start()
  for _ in range(5):
    r.step()
  gone = weakref.ref(r.runner.context)
  gc.collect()
  gc.disable()
  try:
    r.runner = None
    r.step(connected=False, drives=False)
    end = time.monotonic() + 5
    while gone() is not None and time.monotonic() < end:
      time.sleep(.01)
    assert gone() is None
  finally:
    gc.enable()


@pytest.mark.parametrize('wide_and_cabin', (False, True))
def test_the_real_head(monkeypatch, wide_and_cabin):
  """31 frames of history, then a forecast with every frame, equal to the runner's own"""
  r = Rig(monkeypatch, runner=ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head()))
  monkeypatch.setattr(Ears, 'features', lambda self, messages, now: None)
  monkeypatch.setattr(drive, 'SLOW', 1e9)
  r.start()
  own = ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())
  rng, forecasts = np.random.default_rng(4), 0
  base = int(noo_v8.camera_clock() * 1e9)
  for i in range(36):
    row = rng.normal(0, .1, 22206).astype(np.float32)
    sm = SM()
    eof = base + i * 50_000_000
    monkeypatch.setattr(noo_v8, 'camera_clock', lambda eof=eof: eof * 1e-9 + .04)
    r.frame = i + 1
    m = NS(frame_id=r.frame, timestamp_eof=eof, timestamp_sof=eof)
    if wide_and_cabin and i:
      from .. import views
      from ..vision import sidenet
      w = views.net_weights()
      sizes = (SIDE, sidenet.answer_size(w['side'])), (TOKENS, 1600), (CABIN, sidenet.answer_size(w['cabin']))
      answers = [(kind, r.frame - 1, rng.normal(0, 1, size).astype(np.float32)) for kind, size in sizes]
      r.made[-1].answers = list(answers)
      own.context.add_side_answer(*answers[0][1:])
      own.context.add_side_tokens(answers[1][1], answers[1][2].reshape(50, 32))
      own.context.add_cabin_answer(*answers[2][1:])
    r.p.observe(True, True, sm, m, m, RPY, CAMERA)
    r.p.begin()
    r.p.received(row)
    row[:] = 0  # as noo_v8 changes it
    action = NS(parallaxMode=0)
    r.p.write(action, None)
    own.set_blindspot(False, True)
    expected = own.begin(r.frame, eof, 10., .002, True, False)
    own.finish(r.p.runner.kept_row)
    assert (action.parallaxMode == 2) == (expected is not None) == (i >= 30)
    if expected is not None:
      forecasts += 1
      assert (action.parallaxAcceleration, action.parallaxCurvature) == (expected.acceleration, expected.curvature)
  assert forecasts == 6
