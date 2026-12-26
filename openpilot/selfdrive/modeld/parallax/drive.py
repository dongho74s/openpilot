"""Parallax beside the Jetson's model: its forecast is made on the comma while the Jetson computes the same frame.

The head reads the features of the frame before (runner.py), so it needs nothing that the Jetson has not sent yet. modeld gives observe()
every pair of pictures. JoiningModel.run() sends them, calls begin(), then takes the reply and gives it to received(). The Jetson needs about
26 ms and begin() 11 ms, so modelV2 is not later than without it. write() puts the forecast into modelV2.action beside the model's own action:
longitudinal_planner.py and controlsd.py decide whether it drives.

Only Springbok NOO v8 has the features (outputs 18456 to 22040). Off, by the setting ParallaxDrive or another model: nothing of this is
loaded, and the Jetson sends no hidden state."""
from dataclasses import dataclass
import math
import threading
import time

from openpilot.selfdrive.modeld.camera_sync import MAX_CAMERA_SKEW_NS
from openpilot.selfdrive.modeld.jetlink import noo_v8
from openpilot.selfdrive.modeld.parallax.link import CABIN, SIDE, TOKENS, Views, leave_realtime

SETTING = 'ParallaxDrive'
WIDTH = 22040  # outputs of the model up to the head's features (vision/taps.py)
SOURCE_FRESH = .2  # s, of the picture whose features the forecast read: usually .12, and .17 after a missing frame
VIEW_WAIT = .006  # s after the pictures went to the Jetson for the views of the frame before
SLOW, SLOW_FRAMES = .025, 10  # s and how many of them (one is forgotten every 2.5 s): then the comma has no time for it on this drive
LONG_ONLY, LONG_AND_STEER = 1, 2  # modelV2.action.parallaxMode
# The head does not know the route, so NOO v8 steers its turns, exits and forks: from ROUTE_AHEAD before one until the car is out of the bend
FIRST_TURN = 9  # Valhalla command: from here on the road does not simply go on
ROUTE_AHEAD = 100., 12.  # m, or s if that is farther
SAME_TURN = 20.  # m that a turn may seem farther than before
TURN_HOLD, TURN_LONGEST = 2., 20.  # s
BEND = .008, .8  # 1/m, or m/s^2 if that is less
LOG_EVERY = 60.  # s


@dataclass(frozen=True)
class Sample:
  """What the head gets with one frame, besides the pictures."""
  motion: noo_v8.Motion
  left: bool
  right: bool
  left_blindspot: bool
  right_blindspot: bool
  rhd: bool
  sound: tuple  # the microphone's messages since the frame before, and when they were read
  drives: bool  # openpilot has the pedals: a forecast is wanted, not only the history


def load():
  from openpilot.selfdrive.modeld.parallax.context.v4 import V4Context
  from openpilot.selfdrive.modeld.parallax.heads.v4 import V4Head
  from openpilot.selfdrive.modeld.parallax.runner import ParallaxRunner
  return ParallaxRunner(context=V4Context(max_bridge=1), heads=V4Head())


def let_go(runner):
  """The history and the context refer to each other, and modeld has no garbage collection. Not in its thread: this frees some 60 MB."""
  if runner is not None:
    runner.context.history = None


class ParallaxDrive:
  """modeld's own thread calls all of it, and it never raises there."""

  def __init__(self, params=None, load=load, views=Views, ears=None):
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params, self.load, self.make_views, self.make_ears = params, load, views, ears or Ears
    self.on = self.given_up = False
    self.loading = None  # of the thread that loads them: what it made
    self.runner = self.views = self.ears = None
    self.next_poll = 0.
    self.sample = self.forecast = None
    self.job = None  # for the views, once they are done with the frame before
    self.begun = False
    self.slow = 0.
    self.turn = None  # (command, m) of the route, while NOO v8 steers for it. A gap in the route shorter than TURN_HOLD does not end it
    self.turn_seen = self.turn_until = -math.inf
    self.next_log = self.next_error = 0.
    self.stats = Stats()

  @property
  def state(self):
    """For the model status: off, loading, warming, ready or failed."""
    if self.given_up:
      return 'failed'
    if not self.on:
      return 'off'
    if self.runner is None:
      return 'loading'
    return 'ready' if self.forecast is not None or self.stats.warm else 'warming'

  def _switch(self, connected, sm):
    now = time.monotonic()
    if now < self.next_poll and (connected or not self.on):
      return
    self.next_poll = now + 1.
    on = connected and not self.given_up and self.params.get_bool(SETTING)
    if on and not self.on:
      if (sm['carControl'].latActive or sm['carControl'].longActive) and not sm['carState'].standstill:
        return  # loading takes the interpreter from modeld's thread for some ms at a time
      self.on, self.loading = True, Loading()
      threading.Thread(target=self._load, args=(self.loading,), name='parallax-load', daemon=True).start()
    elif self.on and not on:
      self._stop()
    elif self.runner is None and self.loading is not None and self.loading.done:
      if self.loading.runner is None:
        self.given_up = True
        self._stop()
      else:
        self.runner, self.views, self.ears = self.loading.runner, self.loading.views, self.loading.ears

  def _load(self, loading):
    from openpilot.common.swaglog import cloudlog
    try:
      leave_realtime()
      runner = self.load()
      loading.views, loading.ears = self.make_views(), self.make_ears()
      loading.runner = runner
      cloudlog.warning('Parallax %s loaded', runner.heads.name)
    except Exception:
      cloudlog.exception('Parallax could not be loaded')
    loading.done = True
    if loading.unwanted:
      if loading.views is not None:
        loading.views.close()
      let_go(loading.runner)

  def _stop(self):
    if self.loading is not None:
      self.loading.unwanted = True
      if self.loading.done:
        if self.loading.views is not None:
          self.loading.views.close()
        threading.Thread(target=let_go, args=(self.loading.runner,), name='parallax-free', daemon=True).start()
    self.on = self.begun = False
    self.loading = self.runner = self.views = self.ears = self.sample = self.forecast = None
    self.stats = Stats()

  def observe(self, connected, drives, sm, main, extra, rpy, camera):
    """With every pair of pictures, before the model runs. connected, drives: the model that has the features.
    main, extra: camera_sync.FrameMeta of the road and the wide camera. rpy, camera: None until the first calibration."""
    self.sample = self.forecast = None
    try:
      self._switch(bool(connected), sm)
      if self.runner is None:
        return
      sound = self.ears.listen(sm)
      motion = noo_v8.motion(sm, main) if drives else None  # calibrated, in D
      if motion is None or camera is None or abs(main.timestamp_sof - extra.timestamp_sof) > MAX_CAMERA_SKEW_NS:
        self._forget()
        return
      cs, dm = sm['carState'], sm['driverMonitoringState']
      self._take_views()
      job = main.frame_id, extra.frame_id, rpy, camera.ecam.intrinsics, camera.dcam.focal_length
      self.job = None if self.views.send(*job) else job
      self.sample = Sample(motion, bool(cs.leftBlinker), bool(cs.rightBlinker), bool(cs.leftBlindspot), bool(cs.rightBlindspot), bool(dm.isRHD), sound,
                           bool(sm['carControl'].longActive) and not (cs.gasPressed or cs.brakePressed or cs.softHoldActive))
    except Exception:
      self._failed('input')

  @property
  def wanted(self):
    """This frame needs the hidden state from the Jetson."""
    return self.sample is not None

  def begin(self):
    """While the Jetson computes this frame. The forecast of a frame with an incomplete history is None."""
    sample, self.begun = self.sample, False
    started = time.monotonic()
    try:
      if self.job is not None:
        self._take_views(VIEW_WAIT)
        self.views.send(*self.job)
        self.job = None
      looked = time.monotonic()
      self.runner.context.rhd = sample.rhd
      self.runner.set_blindspot(sample.left_blindspot, sample.right_blindspot)
      motion, audio = sample.motion, self.ears.features(*sample.sound)
      self.forecast = self.runner.begin(motion.frame, motion.timestamp, motion.speed, motion.curvature, sample.left, sample.right,
                                        audio=audio, history_only=not sample.drives)
      self.begun = True
      self._timed(looked - started, time.monotonic() - looked)
    except Exception:
      self._failed('forecast')

  def _take_views(self, wait=0.):
    context = self.runner.context
    for kind, frame, answer in self.views.collect(wait):
      if kind == SIDE:
        context.add_side_answer(frame, answer)
      elif kind == TOKENS:
        context.add_side_tokens(frame, answer.reshape(50, -1))
      elif kind == CABIN:
        context.add_cabin_answer(frame, answer)

  def _timed(self, waited, spent):
    from openpilot.common.swaglog import cloudlog
    context, source = self.runner.context, self.sample.motion.frame - 1
    self.stats.frames += 1
    self.stats.side += source in context.side_answers
    self.stats.cabin += source in context.cabin_answers
    self.stats.waited, self.stats.spent = self.stats.waited + waited, self.stats.spent + spent
    self.stats.longest = max(self.stats.longest, spent)
    self.stats.warm = len(self.runner.context.tokens) == self.runner.context.tokens.maxlen
    self.slow = max(0., self.slow - .02) + (spent > SLOW)
    if self.slow >= SLOW_FRAMES:
      cloudlog.error('Parallax is off until the next start: the comma has no time for it')
      self.given_up = True
      self._stop()
      return
    now = time.monotonic()
    if now >= self.next_log:
      if self.next_log:
        cloudlog.warning('Parallax: %s', self.stats)
        self.stats = Stats(warm=self.stats.warm)
      self.next_log = now + LOG_EVERY

  def received(self, outputs):
    """The Jetson's outputs of the frame that begin() began. They are read in the next begin(), nothing waits for that."""
    if self.begun:
      self.begun = False
      self.runner.finish_later(outputs[:WIDTH].copy())  # noo_v8 changes them

  def write(self, action, noo):
    """Into modelV2.action, right before it is sent. noo: noo_v8.Navigation."""
    turning = self._route_turn(noo)
    forecast, sample = self.forecast, self.sample
    if (forecast is None or sample is None or noo_v8.current(sample.motion) is None or
        noo_v8.camera_clock() - forecast.source_timestamp_ns * 1e-9 > SOURCE_FRESH):
      return
    action.parallaxMode = LONG_ONLY if turning else LONG_AND_STEER
    action.parallaxAcceleration = forecast.acceleration
    action.parallaxCurvature = forecast.curvature
    action.parallaxShouldStop = forecast.should_stop

  def _route_turn(self, noo):
    now, motion = time.monotonic(), None if self.sample is None else self.sample.motion
    ahead = noo.maneuver if noo is not None and noo.maneuver is not None and noo.maneuver[0] >= FIRST_TURN else None
    here = False
    if ahead is None or motion is None:
      if now >= self.turn_until:
        self.turn = None
    # once for this turn, also when the car slows down and 12 s are fewer metres
    elif ahead[1] <= max(ROUTE_AHEAD[0], ROUTE_AHEAD[1] * motion.speed) or (
         self.turn is not None and ahead[0] == self.turn[0] and ahead[1] <= self.turn[1] + SAME_TURN):
      self.turn, here = ahead, True
    else:
      self.turn = None
    if here or noo is not None and noo.turning:
      self.turn_seen, self.turn_until = now, now + TURN_HOLD
    elif motion is not None and now < self.turn_until and abs(motion.curvature) > min(BEND[0], BEND[1] / max(motion.speed, 1.) ** 2):
      self.turn_until = min(now + TURN_HOLD, self.turn_seen + TURN_LONGEST)
    return now < self.turn_until

  def reset(self):
    """The Jetson no longer drives: its next outputs do not follow the ones before."""
    self.sample = self.forecast = None
    self._forget()

  def _forget(self):
    self.begun = self.stats.warm = False
    if self.runner is not None and self.runner.context.last_frame_id is not None:
      self.runner.reset()

  def _failed(self, what):
    from openpilot.common.swaglog import cloudlog
    self.reset()
    now = time.monotonic()
    if now >= self.next_error:  # a traceback with every frame would make modeld late
      self.next_error = now + 10.
      cloudlog.exception('Parallax %s failed, the model drives', what)


class Ears:
  """The cabin microphone and openpilot's own alert sounds. Without them the head goes on, as the rows of the training without sound."""
  def __init__(self):
    from openpilot.cereal import messaging
    from openpilot.selfdrive.modeld.parallax.audio import AudioBuffer
    self.buffer, self.drain, self.socket = AudioBuffer(), messaging.drain_sock, messaging.sub_sock('rawAudioData', conflate=False)

  def listen(self, sm):
    """Every frame. The messages of a frame that does not get to features() are lost, and AudioBuffer sees the gap."""
    self.buffer.add_alert(sm.logMonoTime['selfdriveState'], sm['selfdriveState'].alertSound.raw)
    return self.drain(self.socket), time.monotonic_ns()

  def features(self, messages, now):
    return self.buffer.step(messages, (), now)


@dataclass
class Loading:
  runner: object = None
  views: object = None
  ears: object = None
  done: bool = False
  unwanted: bool = False


@dataclass
class Stats:
  frames: int = 0
  side: int = 0  # frames with the view of the frame before, in time
  cabin: int = 0
  waited: float = 0.  # s
  spent: float = 0.
  longest: float = 0.
  warm: bool = False

  def __str__(self):
    n = max(1, self.frames)
    return (f'{self.frames} frames, begin {self.spent / n * 1e3:.1f} ms (longest {self.longest * 1e3:.1f}), waited {self.waited / n * 1e3:.1f} ms, ' +
            f'side view {100 * self.side // n}%, windows {100 * self.cabin // n}%')

