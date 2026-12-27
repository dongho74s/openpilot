"""When Parallax drives: modelV2.action.parallax*, which modeld/parallax/drive.py makes beside the model's own action.

Pedals (longitudinal_planner.apply_parallax): the lower of the plan and Parallax. It can brake harder or stop, never go faster. A car that
stands for it stays until Parallax lets it go or the driver does: a forecast that is missing for a second is no reason to start.
Steering (controlsd): its curvature in place of the model's, while openpilot has the pedals too, as in commaai's openpilot. A hand on the
wheel and a lane change get the usual steering. The limits of the usual steering hold for it as well (clip_curvature, the car's own).
ParallaxSteer says where: it hardly comes back to the middle of its lane (on 2026-12-27 an eighth of what the model does, 22 s of 3 min over a
line), so by default it steers only where no lane line beside the car can be seen."""
import math
import time
from types import SimpleNamespace

from openpilot.cereal import car, log
from openpilot.selfdrive.modeld.constants import ModelConstants

SETTING = 'ParallaxDrive'
STEER_SETTING = 'ParallaxSteer'
NOWHERE, NO_LINES, EVERYWHERE = 0, 1, 2
LONG_ONLY, LONG_AND_STEER = 1, 2  # parallaxMode
NO_FIXED_GAS, STAY = 1, 2  # parallaxStop: LongControl's start gives no more than a target that hardly asks to go, or any
FRESH = .15  # s, of a message
CAMERA_FRESH = .2  # s, of the picture that the forecast is for: usually .07 to .13. The features are of the one or two before it
MIN_ACCEL, MAX_ACCEL = -3.5, 2.
MAX_CURVATURE = .3  # 1/m
OFF = log.LaneChangeState.off
LongCtrlState = car.CarControl.Actuators.LongControlState


def camera_clock():
  return time.clock_gettime(time.CLOCK_BOOTTIME) if hasattr(time, 'CLOCK_BOOTTIME') else time.monotonic()


def openpilot_has_pedals(cs, long_active):
  return (long_active and not (cs.gasPressed or cs.brakePressed or cs.softHoldActive or cs.brakeHoldActive or cs.parkingBrake) and
          str(cs.gearShifter) == 'drive')


def fresh(sm, service, now):
  return sm.valid[service] and sm.alive[service] and 0 <= now - sm.logMonoTime[service] * 1e-9 < FRESH


def model_is_fresh(sm, now, camera_now=None):
  return fresh(sm, 'modelV2', now) and 0 <= (camera_clock() if camera_now is None else camera_now) - sm['modelV2'].timestampEof * 1e-9 < CAMERA_FRESH


def request(sm, cs, long_active, now, camera_now=None):
  """modelV2.action when Parallax may drive with it, or None."""
  action = sm['modelV2'].action
  if (action.parallaxMode not in (LONG_ONLY, LONG_AND_STEER) or not openpilot_has_pedals(cs, long_active) or not cs.canValid or
      not model_is_fresh(sm, now, camera_now) or not fresh(sm, 'carState', now) or
      not MIN_ACCEL <= action.parallaxAcceleration <= MAX_ACCEL or not abs(action.parallaxCurvature) <= MAX_CURVATURE):
    return None
  return action


class ParallaxPedals:
  """What becomes of the plan's target with it, every plan.

  shouldStop is for a car that stands. In a stop LongControl no longer looks at the target, nor does the car's own code: while the wheels
  turn, that would take braking away that the plan asks for. The end of a stop is a start for it, on many cars with a fixed gas."""
  HARDER, SOFTER = 5., 2.5  # m/s^3: how fast its part of the braking comes and goes. The plan's own is not held up
  STANDS = .5  # m/s: Parallax asks for a stop below .3
  # m/s^2 at least from its stop on until that holds the car, which else creeps on (lead_stop_early.STOP_ACCEL), and m/s^3 while it still rolls
  LAST, FIRMER, FIRMEST = -.35, .4, -1.
  STOOD = .3  # s: GM's standstill begins at .09 m/s

  def __init__(self):
    self.cut = 0.  # m/s^2 below the plan's own target
    self.stops = False  # it wants the car to stand
    self.holds = False  # and the car does
    self.stood = 0.  # s
    self.last = self.LAST
    self.stop = 0  # longitudinalPlan.parallaxStop
    self.target = 0.  # the last one, with or without Parallax

  def update(self, action, on, with_us, cs, state, target, should_stop, dt):
    """action: request()'s. on: the setting. with_us: openpilot_has_pedals(). state: LongControl's. Returns the target and shouldStop."""
    previous, cutting, held = self.target, self.cut > 0., self.holds
    self.target, self.cut, self.holds = target, 0., False
    self.stood = self.stood + dt if cs.standstill else 0.
    if not on:
      action = None  # modeld reads the setting at another moment
    if not with_us:
      self.stops, self.stop = False, 0
      return target, should_stop
    if action is not None:
      self.stops = action.parallaxShouldStop
    elif not on or cs.vEgo > self.STANDS:
      self.stops = False

    if not self.stops:
      self.last = self.LAST
    elif not cs.standstill:
      self.last = max(self.FIRMEST, self.last - self.FIRMER * dt)

    if action is not None or self.stops or cutting:
      wanted = action.parallaxAcceleration if action is not None else math.inf
      if self.stops:
        wanted = min(wanted, 0. if held and cs.standstill else self.last)
      wanted = max(wanted, previous - self.HARDER * dt)
      if cutting:
        wanted = min(wanted, previous + self.SOFTER * dt)
      self.target = min(target, wanted)
      self.cut = target - self.target
    self.holds = cs.standstill and (self.stops and (held or self.stood > self.STOOD) or held and self.target <= 0.)
    if self.stops or self.holds:
      self.stop = STAY
    elif self.cut > 0. or self.stop and state not in (LongCtrlState.pid, LongCtrlState.off):
      self.stop = NO_FIXED_GAS
    else:
      self.stop = 0
    return self.target, should_stop or self.holds


def read_where(params):
  """ParallaxSteer. Missing, not registered or out of range: the default."""
  try:
    where = params.get(STEER_SETTING, return_default=True)
  except Exception:  # e.g. the native params registry is not rebuilt yet
    where = None
  return where if where in (NOWHERE, NO_LINES, EVERYWHERE) else NO_LINES


def line_beside(sm, now, camera_now=None):
  """How sure the model is of the clearer one of the two lines beside the car; 1 when it does not say, or said it too long ago."""
  if not model_is_fresh(sm, now, camera_now):
    return 1.
  try:
    probs = sm['modelV2'].laneLineProbs
    left, right = float(probs[1]), float(probs[2])
  except (AttributeError, IndexError, TypeError, ValueError):
    return 1.
  return max(left, right) if 0. <= left <= 1. and 0. <= right <= 1. else 1.


class ParallaxSteering:
  """Whether it steers this frame. The rules and numbers are ajouatom/openpilot's (7c927b5a0c, controls/lib/parallax_steering.py), but for
  those of the lane lines."""
  HANDS = .75  # s after a hand on the wheel or a lane change: both have short gaps
  TURN_EXIT = 6.  # s after a turn desire: it ends before the wheel comes back
  FADE_IN, FADE_OUT = .5, 1.  # s until plan() goes with the wheel, and until it no longer does
  LINE, NO_LINE = .4, .3  # line_beside() above or below it. A line that the car was over still had .4 to .5
  LINE_AFTER, NO_LINE_AFTER = .1, .3  # s of it: the wheel does not change hands for a line that flickers, and sooner to the model
  TAKE_OVER = .5  # s from the curvature of before to its own, where the lines end
  SMOOTH = .1  # s, controlsd's filter of the model's curvature: both come in steps of 50 ms

  def __init__(self):
    self.active = False
    self.where = NO_LINES  # controlsd reads the setting
    self.line = True  # a line beside the car can be seen
    self.line_changes = None  # time from which on that has been otherwise
    self.taken, self.before = 0., None  # s it steers, and the curvature of before
    # 1/m that plan() moves the path by, what that was when the wheel last changed hands, and whose hands plan() last saw
    self.shift = self.shift_then = 0.
    self.had_wheel = False
    self.turn_sign = 0
    self.exit_until = self.hold_until = 0.
    self.weight = 0.  # of plan()

  def _look_for_lines(self, now, line):
    if (line > (self.NO_LINE if self.line else self.LINE)) == self.line:
      self.line_changes = None
    elif self.line_changes is None:
      self.line_changes = now
    elif now - self.line_changes >= (self.NO_LINE_AFTER if self.line else self.LINE_AFTER):
      self.line, self.line_changes = not self.line, None

  def select(self, now, cs, meta, action, lateral_active, line=1.):
    """Every control frame. action: request()'s. line: line_beside()."""
    self.active = self._select(now, cs, meta, action, lateral_active, line)
    if not self.active or self.where == EVERYWHERE:
      self.taken, self.before = 0., None
    return self.active

  def _select(self, now, cs, meta, action, lateral_active, line):
    self._look_for_lines(now, line)
    if not lateral_active:
      self.turn_sign = 0
      self.exit_until = self.hold_until = self.weight = self.shift = self.shift_then = 0.
      return False
    turning = meta.desire in (log.Desire.turnLeft, log.Desire.turnRight)
    if turning:
      self.turn_sign = -1 if meta.desire == log.Desire.turnLeft else 1
      self.exit_until = now + self.TURN_EXIT
    if cs.steeringPressed or meta.laneChangeState != OFF:
      self.hold_until = max(self.hold_until, now + self.HANDS)
    if action is None or action.parallaxMode != LONG_AND_STEER:
      return False
    # No second start of a turn that the model has finished: its path is straight again, or bends the other way.
    if (not turning and now < self.exit_until and self.turn_sign * action.desiredCurvature <= 0. and
        self.turn_sign * action.parallaxCurvature > .003):
      self.hold_until = max(self.hold_until, self.exit_until)
    return now >= self.hold_until and (self.where == EVERYWHERE or self.where == NO_LINES and not self.line)

  def curvature(self, cs, meta, action, previous, dt):
    """What the wheel gets while it steers. Where the lines end, that goes over from the curvature of before, and as smoothly as the model's."""
    if self.where == EVERYWHERE:
      return self.target(cs, meta, action.parallaxCurvature, previous, dt)
    if self.before is None:
      self.before = previous
    self.taken += dt
    share = min(1., self.taken / self.TAKE_OVER)
    wanted = share * action.parallaxCurvature + (1. - share) * self.before  # between the two, wherever its own goes meanwhile
    return wanted + math.exp(-dt / self.SMOOTH) * (previous - wanted)

  @staticmethod
  def target(cs, meta, raw, previous, dt):
    """A 100 ms filter above 20 m/s on a straight road. It fades out before bends and is off for a turn."""
    if cs.vEgo <= 20. or cs.leftBlinker or cs.rightBlinker or meta.desire != log.Desire.none:
      return raw
    accel = max(abs(raw), abs(previous)) * cs.vEgo ** 2
    weight = min(1., (cs.vEgo - 20.) / 2., max(0., (.8 - accel) / .4))
    return raw + weight * math.exp(-dt / .10) * (previous - raw)

  def plan(self, model, curvature, v_ego, dt):
    """modelV2 for latcontrol_torque with this desired curvature, every control frame. Its path comes and goes as the wheel does."""
    change = dt / self.FADE_IN if self.active else -dt / self.FADE_OUT
    self.weight = min(1., max(0., self.weight + change))
    shift = curvature - model.action.desiredCurvature
    if self.where == EVERYWHERE:
      self.shift = self.shift_then = self.weight * shift
      self.had_wheel = self.active
      return plan_for_steering(model, curvature, v_ego, self.weight) if self.weight > 0. else model

    if self.active != self.had_wheel:
      self.had_wheel, self.shift_then = self.active, self.shift
    if self.active:  # with the wheel (curvature()), from what was left of it
      share = min(1., self.taken / self.FADE_IN)
      self.shift = share * shift + (1. - share) * self.shift_then
    else:  # what is left only gets less: the model's path may bend by now, and the request follows that later
      left = math.copysign(max(0., abs(self.shift) - abs(self.shift_then) * dt / self.FADE_OUT), self.shift)
      self.shift = min(max(shift, min(0., left)), max(0., left))
    return plan_for_steering(model, model.action.desiredCurvature + self.shift, v_ego) if self.shift else model


def plan_for_steering(model, curvature, v_ego, weight=1.):
  """modelV2 as latcontrol_torque reads it: the neural feedforward looks ahead in the model's path. While Parallax asks for another curvature than
  the model, that path moves by the difference of now; the wheel would otherwise be steered back to where only the model wants to go."""
  if len(model.acceleration.y) != ModelConstants.IDX_N:
    return model
  shift = weight * (curvature - model.action.desiredCurvature) * v_ego ** 2
  return SimpleNamespace(orientation=model.orientation, acceleration=SimpleNamespace(y=[y + shift for y in model.acceleration.y]))
