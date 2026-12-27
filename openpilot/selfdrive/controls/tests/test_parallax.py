"""Parallax at the pedals and the wheel (lib/parallax.py): its rules, apply_parallax of the planner without the native MPC, and controlsd's
complete state_control (test_lateral_startup_control.py)."""
import math
import time
from types import SimpleNamespace as NS
from unittest import mock

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import parallax
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.parallax import EVERYWHERE, LONG_AND_STEER, LONG_ONLY, NO_LINES, NOWHERE
from openpilot.selfdrive.controls.tests.test_cutin_early_brake import hooks
from openpilot.selfdrive.controls.tests.test_lateral_startup_control import control_fixture
from openpilot.selfdrive.controls.tests.test_longcontrol_start_plan import control  # noqa: F401
from openpilot.selfdrive.modeld.constants import ModelConstants

NOW, DT = 100., .05
LCS, Desire = log.LaneChangeState, log.Desire


def action(mode=LONG_AND_STEER, accel=-1., curvature=.01, stop=False, model_curvature=0.):
  return log.ModelDataV2.Action.new_message(desiredCurvature=model_curvature, parallaxMode=mode, parallaxAcceleration=accel,
                                            parallaxCurvature=curvature, parallaxShouldStop=stop)


def car_state(**kw):
  base = {'gasPressed': False, 'brakePressed': False, 'softHoldActive': False, 'brakeHoldActive': False, 'parkingBrake': False, 'gearShifter': 'drive',
          'canValid': True, 'standstill': False, 'vEgo': 10., 'aEgo': 0., 'steeringPressed': False, 'leftBlinker': False, 'rightBlinker': False}
  return NS(**(base | kw))


class SM(dict):
  def __init__(self, a, cs=None, age=.03, long_active=True):
    super().__init__(modelV2=NS(action=a, timestampEof=int((NOW - .08) * 1e9)), carState=cs or car_state(), carControl=NS(longActive=long_active),
                     controlsState=NS(longControlState=LongCtrlState.pid))
    self.valid, self.alive = dict.fromkeys(self, True), dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, int((NOW - age) * 1e9))


def request(sm, long_active=True):
  return parallax.request(sm, sm['carState'], long_active, NOW, NOW)


def test_request():
  assert request(SM(action())).parallaxAcceleration == -1.
  assert request(SM(action(LONG_ONLY))) is not None
  assert request(SM(action()), long_active=False) is None
  assert request(SM(log.ModelDataV2.Action.new_message())) is None  # off, and what older logs and other models have
  assert request(SM(action(mode=3))) is None


@pytest.mark.parametrize('state', ({'gasPressed': True}, {'brakePressed': True}, {'softHoldActive': True}, {'brakeHoldActive': True},
                                   {'parkingBrake': True}, {'gearShifter': 'reverse'}, {'gearShifter': 'neutral'}, {'canValid': False}))
def test_no_request_with_this_car_state(state):
  assert request(SM(action(), car_state(**state))) is None


@pytest.mark.parametrize('service', ('modelV2', 'carState'))
@pytest.mark.parametrize('what', ('valid', 'alive', 'old', 'future'))
def test_no_request_from_old_or_invalid_messages(service, what):
  sm = SM(action())
  if what in ('valid', 'alive'):
    getattr(sm, what)[service] = False
  else:
    sm.logMonoTime[service] = int((NOW - (.151 if what == 'old' else -.01)) * 1e9)
  assert request(sm) is None


def test_no_request_for_an_old_picture():
  sm = SM(action())
  for age, usable in ((.199, True), (.201, False), (-.01, False)):
    sm['modelV2'].timestampEof = int((NOW - age) * 1e9)
    assert (request(sm) is not None) == usable


@pytest.mark.parametrize('kw', ({'accel': math.nan}, {'accel': -3.6}, {'accel': 2.1}, {'accel': -math.inf}, {'curvature': math.nan},
                                {'curvature': .31}, {'curvature': math.inf}))
def test_no_request_out_of_range(kw):
  assert request(SM(action(**kw))) is None


# The planner

def planner(a=.4, v=14.5, stop=False, previous=None, on=True):
  """previous: the target sent before this plan (None: so near that nothing is held up)"""
  coasting = NS(resets=0)
  coasting.reset = lambda: setattr(coasting, 'resets', coasting.resets + 1)
  p = NS(dt=DT, output_a_target=a, output_v_target_now=v, output_j_target_now=.5, output_should_stop=stop, a_desired=a, coasting_target=.2,
         coasting=coasting, parallax_pedals=parallax.ParallaxPedals(), parallax_on=False, parallax_count=0, params=NS(get_bool=lambda name: p.on), on=on)
  p.parallax_pedals.target = -3.5 if previous is None else previous
  return p


apply_parallax, = hooks('apply_parallax')
apply_parallax.__globals__['parallax'] = parallax


def plan(p, sm, reset_state=False):
  apply_parallax(p, sm, reset_state, now=NOW, camera_now=NOW)
  return p


def test_the_lower_one_drives():
  p = plan(planner(previous=-.9), SM(action(accel=-1.)))
  assert p.output_a_target == p.parallax_pedals.target == p.a_desired == -1. and p.parallax_pedals.cut == pytest.approx(1.4)
  assert p.output_v_target_now == pytest.approx(10. - 1. * DT) and p.output_j_target_now == pytest.approx(-.1 / DT)
  assert not p.output_should_stop and p.coasting_target == 0. and p.coasting.resets == 1
  p = plan(planner(a=-2.), SM(action(accel=-1.)))  # the plan brakes harder
  assert (p.output_a_target, p.output_v_target_now, p.output_j_target_now, p.a_desired, p.parallax_pedals.cut) == (-2., 14.5, .5, -2., 0.)
  assert p.coasting.resets == 0 and p.parallax_pedals.target == -2.
  p = plan(planner(), SM(action(accel=1.5)))  # never faster
  assert (p.output_a_target, p.parallax_pedals.cut) == (.4, 0.)
  p = plan(planner(a=1.), SM(action(accel=.5)))  # less gas
  assert p.output_a_target == .5 and p.output_v_target_now == pytest.approx(10.025)


@pytest.mark.parametrize('a, accel, rolling, standing', ((.4, .05, -.37, -.35), (-.7, .05, -.7, -.7), (.4, -1., -1., -1.)))
def test_either_one_stops_the_car(a, accel, rolling, standing):
  p = plan(planner(a=a), SM(action(accel=accel, stop=True), car_state(vEgo=.1)))
  assert not p.output_should_stop and p.output_a_target == p.a_desired == rolling and p.parallax_pedals.stop == parallax.STAY
  p = planner(a=a)
  p.parallax_pedals.stood = .3
  plan(p, SM(action(accel=accel, stop=True), car_state(vEgo=0., standstill=True)))
  assert p.output_should_stop and p.output_v_target_now == 0. and p.output_a_target == p.a_desired == standing
  p = plan(planner(a=-.5, stop=True), SM(action(accel=1.), car_state(vEgo=.0)))
  assert p.output_should_stop and p.output_a_target == -.5


@pytest.mark.parametrize('case', ('reset', 'off', 'gas', 'long'))
def test_the_plan_is_untouched_without_it(case):
  sm = SM(action(LONG_AND_STEER if case != 'off' else 0, stop=True), car_state(gasPressed=case == 'gas'), long_active=case != 'long')
  p = plan(planner(), sm, reset_state=case == 'reset')
  assert (p.output_a_target, p.output_v_target_now, p.output_j_target_now, p.a_desired, p.coasting_target) == (.4, 14.5, .5, .4, .2)
  assert not p.output_should_stop and p.coasting.resets == 0 and p.parallax_pedals.cut == 0. and not p.parallax_pedals.stops


GONE = 0  # parallaxMode without a forecast


class Drive:
  """apply_parallax plan by plan, and the car's LongControl five times with each"""
  def __init__(self, lc=None):
    self.p, self.lc = planner(previous=0.), lc

  def __call__(self, a, sm, plans=1, stop=False, a_ego=0., lead=False):
    p, cs, out = self.p, sm['carState'], []
    for _ in range(plans):
      p.output_a_target = p.a_desired = a
      p.output_v_target_now, p.output_should_stop = max(0., cs.vEgo + a * DT), stop
      if self.lc is not None:
        sm['controlsState'].longControlState = self.lc.long_control_state
      plan(p, sm)
      if self.lc is not None:
        lc_plan = NS(aTarget=p.output_a_target, vTargetNow=p.output_v_target_now, jTargetNow=0., shouldStop=p.output_should_stop, hasLead=lead, fcw=False,
                     longitudinalPlanSource='cruise', cruiseCoastingTarget=0., cruiseCoastingPercent=0, cruiseTarget=40.,
                     parallaxStop=p.parallax_pedals.stop)
        car = NS(vEgo=cs.vEgo, vEgoRaw=cs.vEgo, aEgo=a_ego, brakePressed=False, gasPressed=False, softHoldActive=0, standstill=cs.standstill,
                 cruiseState=NS(enabled=True, standstill=False), carrotCruise=0, vCruise=40.)
        radar = NS(leadOne=NS(status=lead, dRel=7.6, vLead=0.), leadTwo=NS(status=False))
        for _ in range(5):
          accel = float(self.lc.update(True, car, lc_plan, (-3.5, 2.), .01, radar)[0])
          out.append((self.lc.long_control_state == LongCtrlState.stopping, accel))
      else:
        out.append((p.output_a_target, p.output_should_stop))
    return out


CARS = 'CHEVROLET_TRAVERSE', 'CHEVROLET_VOLT', 'CHEVROLET_BOLT_EUV', 'CHEVROLET_BOLT_ACC_PEDAL'


def standing(mode=LONG_AND_STEER, accel=.05, stop=True, **kw):
  return SM(action(mode, accel=accel, stop=stop), car_state(**({'vEgo': 0., 'standstill': True} | kw)))


def almost(mode=LONG_AND_STEER, accel=-.2, stop=True, v=.24):
  return standing(mode, accel, stop, vEgo=v, standstill=False)


@pytest.mark.parametrize('car', CARS)
def test_a_missing_forecast_does_not_start_the_car(control, car):
  d = Drive(control(car))
  stopping, brake = d(.35, standing(), plans=60)[-1]
  assert stopping and brake < (-.45 if 'BOLT' not in car else -.24)
  assert set(d(.35, standing(GONE), plans=200)) == {(True, brake)} and d.p.parallax_pedals.stop == parallax.STAY
  assert d(.35, standing(accel=.6, stop=False), plans=40)[-1][1] > .3  # it lets go


@pytest.mark.parametrize('what', ('gas', 'off', 'gear', 'disengaged', 'rolls'))
def test_what_ends_its_stop(what):
  d = Drive()
  d(.35, standing(), plans=10)
  if what == 'off':
    d.p.on = False
  sm = standing(GONE, **{'gas': {'gasPressed': True}, 'gear': {'gearShifter': 'neutral'}, 'rolls': {'vEgo': .6, 'standstill': False}}.get(what, {}))
  sm['carControl'].longActive = what != 'disengaged'
  d(.35, sm, plans=26)
  assert not d.p.parallax_pedals.stops and not d.p.parallax_pedals.stop
  assert d(.35, standing(GONE), plans=10)[-1] == (.35, False)


@pytest.mark.parametrize('car', CARS)
@pytest.mark.parametrize('what', ('go', 'off'))
def test_the_end_of_its_stop_is_no_gas_while_the_plan_brakes(control, car, what):
  """LongControl leaves a stop with the car's starting gas, whatever the target is (Codex review 2026-12-27)."""
  d = Drive(control(car))
  d(-.25, almost(v=.12), plans=10, a_ego=-.2)
  d(-.25, standing(), plans=10)
  d.p.on = what != 'off'
  out = d(-.25, standing(stop=what == 'off', accel=.2), plans=30)
  # the plan asks to go for a moment, and the car begins to roll
  first = d(.125, standing(stop=what == 'off', accel=.4), plans=8)
  assert not first[-1][0]
  out += d(-.6, almost(v=.11, stop=what == 'off', accel=.4), plans=8)
  for v in np.arange(.12, .8, .02):
    out += d(-.4, almost(v=v, stop=what == 'off', accel=.4), a_ego=.2)
  assert max(accel for _, accel in out) <= -.2
  d(.35, standing(accel=.6, stop=False), plans=20)


@pytest.mark.parametrize('car', CARS)
def test_a_start_that_it_brakes_gets_no_gas(control, car):
  """The plan goes, the car rolls and LongControl still starts: many cars give a fixed gas then."""
  d = Drive(control(car))
  d(-.5, standing(GONE), plans=20, stop=True)
  assert not d(.5, standing(GONE), plans=10)[-1][0]
  out = d(.5, almost(v=.2, accel=.0), plans=20)
  assert out[-1][1] <= -.3 and not out[-1][0]


@pytest.mark.parametrize('car', CARS)
def test_a_target_that_hardly_asks_to_go_is_no_start(control, car):
  d = Drive(control(car))
  d(-.25, standing(), plans=10)
  d(.3, standing(accel=.8, stop=False), plans=10)
  for a in (.01, float(np.float32(.1))):
    assert max(accel for _, accel in d(a, almost(v=.11, accel=.8, stop=False), plans=4)) <= a + .001
  # and one that asked for more, until its stop is there
  d = Drive(control(car))
  d(-.25, standing(), plans=10)
  d(.8, standing(accel=.8, stop=False), plans=20)
  for i in range(8):
    accel = d(.8, almost(v=.2, accel=-.1))[-1][1]
    assert accel <= max(-.3, .8 - .25 * (i + 1)) + .01


def test_the_bolt_does_not_go_on_braking_after_it(control):
  """Its limit for the gas after a start began at the last output, also below 0 (Codex review 2026-12-27)."""
  d = Drive(control('CHEVROLET_BOLT_EUV'))
  d(-.25, standing(), plans=10)
  d(.5, standing(accel=.8, stop=False), plans=10)
  d(.5, almost(v=.2, accel=-1.2, stop=False), plans=10)
  assert not d.lc.long_control_state == LongCtrlState.pid
  after = [d(.5, almost(GONE, v=.7))[-1][1] for _ in range(20)]
  assert after[14] > 0. and after[-1] > .2


@pytest.mark.parametrize('car', CARS)
@pytest.mark.parametrize('creep, delay', ((.3, 3), (.2, 5), (.1, 2)))
def test_a_car_that_creeps_stays(control, car, creep, delay):
  """It pushes on by itself, and its brake comes late: let go before the stop has it, it rolled on for ever (Codex review 2026-12-27)."""
  d, v, metres, brakes = Drive(control(car)), .28, [], [0.] * delay
  for i in range(200):  # 10 s
    brakes.append(min(0., d(.35, standing(vEgo=v, standstill=v < .09, accel=0.))[-1][1]))
    a = creep + brakes[-1 - delay]
    v = max(0., v + a * DT)
    metres.append(v * DT)
  assert sum(metres) < .3 and not any(metres[60:])


def test_it_stands_on_a_hill_after_it_rolled_back(control):
  d = Drive(control())
  d(-.5, standing(GONE), plans=20, stop=True)
  d(.4, standing(GONE), plans=10)
  d.lc.creep_start.rolled_back = True
  d(.4, almost(v=-.12, accel=0.), plans=4)
  assert max(accel for _, accel in d(.4, standing(accel=0.), plans=10)) <= 0.


def test_it_stops_the_car_before_it_holds_it():
  """GM's standstill begins at .09 m/s, and in a stop its code no longer looks at the target."""
  d = Drive()
  d(-.6, almost(v=.1), plans=5)
  out = d(-.6, standing(), plans=10)
  assert [stop for _, stop in out] == [False] * 6 + [True] * 4 and out[0][0] == -.6


@pytest.mark.parametrize('car', CARS)
def test_its_stop_takes_no_braking_away(control, car):
  """Whatever the plan asks for while the wheels turn, and also when it stops too later on: at least what it had been without Parallax."""
  rng = np.random.default_rng(7)
  for _ in range(12):
    with_it, without = Drive(control(car)), Drive(control(car))
    v, a = .6, -.3
    for i in range(40):
      v, a = max(.05, v - .02), float(np.clip(a + rng.normal(0, .25), -2., -.05))
      stop, a_ego = i >= 30, float(rng.uniform(-.7, -.2))
      x, y = (d(a, almost(mode, v=v, stop=v < .3), stop=stop, a_ego=a_ego) for d, mode in ((with_it, LONG_AND_STEER), (without, GONE)))
      assert max(p - q for (_, p), (_, q) in zip(x, y, strict=True)) < 1e-6, (i, v, a)


def test_the_stop_of_the_plan_is_as_before(control):
  both, alone = Drive(control()), Drive(control())
  outs = [d(-1., almost(mode, v=.2), plans=10, stop=True, a_ego=-.2) for d, mode in ((both, LONG_AND_STEER), (alone, GONE))]
  assert outs[0] == outs[1]


def test_a_forecast_after_it_was_turned_off_is_not_used():
  """modeld and the planner read the setting at different moments."""
  d, sm = Drive(), SM(action(accel=-1.))
  d(.3, sm, plans=20)
  d.p.on, d.p.parallax_count = False, 0
  going = [-1.] + [a for a, _ in d(.3, sm, plans=20)]
  assert going[-1] == .3 and np.diff(going).min() >= 0.
  d.p.on, d.p.parallax_count = True, 0
  d(.35, standing(), plans=10)
  d.p.on, d.p.parallax_count = False, 0
  d(.35, standing(GONE), plans=10)
  assert d(.35, standing()) == [(.35, False)]


def test_it_brakes_and_lets_go_without_a_jump():
  d, sm, gone = Drive(), SM(action(accel=-1.)), SM(action(GONE))
  d(.3, gone, plans=3)
  coming = [.3] + [a for a, _ in d(.3, sm, plans=10)]
  assert coming[-1] == -1. and np.diff(coming).min() >= -5. * DT - 1e-6 and coming[6] == -1.
  going = coming[-1:] + [a for a, _ in d(.3, gone, plans=20)]
  assert going[-1] == .3 and 0. <= np.diff(going).min() and np.diff(going).max() <= 2.5 * DT + 1e-6
  d(.3, sm, plans=10)
  assert d(-3., sm)[0][0] == -3.  # the plan's own braking is not held up
  assert d(.3, gone)[0][0] == .3  # nor let go more slowly


# Steering

def ParallaxSteering(where=EVERYWHERE):
  s = parallax.ParallaxSteering()
  s.where = where
  return s


def meta(desire=Desire.none, change=LCS.off):
  return NS(desire=desire, laneChangeState=change)


def test_steering_needs_its_mode():
  s = ParallaxSteering()
  assert s.select(1., car_state(), meta(), action(), True) and s.active
  assert not s.select(1., car_state(), meta(), action(LONG_ONLY), True)
  assert not s.select(1., car_state(), meta(), None, True)
  assert not s.select(1., car_state(), meta(), action(), False) and not s.active


@pytest.mark.parametrize('change', (LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing))
def test_hands_and_lane_changes_take_the_wheel(change):
  for busy in ((car_state(steeringPressed=True), meta()), (car_state(), meta(change=change))):
    s = ParallaxSteering()
    assert s.select(0., car_state(), meta(), action(), True)
    assert not s.select(1., *busy, action(), True)
    assert not s.select(1.7, car_state(), meta(), action(), True)  # .75 s after it
    assert s.select(1.76, car_state(), meta(), action(), True)
    # also while there was no request to refuse
    assert not s.select(2., *busy, None, True) and not s.select(2.5, car_state(), meta(), action(), True)


def test_a_finished_turn_does_not_start_again():
  left = Desire.turnLeft
  s = ParallaxSteering()
  assert s.select(0., car_state(), meta(left), action(curvature=-.08, model_curvature=-.05), True)
  assert s.select(1., car_state(), meta(), action(curvature=-.05, model_curvature=-.02), True)  # the wheel comes back
  assert not s.select(2., car_state(), meta(), action(curvature=-.05, model_curvature=.001), True)
  assert not s.select(5.9, car_state(), meta(), action(curvature=0., model_curvature=.001), True)
  assert s.select(6.1, car_state(), meta(), action(curvature=0., model_curvature=.001), True)
  s = ParallaxSteering()
  s.select(0., car_state(), meta(Desire.turnRight), action(curvature=.08, model_curvature=.05), True)
  assert not s.select(2., car_state(), meta(), action(curvature=.05, model_curvature=-.001), True)


def test_filter_on_a_fast_straight_road_only():
  t = parallax.ParallaxSteering.target
  assert t(car_state(vEgo=15.), meta(), .001, 0., DT_CTRL) == .001
  assert t(car_state(vEgo=30., leftBlinker=True), meta(), .0001, 0., DT_CTRL) == .0001
  assert t(car_state(vEgo=30.), meta(Desire.turnLeft), .0001, 0., DT_CTRL) == .0001
  assert t(car_state(vEgo=30.), meta(), .0002, 0., DT_CTRL) == pytest.approx(.0002 * (1 - math.exp(-.1)))
  assert t(car_state(vEgo=30.), meta(), .002, 0., DT_CTRL) == .002  # 1.8 m/s^2: a bend


def model(curvature=0., n=ModelConstants.IDX_N):
  m = log.ModelDataV2.new_message()
  m.action.desiredCurvature = curvature
  for field in ('orientation', 'acceleration'):
    xyz = getattr(m, field)
    xyz.x, xyz.y, xyz.z = ([float(i) / 10 for i in range(n)],) * 3
  return m


def test_the_path_of_the_feedforward_moves_with_the_request():
  m = model(.001)
  moved = parallax.plan_for_steering(m, .003, 10.)
  np.testing.assert_allclose(moved.acceleration.y, np.array(list(m.acceleration.y)) + .2, atol=1e-6)
  assert list(moved.orientation.x) == list(m.orientation.x) and list(moved.orientation.y) == list(m.orientation.y)
  np.testing.assert_allclose(parallax.plan_for_steering(m, m.action.desiredCurvature, 10.).acceleration.y, list(m.acceleration.y), atol=1e-7)
  empty = model(n=0)
  assert parallax.plan_for_steering(empty, .01, 10.) is empty


def test_the_path_comes_and_goes_with_the_wheel():
  """At once, it had turned the feedforward round (Codex review 2026-12-27)."""
  m, s = model(-.002), ParallaxSteering()
  y = np.array(list(m.acceleration.y))

  def shifts(active, seconds):
    s.active = active
    return [float(np.mean(np.array(s.plan(m, .002, 20., DT_CTRL).acceleration.y) - y)) for _ in range(round(seconds / DT_CTRL))]
  assert shifts(False, .1) == [0.] * 10 and s.plan(m, .002, 20., DT_CTRL) is m
  seen = shifts(True, 1.) + shifts(False, .6) + shifts(True, .5) + shifts(False, 1.5)
  assert seen[60:100] == pytest.approx([1.6] * 40, abs=1e-5) and seen[159] == pytest.approx(.64, abs=1e-4) and seen[209] == pytest.approx(1.6, abs=1e-5)
  assert seen[-1] == 0. and np.abs(np.diff([0., *seen])).max() < 1.6 * .021
  shifts(True, 1.)
  s.select(3.01, car_state(), meta(), None, False)  # no steering at all
  s.plan(m, .002, 20., 0.)
  assert s.weight == 0.


def looks(s, line, seconds, now, **kw):
  """select() at 100 Hz with this line_beside(). Returns whether it steered in each frame, and the time."""
  seen = [s.select(now + i * DT_CTRL, car_state(), meta(), kw.get('action', action()), True, line) for i in range(round(seconds / DT_CTRL))]
  return seen, now + seconds


def test_it_steers_where_no_line_can_be_seen():
  s, now = ParallaxSteering(NO_LINES), 10.
  seen, now = looks(s, .9, 1., now)
  assert not any(seen)
  seen, now = looks(s, .1, 1., now)
  assert not any(seen[:30]) and all(seen[32:])  # .3 s
  seen, now = looks(s, .39, 1., now)  # neither: as before
  assert all(seen)
  seen, now = looks(s, .41, 1., now)
  assert all(seen[:10]) and not any(seen[12:])  # .1 s
  seen, now = looks(s, .31, 1., now)
  assert not any(seen)


def test_a_line_that_flickers_does_not_change_hands():
  s, now = ParallaxSteering(NO_LINES), 10.
  for _ in range(20):
    for line in (.05, .9):  # as seen in the snow: a few pictures each
      seen, now = looks(s, line, .15, now)
      assert not any(seen)
  _, now = looks(s, 0., 1., now)
  for _ in range(20):
    for line, seconds in ((.9, .05), (.1, .1)):
      seen, now = looks(s, line, seconds, now)
      assert all(seen)


def test_the_setting_says_where():
  for where, without, with_line in ((NOWHERE, False, False), (NO_LINES, True, False), (EVERYWHERE, True, True)):
    assert looks(ParallaxSteering(where), 0., 1., 10.)[0][-1] is without
    assert looks(ParallaxSteering(where), 1., 1., 10.)[0][-1] is with_line
  s = ParallaxSteering(NO_LINES)
  looks(s, 0., 1., 10.)
  assert not s.select(11., car_state(steeringPressed=True), meta(), action(), True, 0.)  # hands first
  assert not s.select(11.5, car_state(), meta(), action(), True, 0.) and s.select(11.8, car_state(), meta(), action(), True, 0.)


@pytest.mark.parametrize('probs, want', (([.9, .2, .1, .9], .2), ([0., .1, .6, 0.], .6), ([], 1.), ([.1, .1], 1.), ([0., math.nan, .1, 0.], 1.),
                                         ([0., .1, math.nan, 0.], 1.), ([0., -.1, .1, 0.], 1.), ([0., .1, 1.2, 0.], 1.), (None, 1.)))
def test_the_clearer_line_beside_the_car(probs, want):
  assert parallax.line_beside(seen_lines(probs), NOW, NOW) == want


def seen_lines(probs):
  sm = SM(action())
  sm['modelV2'].laneLineProbs = probs
  return sm


@pytest.mark.parametrize('what', ('valid', 'alive', 'logMonoTime', 'picture'))
def test_an_old_or_invalid_model_does_not_say_that_the_lines_ended(what):
  sm = seen_lines([0.] * 4)
  assert parallax.line_beside(sm, NOW, NOW) == 0.
  if what == 'picture':
    sm['modelV2'].timestampEof -= int(.13 * 1e9)
  else:
    getattr(sm, what)['modelV2'] = (NOW - .2) * 1e9 if what == 'logMonoTime' else False
  assert parallax.line_beside(sm, NOW, NOW) == 1.


@pytest.mark.parametrize('value, want', ((0, NOWHERE), (1, NO_LINES), (2, EVERYWHERE), (3, NO_LINES), (-1, NO_LINES), (None, NO_LINES), ('x', NO_LINES)))
def test_reading_the_setting(value, want):
  assert parallax.read_where(NS(get=lambda key, return_default: value if key == 'ParallaxSteer' else 1 / 0)) == want


def test_an_unknown_setting_is_the_default():
  def get(*_a, **_kw):
    raise KeyError
  assert parallax.read_where(NS(get=get)) == NO_LINES


def test_the_wheel_goes_over_where_the_lines_end():
  s, a = ParallaxSteering(NO_LINES), action(curvature=.01)
  _, now = looks(s, 0., 1., 10., action=a)
  got = [.002]
  for _ in range(100):
    got.append(s.curvature(car_state(), meta(), a, got[-1], DT_CTRL))
  assert got[25] == pytest.approx(.0045, abs=.0003) and got[50] == pytest.approx(.0085, abs=.0003) and got[100] == pytest.approx(.01, abs=.0001)
  assert 0. < min(np.diff(got)) and max(np.diff(got)) < .008 / 48  # no faster than in .48 s
  assert not s.select(now, car_state(steeringPressed=True), meta(), a, True, 0.)
  s.select(now + 1., car_state(), meta(), a, True, 0.)
  assert s.curvature(car_state(), meta(), a, -.01, DT_CTRL) == pytest.approx(-.01, abs=.0001)  # again from where the wheel is
  assert ParallaxSteering(EVERYWHERE).curvature(car_state(), meta(), a, .002, DT_CTRL) == a.parallaxCurvature  # as before


def test_on_the_way_over_the_wheel_stays_between_the_two():
  """The model wants .0002 all the time, Parallax .004 and soon less. The difference of the first moment took it to -.0011 (Codex review)."""
  s, desired, got = ParallaxSteering(NO_LINES), .0002, []
  looks(s, 0., 1., 10.)
  for i in range(80):
    desired = s.curvature(car_state(), meta(), action(curvature=max(.0005, .004 - i // 5 * .001)), desired, DT_CTRL)
    got.append(desired)
  assert .0002 <= min(got) and max(got) < .002 and got[-1] == pytest.approx(.0005, abs=.00002)


def test_a_change_of_the_setting_on_the_way_over():
  s, a, desired = ParallaxSteering(NO_LINES), action(curvature=.004), 0.
  _, now = looks(s, 0., 1., 10., action=a)
  got = []
  for where, frames in ((NO_LINES, 10), (EVERYWHERE, 100), (NO_LINES, 100)):
    s.where = where
    for _ in range(frames):
      now += DT_CTRL
      assert s.select(now, car_state(), meta(), a, True, 0.)
      desired = s.curvature(car_state(), meta(), a, desired, DT_CTRL)
      got.append(desired)
  assert got[10:] == pytest.approx([.004] * 200)


class Wheel:
  """The frames of controlsd: who steers, the request, and what plan() moves the model's path by (1/m)."""
  def __init__(self, where=NO_LINES, v_ego=16.):
    self.s, self.v_ego, self.now, self.desired, self.shifts, self.steers = ParallaxSteering(where), v_ego, 10., 0., [], []

  def go(self, seconds, line, model_curvature, parallax_curvature, mode=LONG_AND_STEER):
    m, a = model(model_curvature), action(mode, curvature=parallax_curvature, model_curvature=model_curvature)
    y = np.array(list(m.acceleration.y))
    for _ in range(round(seconds / DT_CTRL)):
      self.now += DT_CTRL
      cs = car_state(vEgo=self.v_ego)
      on = self.s.select(self.now, cs, meta(), a, True, line)
      wanted = self.s.curvature(cs, meta(), a, self.desired, DT_CTRL) if on else model_curvature + math.exp(-.1) * (self.desired - model_curvature)
      limit = 5. / self.v_ego ** 2 * DT_CTRL  # clip_curvature
      self.desired += min(limit, max(-limit, wanted - self.desired))
      path = self.s.plan(m, self.desired, self.v_ego, DT_CTRL)
      self.shifts.append(float(np.mean(np.array(path.acceleration.y) - y)) / self.v_ego ** 2)
      self.steers.append(on)
      between = sorted((0., self.desired - model_curvature))  # the model's path, or that of the request
      assert between[0] - 1e-7 <= self.shifts[-1] <= between[1] + 1e-7
    return self


def test_the_path_goes_over_with_the_wheel_and_back():
  w = Wheel().go(1., .9, .001, .003)
  assert not any(w.steers) and w.shifts == [0.] * 100
  w.go(1.5, .1, .001, .003)
  assert w.steers[-1] and w.shifts[-1] == pytest.approx(.002, abs=1e-5)
  w.go(1.5, .9, .001, .003)
  assert not w.steers[-1] and w.shifts[-1] == 0.
  assert np.abs(np.diff(w.shifts)).max() < .0003 and min(w.shifts) >= 0.


@pytest.mark.parametrize('end', ('line', 'setting'))
def test_a_shift_that_has_gone_does_not_come_back_in_the_next_bend(end):
  """Parallax went straight where the model bent; then the model straightened and bent again (Codex review)."""
  w = Wheel().go(1.5, .1, .003, 0.)
  assert w.shifts[-1] == pytest.approx(-.003, abs=1e-5)
  if end == 'setting':
    w.s.where = NOWHERE
  line = .9 if end == 'line' else .1
  w.go(.2, line, .003, 0.)
  assert w.shifts[-1] < -.0002
  n = len(w.shifts)
  w.go(.25, line, 0., 0.).go(.5, line, .003, 0.)
  assert w.shifts[n:] == [0.] * 75  # nor turned round when the model straightened before the request did


def test_the_path_does_not_jump_when_the_wheel_comes_back_soon():
  """A line for .2 s, and a bend that both see while the model steers (Codex review)."""
  for before in (.25, .29, .3, .31, .35):  # the bend begins before, with and after the way over
    w = Wheel().go(1.5, .1, 0., 1e-6).go(.2, .9, 0., 1e-6).go(before, .1, 0., 1e-6)
    n = len(w.shifts)
    w.go(1., .1, .003, .003)
    assert w.steers[n] is (before > .3) and w.steers[n + 10] and w.shifts[n - 1] == pytest.approx(0., abs=1e-6)
    assert np.abs(np.diff(w.shifts[n - 1:])).max() < (.0004 if before > .3 else .00007), before
  # with some of it left, it goes on from there
  w = Wheel().go(1.5, .1, 0., .01).go(.12, .9, 0., .01).go(1., .1, 0., .01)
  back = max(i for i in range(1, len(w.steers)) if w.steers[i] and not w.steers[i - 1])
  assert .001 < w.shifts[back - 1] < .006 and np.abs(np.diff(w.shifts[back - 5:])).max() < .0004


def test_no_edge_where_little_is_left():
  """One late picture: at .01997 m/s^2 between the two the weight was 0 after it, at .02002 it was .99 (Codex review)."""
  weights = []
  for difference in np.arange(0., .03, .0005):
    s, m = ParallaxSteering(NO_LINES), model(0.)
    s.active = True
    for _ in range(100):
      s.plan(m, difference / 16 ** 2, 16., DT_CTRL)
    s.active = False
    s.plan(m, difference / 16 ** 2, 16., DT_CTRL)
    weights.append(s.weight)
  assert weights[0] == 0. and weights[-1] == pytest.approx(.99) and 0. <= min(np.diff(weights)) and max(np.diff(weights)) < .03


def test_a_change_of_the_setting_does_not_move_the_path_at_once():
  w = Wheel(EVERYWHERE).go(1.5, .1, 0., .002)
  for where in (NO_LINES, EVERYWHERE, NOWHERE):
    w.s.where = where
    w.go(1.2, .1, 0., .002)
  assert np.abs(np.diff(w.shifts)).max() < .0003 and w.shifts[-1] == 0.


@pytest.mark.parametrize('first, line, seconds', ((NO_LINES, .9, .12), (EVERYWHERE, .1, 0.)))
def test_a_bend_that_ends_after_the_wheel_came_back(first, line, seconds):
  """A shift that was kept from before bent the path to where neither wanted to go (Codex review). go() looks at every frame."""
  w = Wheel(first).go(1.5, .1, .003, 0.).go(seconds, line, .003, 0.)
  w.s.where = NO_LINES
  w.go(.35, .1, .003, 0.)
  assert w.steers[-1]
  for curvature in (.00225, .0015, .00075, 0., 0., 0., 0.):
    w.go(.05, .1, curvature, 0.)


def test_everywhere_on_the_way_over():
  w = Wheel().go(1.25, .1, 0., 0.).go(.2, .9, 0., 0.).go(.4, .1, 0., 0.)
  for curvature in (.00075, .0015, .00225, .003, .003):
    w.go(.05, .1, curvature, 0.)
  assert w.steers[-1]
  w.s.where = EVERYWHERE
  w.go(.1, .1, .003, 0.)
  assert np.abs(np.diff(w.shifts[-11:])).max() < .0001


@pytest.mark.parametrize('where', (NOWHERE, NO_LINES))
def test_a_change_of_the_setting_makes_the_end_no_longer(where):
  w = Wheel(EVERYWHERE).go(1.5, .1, -.008, -.008).go(.3, .1, -.008, -.008, LONG_ONLY)
  for curvature in (-.007, -.006, -.005, -.004):
    w.go(.05, .1, curvature, -.008, LONG_ONLY)
  w.s.where = where
  for i in range(10):
    w.go(.05, .1, -.0036 + i * .0004, -.008, LONG_ONLY)
  assert not w.steers[-1] and w.shifts[-1] == 0. and w.s.weight == 0.  # 1 s after the hand-back


def drive(mode, long_active=True, curvature=.004, model_curvature=.001, seconds=3., frog_parity=True, where=EVERYWHERE, lines=(), **cs):
  control, step = control_fixture()
  control.parallax_steering.where = where
  control.lat_frog_parity = frog_parity  # as the Traverse
  sm = control.sm
  seen = []
  control.LaC = NS(update=lambda *args, model_data: seen.append(model_data) or (0., 0., None), reset=lambda: None, update_live_torque_params=lambda *a: None)
  sm['modelV2'] = model(model_curvature)
  sm['modelV2'].laneLineProbs = list(lines)
  a = sm['modelV2'].action
  a.parallaxMode, a.parallaxAcceleration, a.parallaxCurvature = mode, 0., curvature
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = long_active
  control.CP = control.CP.as_builder()
  control.CP.openpilotLongitudinalControl = True
  for name, value in cs.items():
    setattr(sm['carState'], name, value)
  control.lateral_startup.ready = True
  start = time.monotonic()
  for i in range(int(seconds / DT_CTRL)):
    now = start + i * DT_CTRL
    with mock.patch.object(time, 'monotonic', lambda now=now: now):  # 100 Hz: the loop here is faster
      sm.logMonoTime = dict.fromkeys(sm, int((now - .01) * 1e9))
      sm['modelV2'].timestampEof = int((parallax.camera_clock() - .08) * 1e9)
      cc, _ = step()
  assert cc.latActive
  return control, cc, seen[-1]


def test_controlsd_steers_by_it():
  control, cc, read = drive(LONG_AND_STEER)
  assert control.parallax_steering.active and cc.actuators.curvature == pytest.approx(.004)
  assert not control.clamp_steer_ran
  np.testing.assert_allclose(read.acceleration.y, [i / 10 + .003 * 16 ** 2 for i in range(33)], atol=1e-5)


@pytest.mark.parametrize('kw', ({'mode': 0}, {'mode': LONG_ONLY}, {'mode': LONG_AND_STEER, 'long_active': False},
                                {'mode': LONG_AND_STEER, 'steeringPressed': True}, {'mode': LONG_AND_STEER, 'gearShifter': 'low'}))
def test_controlsd_steers_by_the_model_without_it(kw):
  control, cc, read = drive(**kw)
  assert not control.parallax_steering.active and cc.actuators.curvature == pytest.approx(.001, abs=1e-6)
  assert control.clamp_steer_ran and read is control.sm['modelV2']


@pytest.mark.parametrize('where, lines, parallax_steers', (
  (NOWHERE, (0., 0., 0., 0.), False), (NO_LINES, (0., .1, .1, 0.), True), (NO_LINES, (0., .9, .1, 0.), False), (NO_LINES, (0., .1, .9, 0.), False),
  (NO_LINES, (.9, .1, .1, .9), True), (NO_LINES, (), False), (EVERYWHERE, (0., .9, .9, 0.), True)))
def test_controlsd_steers_by_it_where_the_setting_says(where, lines, parallax_steers):
  control, cc, _ = drive(LONG_AND_STEER, where=where, lines=lines)
  assert control.parallax_steering.active is parallax_steers and control.clamp_steer_ran is not parallax_steers
  assert cc.actuators.curvature == pytest.approx(.004 if parallax_steers else .001, abs=1e-6)


def test_the_limits_of_the_usual_steering_hold():
  _, cc, _ = drive(LONG_AND_STEER, curvature=.05)
  assert cc.actuators.curvature == pytest.approx(3. / 16 ** 2)  # LateralAccelLimit
  _, cc, _ = drive(LONG_AND_STEER, curvature=.05, frog_parity=False)
  assert cc.actuators.curvature == pytest.approx(4.5 / 16 ** 2)
  one, _, _ = drive(LONG_AND_STEER, curvature=.05, seconds=.02)
  assert 0 < one.desired_curvature - one.curvature < .0005  # the jerk limit from where the car is
