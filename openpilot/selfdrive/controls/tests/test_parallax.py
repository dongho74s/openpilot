"""Parallax at the pedals and the wheel (lib/parallax.py): its rules, apply_parallax of the planner without the native MPC, and controlsd's
complete state_control (test_lateral_startup_control.py)."""
import math
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import parallax
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.parallax import LONG_AND_STEER, LONG_ONLY, ParallaxSteering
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
  t = ParallaxSteering.target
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


def drive(mode, long_active=True, curvature=.004, model_curvature=.001, seconds=3., frog_parity=True, **cs):
  control, step = control_fixture()
  control.lat_frog_parity = frog_parity  # as the Traverse
  sm = control.sm
  seen = []
  control.LaC = NS(update=lambda *args, model_data: seen.append(model_data) or (0., 0., None), reset=lambda: None, update_live_torque_params=lambda *a: None)
  sm['modelV2'] = model(model_curvature)
  a = sm['modelV2'].action
  a.parallaxMode, a.parallaxAcceleration, a.parallaxCurvature = mode, 0., curvature
  sm['selfdriveState'].enabled = sm['selfdriveState'].active = long_active
  control.CP = control.CP.as_builder()
  control.CP.openpilotLongitudinalControl = True
  for name, value in cs.items():
    setattr(sm['carState'], name, value)
  control.lateral_startup.ready = True
  for _ in range(int(seconds / DT_CTRL)):
    now = time.monotonic()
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


def test_the_limits_of_the_usual_steering_hold():
  _, cc, _ = drive(LONG_AND_STEER, curvature=.05)
  assert cc.actuators.curvature == pytest.approx(3. / 16 ** 2)  # LateralAccelLimit
  _, cc, _ = drive(LONG_AND_STEER, curvature=.05, frog_parity=False)
  assert cc.actuators.curvature == pytest.approx(4.5 / 16 ** 2)
  one, _, _ = drive(LONG_AND_STEER, curvature=.05, seconds=.02)
  assert 0 < one.desired_curvature - one.curvature < .0005  # the jerk limit from where the car is
