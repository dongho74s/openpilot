"""BoltLowSpeedBrake EARLY in the production planner (user request 2026-12-04): the statements of
LongitudinalPlanner.__init__ and update that set it up and apply it, run without loading the native MPC (as
test_longitudinal_preview_release.py does). The pure functions and the CarController part are in
opendbc_repo/opendbc/car/gm/tests/test_bolt_low_speed_brake.py."""
import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.gm import bolt_low_speed_brake as lsb

LIB = Path(__file__).resolve().parents[1] / 'lib'
TIMES = 10 * (np.arange(17) / 32) ** 2  # CONTROL_N_T_IDX
ACTION_T = .25  # LongActuatorDelay 0.2 s + DT_MDL


def planner_methods():
  tree = ast.parse((LIB / 'longitudinal_planner.py').read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LongitudinalPlanner')
  return {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}


def sets_bolt_attr(node):
  return isinstance(node, ast.Assign) and any(isinstance(t, ast.Attribute) and t.attr.startswith('bolt_')
                                              for t in node.targets)


def test_init_sets_up_only_on_the_bolt_camera_long():
  init = planner_methods()['__init__']
  body = [n for n in init.body if sets_bolt_attr(n)]
  assert len(body) == 3
  code = compile(ast.Module(body=body, type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec')
  for camera_long in (True, False):
    calls = []
    ns = {'self': SimpleNamespace(), 'CP': object(), 'BOLT_LOW_SPEED_BRAKE_DEFAULT': lsb.BOLT_LOW_SPEED_BRAKE_DEFAULT,
          'is_bolt_camera_long': lambda CP, c=camera_long, seen=calls: seen.append(CP) or c}
    exec(code, ns)
    assert ns['self'].bolt_camera_long is camera_long
    assert (ns['self'].bolt_low_speed_brake, ns['self'].bolt_low_speed_brake_count) == (2, 0)
    assert calls == [ns['CP']]


class Store:
  def __init__(self, value=None):
    self.value, self.reads = value, 0

  def get(self, key):
    assert key == lsb.BOLT_LOW_SPEED_BRAKE_PARAM
    self.reads += 1
    return self.value


@pytest.fixture
def planner_step():
  ns = {'np': np, 'DT_MDL': .05, 'BOLT_LOW_SPEED_BRAKE_EARLY': lsb.BOLT_LOW_SPEED_BRAKE_EARLY,
        'early_brake_target': lsb.early_brake_target, 'read_low_speed_brake_mode': lsb.read_low_speed_brake_mode}
  helper = ast.parse((LIB / 'drive_helpers.py').read_text(encoding='utf-8'))
  calc = next(n for n in helper.body if isinstance(n, ast.FunctionDef) and n.name == 'get_accel_from_plan')
  exec(compile(ast.Module(body=[calc], type_ignores=[]), str(LIB / 'drive_helpers.py'), 'exec'), ns)
  update = planner_methods()['update']

  def calls_plan(node):
    return isinstance(node, ast.Assign) and isinstance(node.value, ast.Call) and \
      getattr(node.value.func, 'id', None) == 'get_accel_from_plan'

  lo = next(i for i, n in enumerate(update.body) if calls_plan(n))
  hi = next(i for i, n in enumerate(update.body) if isinstance(n, ast.If) and
            isinstance(n.test, ast.Attribute) and n.test.attr == 'bolt_camera_long')
  assert hi == lo + 1  # applied right where the plan's target is computed, before the lead preview and e2e
  code = compile(ast.Module(body=update.body[lo:hi + 1], type_ignores=[]), str(LIB / 'longitudinal_planner.py'), 'exec')

  def step(state, accels, *, v, speeds=None):
    if speeds is None:  # a plan consistent with its accelerations
      speeds = v + np.concatenate([[0.], np.cumsum(np.diff(TIMES) * (np.array(accels[1:]) + np.array(accels[:-1])) / 2)])
    state.v_desired_trajectory, state.a_desired_trajectory = np.array(speeds), np.array(accels)
    ns.update(self=state, sm={'carState': SimpleNamespace(vEgo=v)}, action_t=ACTION_T, vEgoStopping=.05,
              CONTROL_N_T_IDX=TIMES)
    exec(code, ns)
    plain = ns['get_accel_from_plan'](state.v_desired_trajectory, state.a_desired_trajectory, TIMES, action_t=ACTION_T,
                                      vEgoStopping=.05)
    return (ns['output_a_target_base'], ns['output_should_stop_mpc'], ns['output_v_target_mpc']), plain

  return step


def planner(camera_long=True, value=None):
  return SimpleNamespace(bolt_camera_long=camera_long, bolt_low_speed_brake=lsb.BOLT_LOW_SPEED_BRAKE_DEFAULT,
                         bolt_low_speed_brake_count=0, params=Store(value))


BUILDING = [float(np.interp(t, [0., 1.5], [-.1, -.9])) for t in TIMES]  # braking that builds up


@pytest.mark.parametrize('value', [None, 1, 2])
def test_bolt_brakes_with_the_plan_ahead(planner_step, value):
  (a_target, should_stop, v_target), plain = planner_step(planner(value=value), BUILDING, v=5 / 3.6)
  assert a_target == pytest.approx(float(np.interp(ACTION_T + .6, TIMES, BUILDING)))
  assert a_target < plain[0]
  assert (should_stop, v_target) == plain[1:3]  # only the acceleration target moves


def test_off_or_other_cars_keep_the_plan(planner_step):
  out, plain = planner_step(planner(value=0), BUILDING, v=5 / 3.6)
  assert out == plain[:3]
  other = planner(camera_long=False, value=2)
  out, plain = planner_step(other, BUILDING, v=5 / 3.6)
  assert out == plain[:3] and other.params.reads == 0 and other.bolt_low_speed_brake_count == 0


def test_faster_or_accelerating_keeps_the_plan(planner_step):
  out, plain = planner_step(planner(), BUILDING, v=30 / 3.6)
  assert out == plain[:3]
  pulling_away = [.8] * 17
  out, plain = planner_step(planner(), pulling_away, v=5 / 3.6)
  assert out == plain[:3]


def test_a_stop_end_is_not_braked_harder(planner_step):
  """A plan stopping within the window (accel back to about 0 once stopped): the average of get_accel_from_plan over
  the longer time would brake harder than the plan ever does; the plan's own acceleration there does not."""
  accels = [-.8 if t < .6 else 0. for t in TIMES]
  speeds = [max(0., .48 - .8 * t) for t in TIMES]
  (a_target, should_stop, _), plain = planner_step(planner(), accels, v=.6, speeds=speeds)  # 2.2 km/h: EARLY is on
  assert a_target == plain[0] and should_stop == plain[1]


def test_setting_is_read_once_a_second(planner_step):
  state = planner(value=0)
  for _ in range(20):
    planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 1
  state.params.value = 2  # takes effect at the next read, within a second (20 planner steps)
  out, plain = planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 2 and out[0] < plain[0]
  state.params.value = b'garbage'  # unreadable: the default
  for _ in range(20):
    out, plain = planner_step(state, BUILDING, v=5 / 3.6)
  assert state.params.reads == 3 and out[0] < plain[0]
