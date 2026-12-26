"""Springbok NOO v8: the contract of its file, its route corrections, and the steering in a right turn."""
import ast
from dataclasses import replace
from pathlib import Path
import time
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common import jetson_models as choices
from openpilot.selfdrive.modeld.jetlink import contracts, model, noo_v8

SPEC = contracts.NAV_SPECS[noo_v8.SPRINGBOK_NOO]


def views(command=None, distance=.5, drawn=True):
  result = {'navigation': np.zeros((1, 47), np.float32), 'nav_map': np.zeros((1, 1, 256, 256), np.float32)}
  if command is not None:
    result['navigation'][0, [command, 46]] = 1, distance
  result['nav_map'][..., 100:, 128] = 255 * drawn
  return result


def test_the_file_is_offered_and_its_layout_is_the_only_one_accepted():
  row = choices.MODELS[SPEC.sha256]
  assert (row['name'], row['size'], row['nav'], row['server']) == ('Springbok NOO v8', 840876760, True, True) and 'export' not in row
  assert contracts.validate_model_spec(SPEC, orin_v3=True) is SPEC and SPEC.output_nelem == 22240
  ends = sorted((at.start, at.stop) for at in SPEC.output_slices.values())
  assert ends[0][0] == 0 and ends[-1][1] == 22240 and all(a[1] == b[0] for a, b in zip(ends, ends[1:], strict=False))
  for bad in (replace(SPEC, output_shapes={**SPEC.output_shapes, 'outputs': (1, 22241)}), replace(SPEC, checkpoint='other'),
              replace(SPEC, output_slices={k: v for k, v in SPEC.output_slices.items() if k != 'noo_curb'})):
    with pytest.raises(ValueError):
      contracts.validate_model_spec(bad, orin_v3=True)


def test_only_the_lateral_plan_and_the_curvature_action_are_corrected():
  raw = np.arange(22240, dtype=np.float32)
  before, after = raw.copy(), noo_v8.Navigation().correct(raw)
  changed = np.flatnonzero(before != after)
  assert sorted(changed) == sorted(noo_v8.LATERAL) and len(set(noo_v8.LATERAL)) == 166
  plan = after[SPEC.output_slices['plan']][:495].reshape(33, 15)
  for n, column in enumerate((1, 4, 7, 11, 14)):  # y, vy, ay, yaw, yaw rate
    np.testing.assert_array_equal(plan[:, column], np.arange(22040 + 33 * n, 22073 + 33 * n))
  np.testing.assert_array_equal(after[SPEC.output_slices['action']], [22205, *before[2063:2066]])


@pytest.mark.parametrize('bad', [np.nan, np.inf])
def test_a_correction_that_is_no_number_is_a_fault_of_the_model(bad):
  raw = np.zeros(22240, np.float32)
  raw[22100] = bad
  with pytest.raises(ValueError):
    noo_v8.Navigation().correct(raw)


NOW = noo_v8.Motion(7, 10**12, 8., .02, np.inf)


@pytest.mark.parametrize('motion', [NOW, None])
@pytest.mark.parametrize('command, distance, drawn, active', [
  (10, .5, True, 10), (15, 1., True, 15), (10, 1.01, True, None), (10, .5, False, None), (8, .5, True, None), (None, 0., True, None)])
def test_a_route_counts_near_its_turn_and_none_is_given_to_a_car_that_cannot_be_followed(command, distance, drawn, active, motion):
  nav, v = noo_v8.Navigation(), views(command, distance, drawn)
  before = {k: x.copy() for k, x in v.items()}
  nav.prepare(v, motion)
  assert nav.command == (active if motion else None) and nav.motion is motion
  assert nav.maneuver == ((command, pytest.approx(distance * 100, rel=1e-6)) if motion and command else None)  # as far away as the model is told
  for k, x in v.items():
    np.testing.assert_array_equal(x, before[k] if motion else 0)


# --- the guidance
def step(distance, modifier='right', kind='turn'):
  return NS(type=kind, modifier=modifier, distance=distance)


def given(navigation):
  return (int(np.argmax(navigation[:-1])), round(float(navigation[-1]) * 100, 1)) if navigation.any() else None


def test_nothing_farther_than_3_km_and_no_notification_is_given():
  def guide(*steps, traveled=0.):
    return given(noo_v8.Guidance().update(steps, traveled, 100., 8., 1, True))

  assert guide(step(3000.)) == (10, 3000.) and guide(step(3000.1)) is None and guide(step(3050.), traveled=60.) == (10, 2990.)
  assert guide(step(50., 'straight', 'notification')) is None
  assert guide(step(50., 'straight', 'notification'), step(400., 'left')) == (15, 400.)  # a tunnel on the way to a turn
  assert guide() is None and guide(step(0.)) is None  # it was not seen ahead
  with pytest.raises(ValueError):
    guide(step(np.nan))


def approach(kind='turn', modifier='right', v=8., frames=200, drawn=True, then=None, start=30.):
  """The instruction every second, in whole metres and 0 at last, and the car that comes up to it."""
  guidance, result = noo_v8.Guidance(), []
  for n in range(frames):
    said = max(0., float(np.floor(start - v * (n // 20))))
    steps = [step(said, modifier, kind), *([step(said + 50., 'left')] if then else [])]
    result.append(given(guidance.update(steps, v * .05 * (n % 20), 100. + n * .05, v, 1, drawn)))
  return result


def test_a_turn_stays_at_0_m_while_the_car_takes_it():
  """N16's guidance ends when the distance, carried on between two messages, falls below 0: up to a second before the turn."""
  right = approach()
  first = next(n for n, x in enumerate(right) if x == (10, 0.))
  last = max(n for n, x in enumerate(right) if x is not None)
  assert right[first - 1][1] < 1 and right[first:last + 1] == [(10, 0.)] * (last + 1 - first)
  assert (last - first) * .05 * 8. == pytest.approx(20., abs=.5)
  left = approach(modifier='left')
  assert (max(n for n, x in enumerate(left) if x is not None) - first) * .05 * 8. == pytest.approx(35., abs=.5)
  assert max(n for n, x in enumerate(approach(modifier='left', drawn=False)) if x is not None) == last
  assert max(n for n, x in enumerate(approach(v=3., start=10.)) if x is not None) * .05 == pytest.approx(10 / 3 + 4., abs=.2)
  assert (10, 0.) not in approach(v=17.)  # straight on
  assert (9, 0.) not in approach(modifier='slight right', then=True, start=31.)  # the next one is there already


def test_a_new_route_or_a_pause_forgets_the_turn():
  for change in ({'route': 2}, {'now': 103.}):
    guidance = noo_v8.Guidance()
    assert given(guidance.update([step(3.)], 0., 100., 8., 1, True)) == (10, 3.)
    assert given(guidance.update([step(0.)], 0., 100.05, 8., 1, True)) == (10, 0.)
    at = {'now': 100.1, 'route': 1, **change}
    assert not guidance.update([step(0.)], 0., at['now'], 8., at['route'], True).any()
# --- end


def moving(**change):
  now = time.monotonic()
  sm = {'carState': NS(vEgo=8., gearShifter='drive'), 'carControl': NS(currentCurvature=.02), 'liveCalibration': NS(calStatus='calibrated')}
  state = type('State', (dict,), {})(sm)
  state.valid, state.alive, state.recv_time = dict.fromkeys(sm, True), dict.fromkeys(sm, True), dict.fromkeys(sm, now)
  state.logMonoTime = dict.fromkeys(sm, int(now * 1e9))
  camera = NS(frame_id=7, timestamp_eof=int((noo_v8.camera_clock() - .02) * 1e9))
  for key, value in change.items():
    where, name = key.split('__')
    if where == 'camera':
      camera.timestamp_eof -= int(value * 1e9)
    elif where in ('valid', 'alive', 'recv_time', 'logMonoTime'):
      getattr(state, where)[name] = value
    else:
      setattr(sm[where], name, value)
  return noo_v8.motion(state, camera)


def test_a_standing_car_does_not_roll_back():
  """Its filtered speed swings around zero, to -0.07 m/s in the logs."""
  assert moving(carState__vEgo=-.00032).speed == moving(carState__vEgo=-.069).speed == 0


def test_motion_needs_fresh_messages_drive_and_calibration():
  now = moving()
  assert (now.frame, now.speed, now.curvature) == (7, 8., .02) and now.timestamp > 0
  assert .1 < now.until - time.monotonic() < .13  # as old as its oldest part
  for bad in ({'carState__gearShifter': 'reverse'}, {'carState__vEgo': -.11}, {'carState__vEgo': np.nan}, {'carControl__currentCurvature': np.nan},
              {'liveCalibration__calStatus': 'uncalibrated'}, {'valid__carControl': False}, {'alive__carState': False},
              {'valid__liveCalibration': False}, {'recv_time__carControl': 0.}, {'logMonoTime__carControl': 0}, {'camera__eof': .2}, {'camera__eof': -.1}):
    assert moving(**bad) is None, bad


def test_a_camera_time_is_compared_with_its_own_clock(monkeypatch):
  """CLOCK_BOOTTIME: it is ahead of monotonic() by the time that the device has slept."""
  clock = noo_v8.camera_clock
  monkeypatch.setattr(noo_v8, 'camera_clock', lambda: clock() + 1000.)
  assert moving() is not None and moving(camera__eof=.2) is None


# --- one right turn
def right_turn():
  """Frames as RightTurn.select takes them: 60 with the turn ahead, the turn itself, whose instruction ends in its middle, and the exit."""
  rng, k, v = np.random.default_rng(8), 0., 7.
  for n in range(330):
    want = .07 * np.sin(np.pi * np.clip((n - 60) / 90, 0, 1))
    k += .25 * (want - k)
    v += .02 * ((4.5 if 40 < n < 130 else 8.) - v)
    row = rng.normal(0, .05, 2066).astype(np.float32)
    row[[2062, 1563, 531, 533]] = want * max(2.5, v) ** 2, -2., 1., 1.
    row[[66, 132, 82, 148]] = -1.6, 1.8, -1.2, 2.2
    yield 100 + n, 10**12 + n * 50_000_000, v, k, row, 10 if n < 75 else None
# --- end


# from noo_readout.py of ssikssik/ssikssik-pilot a928fd0e
GOLDEN = {
  12: 0.0, 24: 0.0, 36: 0.0, 48: 0.0, 60: 0.0, 72: 0.019233622, 84: 0.048630311, 96: 0.068225495, 108: 0.075692899, 120: 0.068351186,
  132: 0.049602242, 144: 0.024450093, 156: 0.009397743, 168: 0.008935893, 180: 0.008487663, 192: 0.008160174, 204: 0.007919726, 216: 0.007740477,
  228: 0.007605254, 240: 0.007502322, 252: 0.00742343, 264: 0.007362646, 276: 0.007315622, 288: 0.00727913, 300: 0.007125268, 312: 0.004242123,
  324: 0.00137097,
}


def test_a_right_turn_is_steered_as_in_the_original():
  turn = noo_v8.RightTurn()
  asked = [turn.select(*frame) for frame in right_turn()]
  assert {n: asked[n] if asked[n] is None else round(asked[n], 9) for n in GOLDEN} == GOLDEN
  assert len(GOLDEN) == 27 and turn.travel > 70 and asked[0] is None  # the original steers by the first one as well


@pytest.mark.parametrize('gap', ['frame', 'time', 'motion', 'late'])
def test_a_gap_starts_the_turn_anew(gap):
  nav, frames = noo_v8.Navigation(), list(right_turn())
  nav.command = 10
  for *frame, row, _ in frames[:120]:
    nav.motion = noo_v8.Motion(*frame, np.inf)
    assert (nav.steer(row) is not None) == (frame[0] > 100)
  assert nav.turn.yaw > .5 and nav.turning
  (n, stamp, v, k), row = frames[120][:4], frames[120][4]
  nav.motion = None if gap == 'motion' else noo_v8.Motion(n + (gap == 'frame'), stamp + 50_000_000 * (gap == 'time'), v, k,
                                                         time.monotonic() - .01 if gap == 'late' else np.inf)
  assert nav.steer(row) is None and not nav.turning and nav.turn.yaw < .05
  for *frame, row, _ in frames[122:125]:
    nav.motion = noo_v8.Motion(*frame, np.inf)
    asked = nav.steer(row)
  assert asked is not None and nav.turning


def test_a_camera_without_even_50_ms_gets_no_steering_of_its_own():
  """Ioniq 5, tests/test_camera_sync.py: 23 and 77 ms in turn. Each frame would be the first of a turn."""
  nav, stamp = noo_v8.Navigation(), 10**12
  nav.command = 10
  for n, (*_, v, k, row, _) in enumerate(list(right_turn())[60:90]):
    stamp += 23_000_000 if n % 2 else 77_000_000
    nav.motion = noo_v8.Motion(n, stamp, v, k, np.inf)
    if n % 7 == 5:  # expired in between, which forgets the frame before as well
      nav.motion = noo_v8.Motion(n, stamp, v, k, 0.)
    assert nav.steer(row) is None


def test_other_models_have_none_of_this(monkeypatch):
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.parser, joining.spec = None, contracts.N16_SPEC
  monkeypatch.setattr(model, 'parse_outputs', lambda parser, spec, output: {'plan': output[0]})
  assert joining._parse(np.ones(3)) == {'plan': 1.}
  joining.nav_input_status = {'nav_input_reason': 'ready', 'nav_tbt_available': True, 'nav_map_available': True}
  joining.spec, joining.noo = SPEC, noo_v8.Navigation()
  frames = list(right_turn())
  joining.views = views(10)
  both = {'img': object(), 'big_img': object()}
  for *frame, row, _ in frames[:3]:
    joining.noo_motion = noo_v8.Motion(*frame, np.inf)
    joining._prepare_noo(both)
    joining.noo_motion = None  # that of the next frame
    output = np.zeros(22240, np.float32)
    output[22205] = row[2062]
    parsed = joining._parse(output)
    assert set(parsed) == {'plan', '_noo'}
  assert parsed['_noo'].take() is not None and joining.nav_input_status['nav_tbt_available']
  joining.noo_motion = noo_v8.Motion(*frames[3][:4], time.monotonic() - .001)  # it could still be followed when MapInput gave the route
  joining._prepare_noo(both)  # the car cannot be followed: no turn, and no route for the model
  assert joining._parse(output)['_noo'].take() is None and not joining.views['navigation'].any() and not joining.views['nav_map'].any()
  assert joining.nav_input_status == {'nav_input_reason': 'navigation_unavailable', 'nav_tbt_available': False, 'nav_map_available': False,
                                      'nav_input_not_yet_available': True}
  for flag in ('nav_tbt_available', 'nav_map_available'):  # also one that got half of it
    joining.nav_input_status = {'nav_input_reason': 'tbt_unavailable', flag: True}
    joining._prepare_noo(both)
    assert joining.nav_input_status[flag] is False
  for bufs in (both, dict.fromkeys(both, both['img'])):  # one camera for both, by which the original gives no route
    joining.views, joining.noo_motion = views(10), noo_v8.Motion(*frames[4][:4], np.inf)
    joining._prepare_noo(bufs)
    assert joining.views['navigation'].any() == joining.views['nav_map'].any() == (joining.noo.motion is not None) == (bufs is both)


def test_a_frame_that_came_too_late_steers_no_later_one():
  """Codex 2026-12-27: its curvature was not used, but it had begun a turn for the next frame."""
  nav = noo_v8.Navigation()
  nav.command = 10
  for *frame, row, _ in list(right_turn())[:70]:
    nav.motion = noo_v8.Motion(*frame, np.inf)
    steering = noo_v8.Steering(nav, nav.steer(row))
  assert steering.take() is not None and nav.turn.last is not None and nav.turn.phase
  nav.motion = replace(nav.motion, until=0.)
  assert steering.take() is None and nav.turn.last is None and not nav.turn.phase


def test_an_instruction_that_got_too_old_is_not_sent():
  """Codex 2026-12-27: it was looked at 1 ms before its time was over, and sent after it."""
  for until, sent in ((np.inf, True), (time.monotonic() + 60, True), (time.monotonic() - .001, False)):
    nav, inputs = noo_v8.Navigation(), views(10)
    nav.until = until
    assert nav.prepare(inputs, noo_v8.Motion(1, 1, 5., 0., np.inf)) == (sent, sent) == (inputs['navigation'].any(), inputs['nav_map'].any())
    assert (nav.command == 10) == sent and nav.motion is not None  # the car is followed all the same


def test_a_map_that_got_too_old_is_not_sent():
  """Codex 2026-12-27: ssikssik's sends the guidance alone then, and no turn is followed without the map."""
  nav, inputs = noo_v8.Navigation(), views(10)
  nav.map_until = time.monotonic() - .001
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.noo, joining.views, joining.noo_motion = nav, inputs, noo_v8.Motion(1, 1, 5., 0., np.inf)
  joining.nav_input_status = {'nav_input_reason': 'ready', 'nav_tbt_available': True, 'nav_map_available': True, 'nav_input_not_yet_available': False}
  joining._prepare_noo({'img': object(), 'big_img': object()})
  assert inputs['navigation'].any() and not inputs['nav_map'].any() and nav.command is None
  assert joining.nav_input_status == {'nav_input_reason': 'map_not_yet_available', 'nav_tbt_available': True, 'nav_map_available': False,
                                      'nav_input_not_yet_available': False}


def test_a_turn_after_a_notice_is_counted_from_its_own_first_frame():
  """Codex 2026-12-27: ssikssik's begins anew after a notification, and here the frame before counted too."""
  guidance, turn = noo_v8.Guidance(), [NS(type='turn', modifier='right', distance=1.)]
  assert not guidance.update([NS(type='notification', modifier='', distance=50.)], 0., 10., 3., 1, True).any()
  assert guidance.update(turn, 1.1, 10.05, 3., 1, True)[10] == 1 and guidance.there[1] == 0.


def test_a_missing_camera_frame_leaves_nothing_to_follow(monkeypatch):
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.phase_enabled, joining.next_status, joining.orin_v3, joining.noo = False, np.inf, False, noo_v8.Navigation()
  monkeypatch.setattr(model, 'may_join', lambda *args: False)
  monkeypatch.setattr(model, 'fresh_vehicle', lambda *args: False)
  monkeypatch.setattr(noo_v8, 'motion', lambda sm, camera: camera.frame_id)
  sm = type('State', (dict,), {})({k: NS() for k in ('carState', 'selfdriveState', 'carControl')})
  sm.valid = sm.alive = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, 0.)
  seen = []
  for frame in (5, 6, 7, 9, 10, 10, 11):
    joining.update(sm, NS(frame_id=frame, timestamp_sof=0))
    seen.append(joining.noo_motion)
  assert seen == [None, 6, 7, None, 10, None, 11]


@pytest.mark.parametrize('noo,asked', [
  (None, .1), ((None, np.inf), .1 / 6.25), ((.05, np.inf), .05), ((.05, 0.), .1 / 6.25)])
def test_modeld_steers_by_it_while_it_is_fresh(noo, asked):
  """At 1 m/s, with an action of 0.1 m/s^2. These lines of modeld.main, which cannot run here."""
  source = (Path(model.__file__).parents[1] / 'modeld.py').read_text()
  main = next(n for n in ast.parse(source).body if isinstance(n, ast.FunctionDef) and n.name == 'main')
  first = next(n for n in ast.walk(main) if isinstance(n, ast.Assign) and ast.unparse(n).startswith("noo = model_output.pop('_noo', None)"))
  block = next(body for n in ast.walk(main) for body in [getattr(n, 'body', [])] if isinstance(body, list) and first in body)
  lines = block[block.index(first):][:5]
  assert ast.unparse(lines[-1]) == 'prev_action = action'
  if noo is not None:
    noo = noo_v8.Steering(NS(motion=NS(until=noo[1]), turn=noo_v8.RightTurn()), noo[0])
  written = []
  names = dict.fromkeys(('prev_action', 'lat_action_t', 'long_action_t', 'lat_smooth_seconds_dynamic', 'vEgoStopping'))
  names['parallax'] = NS(write=lambda *args: written.append(args))
  names |= {'time': time, 'v_ego': 1., 'model_output': {'action': .1} if noo is None else {'action': .1, '_noo': noo},
            'get_action_from_model': lambda output, *args: NS(desiredCurvature=output['action'] / max(args[-1], args[3]) ** 2)}
  exec(compile(ast.Module(lines, []), 'modeld', 'exec'), names)
  assert names['prev_action'].desiredCurvature == pytest.approx(asked) and '_noo' not in names['model_output']
  assert written == [(names['action'], None if noo is None else noo.noo)]
