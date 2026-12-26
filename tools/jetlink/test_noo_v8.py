"""Springbok NOO v8: the contract of its file, its route corrections, and the steering in a right turn."""
from dataclasses import replace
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


@pytest.mark.parametrize('command, distance, drawn, active, given', [
  (10, .5, True, 10, True), (15, 1., True, 15, True), (10, 1.01, True, None, True), (10, .5, False, None, True), (8, .5, True, None, True),
  (None, 0., True, None, True), (10, 30., True, None, True), (10, 30.1, True, None, False)])
def test_a_route_counts_near_its_turn_and_none_is_given_beyond_3_km(command, distance, drawn, active, given):
  nav, v = noo_v8.Navigation(), views(command, distance, drawn)
  before = {k: x.copy() for k, x in v.items()}
  nav.prepare(v)
  assert nav.command == active
  for k, x in v.items():
    np.testing.assert_array_equal(x, before[k] if given else 0)


def moving(**change):
  now = time.monotonic()
  sm = {'carState': NS(vEgo=8., gearShifter='drive'), 'carControl': NS(currentCurvature=.02), 'liveCalibration': NS(calStatus='calibrated')}
  state = type('State', (dict,), {})(sm)
  state.valid, state.alive, state.recv_time = dict.fromkeys(sm, True), dict.fromkeys(sm, True), dict.fromkeys(sm, now)
  camera = NS(frame_id=7, timestamp_eof=int((now - .02) * 1e9))
  for key, value in change.items():
    where, name = key.split('__')
    if where == 'camera':
      camera.timestamp_eof -= int(value * 1e9)
    elif where in ('valid', 'alive', 'recv_time'):
      getattr(state, where)[name] = value
    else:
      setattr(sm[where], name, value)
  return noo_v8.motion(state, camera)


def test_motion_needs_fresh_messages_drive_and_calibration():
  frame, stamp, v, k = moving()
  assert (frame, v, k) == (7, 8., .02) and stamp > 0
  for bad in ({'carState__gearShifter': 'reverse'}, {'carState__vEgo': -.1}, {'carState__vEgo': np.nan}, {'carControl__currentCurvature': np.nan},
              {'liveCalibration__calStatus': 'uncalibrated'}, {'valid__carControl': False}, {'alive__carState': False},
              {'valid__liveCalibration': False}, {'recv_time__carControl': 0.}, {'camera__eof': .2}):
    assert moving(**bad) is None, bad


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
  0: 0.0, 12: 0.0, 24: 0.0, 36: 0.0, 48: 0.0, 60: 0.0, 72: 0.019233622, 84: 0.048630311, 96: 0.068225495, 108: 0.075692899, 120: 0.068351186,
  132: 0.049602242, 144: 0.024450093, 156: 0.009397743, 168: 0.008935893, 180: 0.008487663, 192: 0.008160174, 204: 0.007919726, 216: 0.007740477,
  228: 0.007605254, 240: 0.007502322, 252: 0.00742343, 264: 0.007362646, 276: 0.007315622, 288: 0.00727913, 300: 0.007125268, 312: 0.004242123,
  324: 0.00137097,
}


def test_a_right_turn_is_steered_as_in_the_original():
  turn = noo_v8.RightTurn()
  asked = [turn.select(*frame) for frame in right_turn()]
  assert {n: asked[n] if asked[n] is None else round(asked[n], 9) for n in GOLDEN} == GOLDEN
  assert len(GOLDEN) == 28 and turn.travel > 70


@pytest.mark.parametrize('gap', ['frame', 'time', 'motion'])
def test_a_gap_starts_the_turn_anew(gap):
  nav, frames = noo_v8.Navigation(), list(right_turn())
  nav.command = 10
  for *frame, row, _ in frames[:120]:
    assert nav.steer(frame, row) is not None
  assert nav.turn.yaw > .5 and nav.turning
  (n, stamp, v, k), row = frames[120][:4], frames[120][4]
  if gap == 'motion':
    assert nav.steer(None, row) is None and not nav.turning
  else:
    nav.steer((n + (gap == 'frame'), stamp + 50_000_000 * (gap == 'time'), v, k), row)
  assert nav.turn.yaw < .05


def test_other_models_have_none_of_this(monkeypatch):
  joining = model.JoiningModel.__new__(model.JoiningModel)
  joining.parser, joining.spec = None, contracts.N16_SPEC
  monkeypatch.setattr(model, 'parse_outputs', lambda parser, spec, output: {'plan': output[0]})
  assert joining._parse(np.ones(3), False) == {'plan': 1.}
  joining.spec, joining.noo = SPEC, noo_v8.Navigation()
  joining.noo.command = 10
  frames = list(right_turn())
  for *frame, row, _ in frames[:3]:
    joining.noo_motion = frame
    output = np.zeros(22240, np.float32)
    output[22205] = row[2062]
    parsed = joining._parse(output, False)
    assert set(parsed) == {'plan', '_noo_curvature'}
  assert set(joining._parse(output, True)) == {'plan'}  # a camera frame is missing: the turn cannot be followed
