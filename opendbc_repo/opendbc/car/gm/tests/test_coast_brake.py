"""TraverseCoastBrake (user request 2026-12-04): weak pid braking requests on the Traverse SDGM openpilot-long setup get
no friction brake, only the 0x2CB brake side's engine braking; a request at least COAST_BRAKE_RAMP below the speed's
threshold gets exactly the brake it got before. Real DBC, packer and CarController; no device I/O."""
import numpy as np
import pytest

from opendbc.car.gm import gas_brake_hysteresis as gbh
from opendbc.car.gm.values import CAR, CarControllerParams, GMSafetyFlags
from opendbc.car.gm.tests.test_display_speed import MemoryParams, build_cp, runtime  # noqa: F401
from opendbc.car.gm.tests.test_bolt_acc_pedal import bolt_cp
from opendbc.car.gm.tests.test_gas_brake_hysteresis import Drive, controller

OFF = dict(StopCreepBrake=0)
ON = dict(StopCreepBrake=0, TraverseCoastBrake=1)


def traverse_params(runtime):
  return CarControllerParams(build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))


def brakes(pairs):
  return [b for _, b in pairs]


def lookup(p, request):
  return np.interp(request, p.BRAKE_LOOKUP_BP, p.BRAKE_LOOKUP_V)


def test_the_table_is_the_normal_lookup_at_low_speed_and_for_an_unreadable_speed(runtime):
  p = traverse_params(runtime)
  for v in (0., 1., 3., 4., float("nan")):
    for request in np.linspace(p.ACCEL_MIN, 0.3, 87):
      assert p.coast_brake(v, request) == lookup(p, request)  # NaN speed: Codex review 2026-12-04 (round() raised)


@pytest.mark.parametrize("v", [5., 8., 12., 15., 20., 25., 30., 40.])
def test_the_table_only_changes_requests_weaker_than_threshold_minus_ramp(runtime, v):
  p = traverse_params(runtime)
  threshold = float(np.interp(v, p.COAST_BRAKE_THRESHOLD_BP, p.COAST_BRAKE_THRESHOLD_V))
  requests = np.linspace(p.ACCEL_MIN, 0.3, 431)
  new = np.array([p.coast_brake(v, r) for r in requests])
  old = lookup(p, requests)
  strong = requests <= threshold - p.COAST_BRAKE_RAMP
  assert np.array_equal(new[strong], old[strong])  # the very same values from threshold - ramp down
  assert np.all(new[requests >= threshold] == 0.)  # no friction brake above the threshold
  assert np.all(new <= old + 1e-9) and np.all(np.diff(new) <= 1e-9)  # never more brake, still monotonic
  assert p.coast_brake(v, threshold - p.COAST_BRAKE_RAMP / 2) == pytest.approx(lookup(p, threshold - p.COAST_BRAKE_RAMP) / 2)


def test_strong_requests_round_exactly_as_the_normal_lookup(runtime):
  """Codex review 2026-12-04: a table re-derived through the ramp's join point turned 62.5 into 62.50000000000005, so
  0x315 went 62 -> 63 (and 38 -> 37) at these float32 inputs."""
  p = traverse_params(runtime)
  for v, request in ((15.0067606, -0.625), (15.0275621, -0.375)):
    v, request = float(np.float32(v)), float(np.float32(request))
    assert int(round(p.coast_brake(v, request))) == int(round(lookup(p, request)))
  rng = np.random.default_rng(4)
  for v, request in zip(rng.uniform(4., 40., 20000), rng.uniform(-4., -0.4, 20000)):
    assert p.coast_brake(v, request) == lookup(p, request)


def test_the_thresholds_stay_inside_what_engine_braking_gave_in_the_logs(runtime):
  """Traverse rlogs 11-30..12-03: MAX_ACC_REGEN with no friction brake decelerated by about -0.22..-0.34 m/s^2 from
  43 km/h up (flat-equivalent, 0x34C). The table stays at or above -0.3 and is 0 at or below 4 m/s."""
  p = traverse_params(runtime)
  assert max(p.COAST_BRAKE_THRESHOLD_V) == 0. and min(p.COAST_BRAKE_THRESHOLD_V) >= -0.3
  assert np.interp(4., p.COAST_BRAKE_THRESHOLD_BP, p.COAST_BRAKE_THRESHOLD_V) == 0.
  assert all(a >= b for a, b in zip(p.COAST_BRAKE_THRESHOLD_V, p.COAST_BRAKE_THRESHOLD_V[1:]))


def test_only_the_traverse_sdgm_openpilot_long_setup_supports_it(runtime, monkeypatch):
  assert controller(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **ON).coast_brake_supported
  no_sdgm = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  no_sdgm.safetyConfigs[0].safetyParam &= ~GMSafetyFlags.HW_SDGM.value
  others = [no_sdgm, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, False), build_cp(runtime, CAR.CHEVROLET_TRAILBLAZER, True),
            build_cp(runtime, CAR.CHEVROLET_EQUINOX, True), build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True),
            bolt_cp(runtime, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False)]
  for cp in others:
    d = Drive(runtime, monkeypatch, cp, **ON)
    d.run(-0.5, 0.2)
    assert not d.c.coast_brake_supported and not d.c.coast_brake, cp.carFingerprint


def test_other_cars_send_the_same_with_the_setting_on(runtime, monkeypatch):
  for cp in (build_cp(runtime, CAR.CHEVROLET_TRAILBLAZER, True), build_cp(runtime, CAR.CHEVROLET_EQUINOX, True)):
    runs = []
    for params in (OFF, ON):
      d = Drive(runtime, monkeypatch, cp, **params)
      runs.append(d.run(-0.6, 1.0, v=20.) + d.run(-0.15, 1.0, v=20.) + d.run(0.2, 0.5, v=20.))
    assert runs[0] == runs[1]


def test_off_by_default_and_unreadable_values_keep_it_off(runtime, monkeypatch):
  cp = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  for params in (OFF, dict(OFF, TraverseCoastBrake=0), dict(OFF, TraverseCoastBrake="x"), dict(OFF, TraverseCoastBrake=2)):
    d = Drive(runtime, monkeypatch, cp, **params)
    d.run(-0.6, 1.0, v=20.)
    assert not d.c.coast_brake
    assert set(d.run(-0.15, 1.0, v=20.)[1:]) == {(-540, 15)}  # as before: the friction brake follows the request


def test_weak_requests_on_the_brake_side_coast_on_engine_braking(runtime, monkeypatch):
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **ON)
  d.run(-0.6, 1.0, v=20.)  # brake side, threshold at 20 m/s is -0.2
  assert d.c.coast_brake
  assert set(d.run(-0.15, 1.0, v=20.)[1:]) == {(-540, 0)}  # engine braking only (was (-540, 15))
  assert set(d.run(-0.25, 1.0, v=20.)[1:]) == {(-540, 15)}  # half way down the ramp (was 25)
  assert set(d.run(-0.3, 1.0, v=20.)[1:]) == {(-540, 30)}  # threshold - ramp: as before
  assert set(d.run(-0.05, 1.0, v=20.)[1:]) == {(-540, 0)}
  assert all(g > 0 and b == 0 for g, b in d.run(0.3, 0.5, v=20.)[1:])  # the gas side is untouched


def test_strong_requests_get_the_same_commands_as_before(runtime, monkeypatch):
  """Any request at or below threshold - ramp, including the fade-in after a gas phase, is sent exactly as before."""
  cp = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  plan = [(0.3, 1.0, 25.), (-0.5, 1.0, 25.), (-1.2, 0.5, 25.), (0.4, 1.0, 20.), (-0.35, 1.0, 12.), (-2.5, 0.3, 30.),
          (0.2, 1.5, 30.), (-0.4, 1.0, 30.), (-0.8, 1.0, 8.)]
  runs = []
  for params in (OFF, ON):
    d = Drive(runtime, monkeypatch, cp, **params)
    runs.append([d.run(a, s, v=v) for a, s, v in plan])
  assert runs[0] == runs[1]


def test_low_speed_and_stopping_are_unchanged(runtime, monkeypatch):
  cp = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  runs = []
  for params in (OFF, ON):
    d = Drive(runtime, monkeypatch, cp, **params)
    runs.append(d.run(-0.6, 0.5, v=3.) + d.run(-0.15, 1.0, v=3.) + d.run(-0.15, 0.5, state="stopping", v=8.) +
                d.run(-0.15, 0.5, v=8., soft_hold=1) + d.run(-0.3, 0.5, state="stopping", v=1.) +
                d.run(-0.5, 0.5, state="stopping", v=0.))
  assert runs[0] == runs[1]


def test_the_brake_side_still_fades_in_from_the_coast(runtime, monkeypatch):
  """From the gas side a -0.35 request at 12 m/s (threshold -0.12) fades the brake side in as before, to the lookup."""
  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **ON)
  d.run(0.3, 1.0, v=12.)
  fade = d.run(-0.35, 1.0, v=12.)
  assert all(b1 <= b2 for b1, b2 in zip(brakes(fade), brakes(fade)[1:]))
  assert set(fade[gbh.BLEND_FRAMES:]) == {(-540, 35)}


def test_turning_it_on_or_off_applies_within_half_a_second(runtime, monkeypatch):
  shared = dict(ON)

  class LiveParams(MemoryParams):
    def __init__(self, *args):
      super().__init__(*args)
      self.values.update(shared)

  d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True))
  monkeypatch.setattr(runtime.controller, "Params", LiveParams)  # every 0.5 s read now sees `shared`
  d.run(-0.6, 1.0, v=20.)
  assert set(d.run(-0.15, 0.6, v=20.)[1:]) == {(-540, 0)}
  shared["TraverseCoastBrake"] = 0
  assert d.run(-0.15, 0.6, v=20.)[-1] == (-540, 15)


def test_an_unreadable_speed_sends_the_normal_brake(runtime, monkeypatch):
  """Codex review 2026-12-04: vEgo NaN made the table NaN and round() raised, so update() sent nothing."""
  runs = []
  for params in (OFF, ON):
    d = Drive(runtime, monkeypatch, build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), **params)
    d.run(-0.6, 1.0, v=20.)
    runs.append(d.run(-0.35, 0.5, v=float("nan")))
  assert runs[0] == runs[1] and runs[1][-1] == (-540, 35)


def test_after_a_coast_the_brake_fade_in_may_start_lower_then_matches(runtime, monkeypatch):
  """Codex review 2026-12-04 (kept by design): with LongPitch on an 8 m/s uphill the gas side sends a weak brake that
  the coast table removes, and the hysteresis fades the next brake side in from the brake actually sent. Only that
  fade-in (BLEND_FRAMES commands) can be lower, by a few counts; then the commands are the same."""
  cp = build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True)
  runs = []
  for params in (OFF, ON):
    d = Drive(runtime, monkeypatch, cp, LongPitch=True, **params)
    seq = []
    for accel in (0.3, -0.213, -0.52):
      seq.append(d.run(accel, 1.0, v=8., pitch=0.04))
    runs.append(seq)
  off, on = runs
  assert off[0] == on[0]
  assert all(g_off == g_on for (g_off, _), (g_on, _) in zip(off[2], on[2]))  # 0x2CB is the same throughout
  fade = gbh.BLEND_FRAMES
  assert off[2][fade:] == on[2][fade:]
  diffs = [b_off - b_on for (_, b_off), (_, b_on) in zip(off[2][:fade], on[2][:fade])]
  assert all(0 <= x <= 5 for x in diffs) and any(x > 0 for x in diffs)
