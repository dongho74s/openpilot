"""BoltLowSpeedBrake (user request 2026-12-04, "fix both"): on the Bolt's camera long, brake earlier at low speed through
the planner (EARLY) and keep a small friction brake under a low-speed deceleration request (PREFILL). The pure functions,
then the real CarController (DBC, packer, CarController; no device I/O). The planner hook is in
openpilot/selfdrive/controls/tests/test_bolt_low_speed_brake_planner.py."""
import math

import numpy as np
import pytest

from opendbc.car.gm import bolt_low_speed_brake as lsb
from opendbc.car.gm.values import CAR, DBC
from opendbc.car.gm.tests.test_display_speed import MemoryParams, build_cp, runtime  # noqa: F401
from opendbc.car.gm.tests.test_bolt_acc_pedal import bolt_cp, memory_params
from opendbc.car.gm.tests.test_gas_brake_hysteresis import Drive

KPH = 1 / 3.6


# ---------------------------------------------------------------------------------------------------------------------
# Pure functions


@pytest.mark.parametrize("value,mode", [(None, 2), (0, 0), (1, 1), (2, 2), ("0", 0), ("1", 1), (b"2", 2), (5, 2), (-3, 0),
                                        (1.7, 1), ("x", 2), (b"", 2), (float("nan"), 2), (float("inf"), 2), ([1], 2)])
def test_mode_reads_any_value_safely(value, mode):
  assert lsb.low_speed_brake_mode(value) == mode


def test_read_never_raises_and_unreadable_keeps_the_default():
  class Raising:
    def get(self, key):
      raise RuntimeError(key)

  class Stored:
    def __init__(self, value):
      self.value = value

    def get(self, key):
      assert key == lsb.BOLT_LOW_SPEED_BRAKE_PARAM
      return self.value

  assert lsb.read_low_speed_brake_mode(Raising()) == lsb.BOLT_LOW_SPEED_BRAKE_DEFAULT == 2
  assert lsb.read_low_speed_brake_mode(Stored(None)) == 2
  assert lsb.read_low_speed_brake_mode(Stored(True)) == 2  # a bool is not a mode
  assert lsb.read_low_speed_brake_mode(Stored(0)) == 0
  assert lsb.read_low_speed_brake_mode(Stored(1)) == 1


@pytest.mark.parametrize("kph,extra", [(0., 0.), (1.9, 0.), (2.1, 0.6), (5., 0.6), (8., 0.6), (11.5, 0.45), (15., 0.3),
                                       (20., 0.15), (25., 0.), (60., 0.)])
def test_extra_time_by_speed(kph, extra):
  assert lsb.early_brake_extra_time(kph * KPH) == pytest.approx(extra, abs=1e-9)


@pytest.mark.parametrize("v", [float("nan"), float("inf"), -1.0])
def test_extra_time_is_none_for_bad_speeds(v):
  assert lsb.early_brake_extra_time(v) == 0.


T_IDXS = [10 * (i / 32) ** 2 for i in range(17)]  # CONTROL_N_T_IDX
ACTION_T = 0.25  # LongActuatorDelay 0.2 s + DT_MDL


def plan(fn):
  return [fn(t) for t in T_IDXS]


def speeds_of(accels, v0):
  """A plan's speeds consistent with its accelerations (trapezoids on the grid), never below 0."""
  a = np.array(accels)
  v = v0 + np.concatenate([[0.], np.cumsum(np.diff(T_IDXS) * (a[1:] + a[:-1]) / 2)])
  return list(np.maximum(v, 0.))


BUILDING = plan(lambda t: float(np.interp(t, [0., 1.5], [-0.1, -0.9])))  # braking that builds up


def early(a_target, v, accels=BUILDING, speeds=None, v_plan=None):
  speeds = speeds_of(accels, v if v_plan is None else v_plan) if speeds is None else speeds
  return lsb.early_brake_target(a_target, speeds, accels, T_IDXS, ACTION_T, v)


def test_early_takes_the_plans_stronger_braking_ahead():
  a_target = -0.2
  got = early(a_target, 5 * KPH)
  assert got == pytest.approx(float(np.interp(ACTION_T + 0.6, T_IDXS, BUILDING)))
  assert got < a_target
  # less look-ahead at 15 km/h, none from 25 km/h
  assert early(a_target, 15 * KPH) == pytest.approx(float(np.interp(ACTION_T + 0.3, T_IDXS, BUILDING)))
  assert early(a_target, 25 * KPH) == a_target
  # below 2 km/h the stopping state owns the stop
  assert early(a_target, 1.5 * KPH) == a_target


def test_early_fades_out_as_the_plan_nears_its_stop():
  """By the plan's own speed at the look-ahead time: none at 0.5 m/s, all from 1.0 m/s (Codex review R1)."""
  accels = plan(lambda t: -0.5)
  a_ahead = -0.5
  for v_plan, share in ((2.0, 1.), (1.0 + 0.85 * 0.5, 1.), (0.75 + 0.85 * 0.5, 0.5), (0.5 + 0.85 * 0.5, 0.),
                        (0.3 + 0.85 * 0.5, 0.)):
    got = early(-0.2, 5 * KPH, accels, v_plan=v_plan)
    assert got == pytest.approx(-0.2 + share * (a_ahead + 0.2), abs=1e-6), v_plan


def test_early_does_not_brake_the_end_of_a_stop_harder():
  """Codex review R1: a stop ending at 0.84 s, between the grid points around it, still interpolates a strong
  deceleration at 0.85 s; the plan's speed there (about 0) keeps the target."""
  stop_t = 0.84
  accels = plan(lambda t: -0.7 if t < stop_t else 0.)
  speeds = plan(lambda t: max(0., 0.7 * (stop_t - t)))
  assert float(np.interp(ACTION_T + 0.6, T_IDXS, accels)) < -0.3  # the interpolation that misled the first version
  assert early(-0.3, 4 * KPH, accels, speeds=speeds) == -0.3


def test_early_never_turns_a_start_or_a_pull_away_into_braking():
  accels = plan(lambda t: -1.0)
  for a_target in (0.01, 0.3, 1.0):
    assert early(a_target, 5 * KPH, accels, v_plan=3.) == a_target


def test_early_ignores_bad_inputs():
  accels = plan(lambda t: -1.0)
  speeds = speeds_of(accels, 3.)
  assert lsb.early_brake_target(-0.2, speeds, accels[:-1], T_IDXS, ACTION_T, 5 * KPH) == -0.2  # length mismatch
  assert lsb.early_brake_target(-0.2, speeds[:-1], accels, T_IDXS, ACTION_T, 5 * KPH) == -0.2
  assert math.isnan(lsb.early_brake_target(float("nan"), speeds, accels, T_IDXS, ACTION_T, 5 * KPH))
  nan_plan = plan(lambda t: float("nan"))
  assert lsb.early_brake_target(-0.2, speeds, nan_plan, T_IDXS, ACTION_T, 5 * KPH) == -0.2
  assert lsb.early_brake_target(-0.2, nan_plan, accels, T_IDXS, ACTION_T, 5 * KPH) == -0.2
  assert lsb.early_brake_target(-0.2, speeds, accels, T_IDXS, ACTION_T, float("nan")) == -0.2


@pytest.mark.parametrize("kph,ask,counts", [
  (5., -0.5, 20), (10., -0.25, 20), (10., -0.15, 10), (10., -0.05, 0), (10., -0.04, 0), (10., 0.3, 0),
  (12.5, -0.5, 10), (15., -0.5, 0), (40., -1.0, 0), (0., -0.5, 0), (-1., -0.5, 0)])
def test_prefill_by_speed_and_request(kph, ask, counts):
  assert lsb.brake_prefill(kph * KPH, ask) == counts


def test_prefill_ignores_bad_inputs():
  assert lsb.brake_prefill(float("nan"), -0.5) == 0
  assert lsb.brake_prefill(1.0, float("nan")) == 0
  assert lsb.brake_prefill(1.0, float("-inf")) == 0


def test_prefill_stays_small():
  assert lsb.PREFILL_MAX_BRAKE == 20  # about -0.2 m/s^2 through BRAKE_LOOKUP
  assert max(lsb.brake_prefill(v, a) for v in np.linspace(0.1, 6., 40) for a in np.linspace(-4., 1., 40)) == 20


def test_setting_is_registered_with_default_2():
  from pathlib import Path
  import json
  root = Path(__file__).resolve().parents[5]
  keys = (root / "openpilot/common/params_keys.h").read_text()
  assert '{"BoltLowSpeedBrake", {PERSISTENT, INT, "2"}},' in keys
  catalog = json.loads((root / "openpilot/selfdrive/carrot_settings.json").read_text(encoding="utf-8"))
  entry = next(p for p in catalog["params"] if p["name"] == "BoltLowSpeedBrake")
  assert (entry["min"], entry["max"], entry["default"], entry["control"]) == (0, 2, 2, "select")
  assert all(len(entry["options"][locale]) == 3 for locale in ("ko", "en", "zh"))
  assert "gm" not in entry["hidden_brands"]


# ---------------------------------------------------------------------------------------------------------------------
# Through the real CarController


def bolt_camera_long_cps(runtime):
  """Mode 1 with the pedal, and the Bolt EUV without one on openpilot long."""
  return {"mode1": bolt_cp(runtime, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False),
          "euv": build_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True)}


def drive(runtime, monkeypatch, cp, mode, steps):
  """[(accel, seconds, kwargs)] -> the (gas, brake) pairs of each step."""
  d = Drive(runtime, monkeypatch, cp, BoltLowSpeedBrake=mode)
  return [d.run(accel, seconds, **kwargs) for accel, seconds, kwargs in steps]


CAR_KEYS = ["mode1", "euv"]


@pytest.mark.parametrize("key", CAR_KEYS)
def test_prefill_brakes_lightly_where_the_hysteresis_coasts(runtime, monkeypatch, key):
  cp = bolt_camera_long_cps(runtime)[key]
  steps = [(0.3, 1.0, {"v": 1.5}), (-0.15, 0.6, {"v": 1.5})]  # 5.4 km/h, on gas, then a light decel request
  off = drive(runtime, monkeypatch, cp, 0, steps)
  on = drive(runtime, monkeypatch, cp, 2, steps)
  assert off[0] == on[0]  # on gas: nothing
  assert {b for _, b in off[1]} == {0}  # the hysteresis coasts on its gas side
  assert {b for _, b in on[1]} == {10}  # half the share at -0.15: 10 counts
  assert [g for g, _ in on[1]] == [g for g, _ in off[1]]  # 0x2CB unchanged (zero gas: coasting)


@pytest.mark.parametrize("key", CAR_KEYS)
def test_prefill_lifts_the_start_of_the_brake_fade(runtime, monkeypatch, key):
  cp = bolt_camera_long_cps(runtime)[key]
  steps = [(0.3, 1.0, {"v": 2.0}), (-0.35, 1.0, {"v": 2.0})]  # 7.2 km/h
  off = drive(runtime, monkeypatch, cp, 0, steps)[1]
  on = drive(runtime, monkeypatch, cp, 2, steps)[1]
  off_b, on_b = [b for _, b in off], [b for _, b in on]
  assert on_b[0] >= 20 > off_b[0]  # the fade starts from the prefill instead of near 0
  assert all(b_on >= b_off for b_on, b_off in zip(on_b, off_b, strict=True))
  assert all(b2 >= b1 for b1, b2 in zip(on_b, on_b[1:], strict=False))  # still only rising
  assert on_b[-1] == off_b[-1]  # same end value: only the start is lifted
  assert [g for g, _ in on] == [g for g, _ in off]


@pytest.mark.parametrize("key", CAR_KEYS)
@pytest.mark.parametrize("case", ["fast", "gas", "stopping", "standstill", "mode1_setting"])
def test_prefill_leaves_everything_else(runtime, monkeypatch, key, case):
  cp = bolt_camera_long_cps(runtime)[key]
  mode, steps = 2, None
  if case == "fast":  # from 15 km/h
    steps = [(0.3, 1.0, {"v": 15 * KPH}), (-0.15, 0.6, {"v": 15 * KPH}), (-0.35, 0.6, {"v": 20 * KPH})]
  elif case == "gas":
    steps = [(0.3, 1.0, {"v": 1.5}), (0.05, 0.6, {"v": 1.5}), (-0.04, 0.6, {"v": 1.5})]
  elif case == "stopping":
    steps = [(-0.4, 1.0, {"v": 0.6, "state": "stopping"}), (-0.4, 1.0, {"v": 0.3, "state": "stopping"})]
  elif case == "standstill":
    steps = [(-0.3, 1.0, {"v": 0.0, "standstill": True})]
  elif case == "mode1_setting":  # BoltLowSpeedBrake 1 is the planner's only
    mode, steps = 1, [(0.3, 1.0, {"v": 1.5}), (-0.15, 0.6, {"v": 1.5}), (-0.35, 1.0, {"v": 2.0})]
  assert drive(runtime, monkeypatch, cp, mode, steps) == drive(runtime, monkeypatch, cp, 0, steps), case


def test_other_cars_never_prefill(runtime, monkeypatch):
  steps = [(0.3, 1.0, {"v": 1.5}), (-0.15, 0.6, {"v": 1.5}), (-0.35, 1.0, {"v": 2.0})]
  cps = [build_cp(runtime, CAR.CHEVROLET_TRAVERSE, True), build_cp(runtime, CAR.CHEVROLET_EQUINOX, True)]
  monkeypatch.setattr(runtime.interface, "Params", memory_params(BoltPedalLongMode=2))
  cps.append(bolt_cp(runtime, CAR.CHEVROLET_BOLT_ACC_PEDAL, True, False))  # StarPilot mode: pedal long
  monkeypatch.undo()
  cps.append(bolt_cp(runtime, CAR.CHEVROLET_BOLT_EUV, True, False))  # the Bolt EUV with a pedal: pedal long
  for cp in cps:
    assert not runtime.controller.CarController(DBC[cp.carFingerprint], cp).bolt_camera_long, cp.carFingerprint
    assert drive(runtime, monkeypatch, cp, 2, steps) == drive(runtime, monkeypatch, cp, 0, steps), cp.carFingerprint


def test_the_setting_applies_while_driving(runtime, monkeypatch):
  """Read with the other Params every 50 frames (0.5 s); an unreadable value keeps the default."""
  store = {"BoltLowSpeedBrake": 0}

  class Shared(MemoryParams):
    def __init__(self, *args):
      super().__init__(*args)
      self.values.update(store)

  cp = bolt_camera_long_cps(runtime)["mode1"]
  d = Drive(runtime, monkeypatch, cp)
  monkeypatch.setattr(runtime.controller, "Params", Shared)
  d.run(0.3, 1.0, v=1.5)
  assert {b for _, b in d.run(-0.15, 0.6, v=1.5)} == {0}
  store["BoltLowSpeedBrake"] = 2
  later = [b for _, b in d.run(-0.15, 0.6, v=1.5)]
  assert later[-1] == 10 and set(later) <= {0, 10}
  store["BoltLowSpeedBrake"] = b"garbage"
  assert {b for _, b in d.run(-0.15, 0.6, v=1.5)[-5:]} == {10}  # unreadable: the default (2)
