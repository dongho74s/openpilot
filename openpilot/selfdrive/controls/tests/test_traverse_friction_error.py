"""Traverse only (2026-12-18): from 55 km/h (fading in from 45) and from 1 m/s^2 of desired lateral accel (none below
0.5) the NN feed-forward's friction input takes the lateral-accel error through a 1 s low-pass, so a quick overshoot of the stuck-then-jumping wheel no longer flips it.
Checked on the feed-forward call's friction input (nn_input[2], the last torque_from_nn call of an update)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make


def friction_inputs(name, v_kph, angles, active=None, desired=2.5, steer_ff=0, model_ok=None):
  """Friction input of the feed-forward on each update (None when inactive or off the NNFF path); constant request,
  varying wheel angle; model_ok[k] False sends a too-short model plan (the non-NNFF path) on that update."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  lc, CP, CI = make(name, True, steer_ff)
  if not CI.use_nnff:
    pytest.skip(f"no NNFF model for {name} in this build")
  calls = []
  orig = lc.torque_from_nn
  lc.torque_from_nn = lambda x: calls.append(list(x)) or orig(x)
  VM = VehicleModel(CP.as_reader())
  params = log.LiveParametersData.new_message()
  model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[desired] * 33))
  short = NS(orientation=NS(x=[0.0] * 3, y=[0.0] * 3), acceleration=NS(y=[desired] * 3))
  v = v_kph / 3.6
  out = []
  for k, ang in enumerate(angles):
    on = True if active is None else active[k]
    ok = True if model_ok is None else model_ok[k]
    calls.clear()
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang)
    lc.update(on, CS, VM, params, False, desired / v ** 2, NS(angularVelocity=[], orientationNED=[]), False,
              model_data=model if ok else short)
    out.append(calls[-1][2] if on and ok else None)
  return lc, out


def both(monkeypatch, v_kph, angles, active=None, steer_ff=0, desired=2.5, model_ok=None):
  lc, mine = friction_inputs("CHEVROLET_TRAVERSE", v_kph, angles, active, desired, steer_ff, model_ok)
  with monkeypatch.context() as m:
    m.setattr(lt, "NNFF_FRICTION_ERROR_TAU_CARS", {})
    _, stock = friction_inputs("CHEVROLET_TRAVERSE", v_kph, angles, active, desired, steer_ff, model_ok)
  return lc, mine, stock


ANGLES = [-22.0] * 3 + [-30.0] * 5 + [-16.0] * 5 + [-22.0] * 3   # the wheel jumps in and out of the curve


def test_only_the_traverse_low_passes():
  assert lt.NNFF_FRICTION_ERROR_TAU_CARS == {"CHEVROLET_TRAVERSE": 1.0}
  assert lt.NNFF_FRICTION_LP_ACCEL_BP == [0.5, 1.0]


def expected(stock, v_kph, desired):
  v32 = float(np.float32(v_kph / 3.6))   # CarState.vEgo is float32; the controller rebuilds the accel from curvature
  share = float(np.interp(v32, lt.NNFF_HIGH_SPEED_BP, [0.0, 1.0])) * \
          float(np.interp(abs(desired / (v_kph / 3.6) ** 2 * v32 ** 2), [0.5, 1.0], [0.0, 1.0]))
  lp, out = None, []
  for e in stock:
    lp = e if lp is None else lp + (e - lp) * DT_CTRL / (1.0 + DT_CTRL)
    out.append((1 - share) * e + share * lp)
  return out


SMALL = [-3.0] * 3 + [-4.5] * 5 + [-1.5] * 5 + [-3.0] * 3   # the same jumps in a gentle bend


@pytest.mark.parametrize("desired", [0.0, 0.3, -0.45, 0.5])
def test_stock_on_straights_and_gentle_bends(monkeypatch, desired):
  _, mine, stock = both(monkeypatch, 80, SMALL, desired=desired)
  assert len(set(round(s, 6) for s in stock)) > 1
  assert mine == pytest.approx(stock, abs=1e-12)


@pytest.mark.parametrize("desired", [0.75, -0.75, 1.0, -1.5])
def test_fades_in_from_half_to_one_mps2(monkeypatch, desired):
  angles = [-a for a in SMALL] if desired < 0 else SMALL
  _, mine, stock = both(monkeypatch, 80, angles, desired=desired)
  assert mine == pytest.approx(expected(stock, 80, desired), rel=1e-9, abs=1e-12)
  assert max(abs(m - s) for m, s in zip(mine, stock)) > 0.02


@pytest.mark.parametrize("steer_ff", [0, 2])
@pytest.mark.parametrize("v_kph", [30, 44.9, 45])
def test_stock_up_to_45_kph(monkeypatch, steer_ff, v_kph):
  _, mine, stock = both(monkeypatch, v_kph, ANGLES, steer_ff=steer_ff)
  assert len(set(round(s, 6) for s in stock)) > 1     # the error does move
  assert mine == pytest.approx(stock, abs=1e-12)


@pytest.mark.parametrize("steer_ff", [0, 2])
@pytest.mark.parametrize("v_kph", [50, 55, 60, 80])
def test_low_passed_from_55_kph(monkeypatch, steer_ff, v_kph):
  lc, mine, stock = both(monkeypatch, v_kph, ANGLES, steer_ff=steer_ff)
  assert lc.friction_error_tau == 1.0
  # stock friction input is the error itself (factor 1.0, no look-ahead jerk on this flat plan); vEgo is float32
  assert mine == pytest.approx(expected(stock, v_kph, 2.5), rel=1e-9, abs=1e-12)
  assert max(abs(m - s) for m, s in zip(mine, stock)) > 0.05   # the jump really is held back


RESTART = [-22.0] * 3 + [-30.0] * 5 + [-16.0] + [-22.0, -30.0, -16.0, -30.0, -16.0, -22.0, -30.0]


def check_restart(mine, stock, k):
  """At update k the low-pass starts again from the error then, and it is in use again from k+1."""
  assert mine[k - 1] is None and stock[k - 1] is None
  assert mine[k] == pytest.approx(stock[k], abs=1e-12)
  assert expected(stock[k:], 70, 2.5) == pytest.approx(mine[k:], rel=1e-9, abs=1e-12)
  assert abs(mine[k + 1] - stock[k + 1]) > 0.05


def test_restarts_after_inactive(monkeypatch):
  active = [True] * 8 + [False] + [True] * 7
  _, mine, stock = both(monkeypatch, 70, RESTART, active)
  check_restart(mine, stock, 9)


def test_restarts_after_leaving_the_nnff_path(monkeypatch):
  model_ok = [True] * 8 + [False] + [True] * 7
  _, mine, stock = both(monkeypatch, 70, RESTART, model_ok=model_ok)
  check_restart(mine, stock, 9)


def test_recovers_from_a_nan_frame(monkeypatch):
  angles = list(RESTART)
  angles[8] = float("nan")
  _, mine, stock = both(monkeypatch, 70, angles)
  assert all(np.isfinite(m) for k, m in enumerate(mine) if k != 8)
  assert mine[9] == pytest.approx(stock[9], abs=1e-12)            # restarts from the first good error
  assert expected(stock[9:], 70, 2.5) == pytest.approx(mine[9:], rel=1e-9, abs=1e-12)


@pytest.mark.parametrize("nnff, steer_ff, tau", [(True, 0, 1.0), (False, 0, 0.0), (True, 1, 1.0), (False, 2, 1.0),
                                                 (True, 3, 0.0), (False, 3, 0.0)])
def test_tau_follows_whether_nnff_runs(nnff, steer_ff, tau):
  lc, _, CI = make("CHEVROLET_TRAVERSE", nnff, steer_ff)
  assert CI.use_nnff == (tau > 0)
  assert lc.friction_error_tau == tau


@pytest.mark.parametrize("name", ["CHEVROLET_TRAILBLAZER", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT"])
def test_other_cars_unchanged(name):
  from opendbc.car.car_helpers import interfaces
  if name not in interfaces:
    pytest.skip(f"{name} not in this build")
  lc, _, _ = make(name, True)
  assert lc.friction_error_tau == 0.0
