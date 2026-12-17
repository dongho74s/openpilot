"""Traverse only (2026-12-18): from 55 km/h (fading in from 45) and from 1 m/s^2 of desired lateral accel (none below
0.5) the NN feed-forward's friction input takes the lateral-accel error through a 1 s low-pass, so a quick overshoot of the stuck-then-jumping wheel no longer flips it.
Checked on the feed-forward call's friction input (nn_input[2], the last torque_from_nn call of an update)."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_traverse_error_blend import make


def friction_inputs(name, v_kph, angles, active=None, desired=2.5, steer_ff=0):
  """Friction input of the feed-forward on each update (None when inactive); constant request, varying wheel angle."""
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
  v = v_kph / 3.6
  out = []
  for k, ang in enumerate(angles):
    on = True if active is None else active[k]
    calls.clear()
    CS = car.CarState.new_message(vEgo=v, steeringAngleDeg=ang)
    lc.update(on, CS, VM, params, False, desired / v ** 2, NS(angularVelocity=[], orientationNED=[]), False, model_data=model)
    out.append(calls[-1][2] if on else None)
  return lc, out


def both(monkeypatch, v_kph, angles, active=None, steer_ff=0, desired=2.5):
  lc, mine = friction_inputs("CHEVROLET_TRAVERSE", v_kph, angles, active, desired, steer_ff)
  with monkeypatch.context() as m:
    m.setattr(lt, "NNFF_FRICTION_ERROR_TAU_CARS", {})
    _, stock = friction_inputs("CHEVROLET_TRAVERSE", v_kph, angles, active, desired, steer_ff)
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


def test_restarts_after_inactive(monkeypatch):
  active = [True] * 8 + [False] + [True] * 7
  _, mine, stock = both(monkeypatch, 70, ANGLES, active)
  assert mine[8] is None and stock[8] is None
  assert mine[9] == pytest.approx(stock[9], abs=1e-12)        # starts from the current error again
  assert mine[10] != pytest.approx(stock[10], abs=1e-6) or stock[10] == pytest.approx(stock[9], abs=1e-9)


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
