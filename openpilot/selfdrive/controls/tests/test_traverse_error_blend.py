"""Traverse only (2026-12-18): NNFF's high-lateral-acceleration error blend is halved at every speed, against the small
wind-unwind of the wheel in fast hands-off ramp curves. Every other car keeps its blend (the Trailblazer its low-speed cut).
Each check is one update of a fresh controller: an integrator built up in a curve carries over into gentler ones."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_trailblazer_low_speed_blend import stock_blend


def make(name, nnff=True, steer_ff=0):
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from opendbc.car.car_helpers import interfaces
  CarInterface = interfaces[name]
  # Own prefix even if the repo conftest is not loaded (e.g. an overlay run on the device), so /data/params is never written
  with OpenpilotPrefix():
    Params().put_bool("NNFF", nnff)
    Params().put_int("ChevroletSteerFF", steer_ff)
    CP = CarInterface.get_non_essential_params(name)
    CI = CarInterface(CP)
    lc = lt.LatControlTorque(CP.as_reader(), CI)
  return lc, CP, CI


def run_once(name, v_ego, desired_lat_accel, steer_angle_deg, steer_ff=0):
  """One update in a steady curve; desired_lat_accel > 0 is a right curve (the angle then negative)."""
  from openpilot.cereal import car, log
  from opendbc.car.vehicle_model import VehicleModel
  lc, CP, CI = make(name, True, steer_ff)
  if not CI.use_nnff:
    pytest.skip(f"no NNFF model for {name} in this build")
  VM = VehicleModel(CP.as_reader())
  params = log.LiveParametersData.new_message()
  CS = car.CarState.new_message(vEgo=v_ego, steeringAngleDeg=steer_angle_deg)
  model = NS(orientation=NS(x=[0.0] * 33, y=[0.0] * 33), acceleration=NS(y=[desired_lat_accel] * 33))
  _, _, pid_log = lc.update(True, CS, VM, params, False, desired_lat_accel / v_ego ** 2,
                            NS(angularVelocity=[], orientationNED=[]), False, model_data=model)
  return lc, pid_log.error


def three_ways(monkeypatch, v, lat, angle, steer_ff):
  """(this commit, stock blend, no blend) errors for the Traverse on the same input."""
  lc, err_half = run_once("CHEVROLET_TRAVERSE", v, lat, angle, steer_ff)
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {})
  _, err_stock = run_once("CHEVROLET_TRAVERSE", v, lat, angle, steer_ff)
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {"CHEVROLET_TRAVERSE": 0.0})
  _, err_pure = run_once("CHEVROLET_TRAVERSE", v, lat, angle, steer_ff)
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {"CHEVROLET_TRAVERSE": 0.5})
  return lc, err_half, err_stock, err_pure


def test_only_the_traverse_is_scaled():
  assert lt.NNFF_ERROR_BLEND_SCALE_CARS == {"CHEVROLET_TRAVERSE": 0.5}


@pytest.mark.parametrize("v_kph", [0, 30, 55, 65, 80, 110])
@pytest.mark.parametrize("lat_accel", [-3.0, -1.5, -0.5, 0.0, 0.9, 1.0, 1.5, 2.0, 2.8])
def test_car_scale_multiplies_the_blend_at_every_speed(v_kph, lat_accel):
  v = v_kph / 3.6
  assert lt.get_error_blend_factor(lat_accel, v, False) == pytest.approx(stock_blend(lat_accel), abs=1e-12)
  assert lt.get_error_blend_factor(lat_accel, v, False, 0.5) == pytest.approx(0.5 * stock_blend(lat_accel), abs=1e-12)
  # the Trailblazer's low-speed cut is untouched by the default car scale
  assert lt.get_error_blend_factor(lat_accel, v, True) == pytest.approx(
    stock_blend(lat_accel) * float(np.interp(v, lt.LOW_SPEED_ERROR_BLEND_BP, lt.LOW_SPEED_ERROR_BLEND_V)), abs=1e-12)


def test_half_scale_never_raises_the_blend():
  for v in np.linspace(0, 40, 41):
    for a in np.linspace(-4, 4, 81):
      assert 0.0 <= lt.get_error_blend_factor(a, v, False, 0.5) <= stock_blend(a) + 1e-12


# steer_ff 2 = the Volt NNFF model the Traverse drives with (ChevroletSteerFF), 0 = the NNFF toggle's Trailblazer model
@pytest.mark.parametrize("steer_ff", [0, 2])
@pytest.mark.parametrize("v_kph, lat, angle", [(40, 2.5, -20.0), (60, 2.5, -22.0), (80, 2.5, -14.0), (60, 1.5, -12.0),
                                                (60, -2.5, 22.0), (80, -2.5, 14.0)])
def test_traverse_error_mixes_half_of_the_error_response(monkeypatch, steer_ff, v_kph, lat, angle):
  lc, err_half, err_stock, err_pure = three_ways(monkeypatch, v_kph / 3.6, lat, angle, steer_ff)
  assert lc.error_blend_scale == 0.5 and not lc.low_speed_error_blend
  if abs(err_stock - err_pure) < 1e-6:
    pytest.skip("the blend does not mix on this input")                   # not a failure of the scale
  assert abs(err_stock) > abs(err_pure) > 0.0
  # halving the blend weight b gives e + b/2 (t - e) = (e + stock) / 2 at any b, partial (1-2 m/s^2) or full
  assert err_half == pytest.approx(0.5 * err_pure + 0.5 * err_stock, rel=1e-6, abs=1e-9)


@pytest.mark.parametrize("steer_ff", [0, 2])
def test_the_main_cases_really_mix(monkeypatch, steer_ff):
  for v_kph, lat, angle in ((60, 2.5, -22.0), (80, 2.5, -14.0), (60, -2.5, 22.0), (60, 1.5, -12.0)):
    _, _, err_stock, err_pure = three_ways(monkeypatch, v_kph / 3.6, lat, angle, steer_ff)
    assert abs(err_stock) > abs(err_pure) > 0.0, (v_kph, lat, angle)


def test_traverse_unchanged_below_1_mps2(monkeypatch):
  v = 70 / 3.6
  _, err = run_once("CHEVROLET_TRAVERSE", v, 0.8, -1.0)
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {})
  _, err_stock = run_once("CHEVROLET_TRAVERSE", v, 0.8, -1.0)
  assert err == pytest.approx(err_stock, abs=1e-12)


@pytest.mark.parametrize("nnff, steer_ff, scale", [(True, 0, 0.5), (False, 0, 1.0), (True, 1, 0.5), (False, 1, 0.5),
                                                   (True, 2, 0.5), (False, 2, 0.5), (True, 3, 1.0), (False, 3, 1.0)])
def test_scale_follows_whether_nnff_runs(nnff, steer_ff, scale):
  lc, _, CI = make("CHEVROLET_TRAVERSE", nnff, steer_ff)
  assert CI.use_nnff == (scale == 0.5)
  assert lc.error_blend_scale == scale


@pytest.mark.parametrize("name", ["CHEVROLET_TRAILBLAZER", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT"])
def test_other_cars_keep_scale_1(name):
  from opendbc.car.car_helpers import interfaces
  if name not in interfaces:
    pytest.skip(f"{name} not in this build")
  lc, _, _ = make(name, True)
  assert lc.error_blend_scale == 1.0
