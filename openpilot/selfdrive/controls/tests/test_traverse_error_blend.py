"""Traverse only (2026-12-18): NNFF's high-lateral-acceleration error blend is halved at every speed, against the small
wind-unwind of the wheel in fast hands-off ramp curves. Every other car keeps its blend (the Trailblazer its low-speed cut)."""
import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import latcontrol_torque as lt
from openpilot.selfdrive.controls.tests.test_trailblazer_low_speed_blend import run_once, stock_blend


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


@pytest.mark.parametrize("v_kph, angle", [(40, -20.0), (60, -22.0), (80, -14.0)])
def test_traverse_error_mixes_half_of_the_error_response(monkeypatch, v_kph, angle):
  v = v_kph / 3.6
  lc, err_half = run_once("CHEVROLET_TRAVERSE", v, 2.5, angle)
  assert lc.error_blend_scale == 0.5 and not lc.low_speed_error_blend
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {})
  _, err_stock = run_once("CHEVROLET_TRAVERSE", v, 2.5, angle)            # blend 1 -> the error-input response
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {"CHEVROLET_TRAVERSE": 0.0})
  _, err_pure = run_once("CHEVROLET_TRAVERSE", v, 2.5, angle)             # blend 0 -> setpoint/measurement difference
  assert abs(err_stock) > abs(err_pure) > 0.0                              # the scenario really uses the blend
  assert err_half == pytest.approx(0.5 * err_pure + 0.5 * err_stock, rel=1e-6, abs=1e-9)


def test_traverse_unchanged_below_1_mps2(monkeypatch):
  v = 70 / 3.6
  _, err = run_once("CHEVROLET_TRAVERSE", v, 0.8, -1.0)
  monkeypatch.setattr(lt, "NNFF_ERROR_BLEND_SCALE_CARS", {})
  _, err_stock = run_once("CHEVROLET_TRAVERSE", v, 0.8, -1.0)
  assert err == pytest.approx(err_stock, abs=1e-12)


@pytest.mark.parametrize("name", ["CHEVROLET_TRAILBLAZER", "CHEVROLET_BOLT_EUV", "CHEVROLET_VOLT"])
def test_other_cars_keep_scale_1(name):
  try:
    lc, _ = run_once(name, 60 / 3.6, 2.5, -8.0)
  except KeyError:
    pytest.skip(f"{name} not in this build")
  assert lc.error_blend_scale == 1.0
