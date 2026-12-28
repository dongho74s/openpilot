"""LanelessCenterGain (laneless_center.py). Signs as carrot logs them: model y + right, curvature + right."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import laneless_center as lc

X = np.linspace(0.0, 100.0, 33)


def line(y, slope=0.0):
  return NS(x=list(X), y=list(y + slope * X))


def model(plan=0.0, left=-1.6, right=1.6, probs=(0.9, 0.9), stds=(0.1, 0.1), right_slope=0.0):
  return NS(position=line(plan), laneLines=[line(-5.0), line(left), line(right, right_slope), line(5.0)],
            laneLineProbs=[0.5, *probs, 0.5], laneLineStds=[0.5, *stds, 0.5])


def run(md, v=25.0, gain=0.2, seconds=4.0, c=None, start=100.0, **kwargs):
  c = c or lc.LanelessCenter()
  out = [c.update(md, v, gain, kwargs.get("paused", False), start + i * 0.01, usable=kwargs.get("usable", True))
         for i in range(int(seconds * 100))]
  return c, np.array(out)


@pytest.mark.parametrize("plan,sign", [(-0.4, 1), (0.4, -1)])
def test_pulls_the_plan_to_the_centre(plan, sign):
  _, out = run(model(plan))
  assert out[-1] == pytest.approx(sign * 2 * 0.2 * (0.4 - lc.DEADZONE) / 25.0 ** 2, rel=0.02)
  assert np.abs(np.diff(out)).max() * 25.0 ** 2 <= lc.SLEW * 0.01 + 1e-9


def test_off_by_default_and_centred_is_zero():
  assert not run(model(0.4), gain=0.0)[1].any()
  assert not run(model(0.03))[1].any()


@pytest.mark.parametrize("v", [9.0, 14.0, 25.0, 36.0, 50.0])
def test_never_above_the_limit(v):
  assert np.abs(run(model(0.75), v=v, gain=0.3)[1]).max() * v * v <= lc.MAX_LAT_ACCEL + 1e-9


@pytest.mark.parametrize("md", [
  model(0.4, probs=(0.9, 0.5)), model(0.4, stds=(0.1, 0.4)), model(0.4, left=-1.2, right=1.2), model(0.4, right=3.0),
  model(0.4, right_slope=0.03), model(1.2), model(math.nan), NS(), NS(laneLines=[], laneLineProbs=[], laneLineStds=[]),
])
def test_unsure_lane_or_an_intended_offset_is_left_alone(md):
  assert not run(md)[1].any()


def test_low_speed_is_left_alone():
  assert not run(model(0.4), v=29.0 / 3.6)[1].any()


@pytest.mark.parametrize("stop", [{"paused": True}, {"usable": False}])
def test_stops_at_once(stop):
  c, out = run(model(0.4))
  assert out[-1] != 0.0
  assert not run(model(0.4), c=c, start=104.0, seconds=0.1, **stop)[1].any()


def test_holds_off_after_a_lane_change_then_eases_in():
  c, _ = run(model(0.4), seconds=0.1, paused=True)
  _, out = run(model(0.4), c=c, start=100.1, seconds=4.0)
  assert not out[:195].any() and out[-1] != 0.0


def test_fading_lines_ease_out():
  c, before = run(model(0.4))
  _, out = run(model(0.4, probs=(0.1, 0.1)), c=c, start=104.0, seconds=3.0)
  assert 0 < abs(out[0]) <= abs(before[-1]) and out[-1] == 0.0
  assert np.abs(np.diff(out)).max() * 25.0 ** 2 <= lc.SLEW * 0.01 + 1e-9


def test_clamp_has_priority():
  assert lc.combine(0.0, 0.001) == 0.001
  assert lc.combine(0.002, 0.001) == 0.002
  assert lc.combine(-0.001, -0.002) == -0.002
  assert lc.combine(0.002, -0.001) == 0.002


@pytest.mark.parametrize("value,gain", [(0, 0.0), (20, 0.2), (30, 0.3), (31, 0.0), (-1, 0.0), (None, 0.0), (True, 0.0)])
def test_setting(value, gain):
  assert lc.read_gain(NS(get=lambda *_a, **_k: value)) == gain


def test_unregistered_setting_is_off():
  def get(*_a, **_k):
    raise KeyError
  assert lc.read_gain(NS(get=get)) == 0.0
