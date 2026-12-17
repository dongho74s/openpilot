"""CurveDipGuard (curve_dip_guard.py, user request 2026-12-17 after the 12/16 18:27 ramp wobble). Curvature + = right."""
import math
from types import SimpleNamespace as NS

import numpy as np
import pytest

import openpilot.selfdrive.controls.lib.curve_dip_guard as G
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.modeld.constants import ModelConstants

V = 12.0                        # m/s, the 12/16 ramp speed
K = 0.8 / V ** 2                # a steady right curve at 0.8 m/s^2
STEP = G.UNWIND_JERK * DT_CTRL / V ** 2


def settle(guard, k=K, far=K, seconds=1.2):
  """the car has been turning at k for a while; returns the desired curvature"""
  for _ in range(round(seconds / DT_CTRL)):
    assert guard.update(k, k, V, far, True) == k
  return k


def test_passes_through_when_off_slow_or_without_plan():
  for enabled, v, far in ((False, V, K), (True, 4.0, K), (True, V, math.nan)):
    g = G.CurveDipGuard()
    settle(g)
    assert g.update(K * 0.3, K, v, far, enabled) == K * 0.3
    assert not g.active


def test_needs_a_sustained_curve():
  g = G.CurveDipGuard()
  settle(g, seconds=G.CURVE_SECONDS - 0.1)
  assert g.update(K * 0.3, K, V, K, True) == K * 0.3
  # a straight road or a gentle bend never counts as a curve
  g = G.CurveDipGuard()
  small = 0.4 / V ** 2
  settle(g, k=small, far=small, seconds=3.0)
  assert g.update(0.0, small, V, small, True) == 0.0


def test_holds_a_fast_drop_while_the_plan_still_curves_then_lets_go():
  g = G.CurveDipGuard()
  des = settle(g)
  held = 0
  for _ in range(round(1.0 / DT_CTRL)):
    out = g.update(K * 0.3, des, V, K, True)   # the filtered request keeps asking for 30 % of the curve
    if g.active:
      held += 1
      assert out == pytest.approx(des - STEP)  # falls at UNWIND_JERK, never below the request's side of the car
    else:
      assert out == K * 0.3
    des = out
  assert held == round(G.HOLD_MAX / DT_CTRL)
  # spent for this drop: no new hold until the request stops falling
  assert g.update(K * 0.2, des, V, K, True) == K * 0.2


def test_new_hold_only_after_the_request_rose_again():
  g = G.CurveDipGuard()
  des = settle(g)
  for _ in range(round((G.HOLD_MAX + 0.1) / DT_CTRL)):
    des = g.update(K * 0.3, des, V, K, True)
  assert not g.active
  des = K * 0.3
  assert g.update(K, des, V, K, True) == K        # rising: passes, resets the hold
  des = settle(g, seconds=G.CURVE_SECONDS + 0.1)
  g.update(K * 0.3, des, V, K, True)
  assert g.active


def test_real_curve_end_is_not_held():
  # at a real end the plan 1.5-2.5 s ahead already curves much less (12/16 18:31:19: 2 /km ahead at 18 /km)
  g = G.CurveDipGuard()
  des = settle(g)
  assert g.update(K * 0.3, des, V, K * (G.FAR_RATIO - 0.05), True) == K * 0.3
  assert g.update(K * 0.3, des, V, -K, True) == K * 0.3      # plan turning the other way (S-curve)


def test_never_adds_turning_and_slow_drops_pass():
  g = G.CurveDipGuard()
  des = settle(g)
  slow = des - STEP * 0.5
  assert g.update(slow, des, V, K, True) == slow
  # the output always lies between the request and the last desired curvature
  rng = np.random.default_rng(0)
  g = G.CurveDipGuard()
  des = settle(g)
  for _ in range(2000):
    new = des + rng.normal(0, 3e-4)
    out = g.update(new, des, V, K * rng.uniform(0.5, 1.5), True)
    assert min(new, des) - 1e-12 <= out <= max(new, des) + 1e-12
    des = out


def test_left_curves_mirror_right_ones():
  g = G.CurveDipGuard()
  des = settle(g, k=-K, far=-K)
  out = g.update(-K * 0.3, des, V, -K, True)
  assert g.active and out == pytest.approx(des + STEP)


def test_plan_far_curvature_reads_yaw_rate_over_speed():
  T = ModelConstants.T_IDXS
  md = NS(velocity=NS(x=[10.0] * len(T)), orientationRate=NS(z=[0.05 if t >= 1.4 else 0.0 for t in T]))
  assert G.plan_far_curvature(md, T) == pytest.approx(0.005)
  assert math.isnan(G.plan_far_curvature(NS(velocity=NS(x=[]), orientationRate=NS(z=[])), T))
  assert math.isnan(G.plan_far_curvature(NS(), T))
