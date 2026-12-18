import math

import pytest

import openpilot.selfdrive.controls.lib.gm_curve_hold as H
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.stock_lane_markings import STOCK_LANE_MAX_AGE_NS
from openpilot.selfdrive.controls.lib.gm_curve_hold import CameraCurve, GmCurveHold, camera_curve, camera_floor, \
                                                           model_lane_prob

V = 12.0                      # m/s
K_CURVE = 0.009               # 1/m: about 1.3 m/s^2 at V
LOW_PROB = 0.5
CAM = CameraCurve(left=K_CURVE, right=K_CURVE)


def step(hold, new, desired=K_CURVE, cam=CAM, prob=LOW_PROB, model=None, clamp=0.0, demand=0.0, v=V, enabled=True,
         dt=DT_CTRL):
  # model: the model's part of the request new was filtered from (same as new unless a test says otherwise); the time
  # advances by dt per call, as carState messages do
  hold.test_t = getattr(hold, "test_t", 100.0) + dt
  return hold.update(new, new if model is None else model, clamp, demand, desired, v, cam, prob, hold.test_t,
                     enabled=enabled)


def settle(hold, k=K_CURVE, cam=None, prob=LOW_PROB, seconds=1.2):
  cam = cam or CameraCurve(left=k, right=k)
  for _ in range(round(seconds / DT_CTRL)):
    assert step(hold, k, k, cam, prob) == k


@pytest.mark.parametrize("sign", [1, -1])
def test_holds_a_drop_while_the_camera_still_sees_the_curve(sign):
  hold = GmCurveHold()
  cam = CameraCurve(left=sign * K_CURVE, right=sign * K_CURVE)
  settle(hold, sign * K_CURVE, cam)
  out = step(hold, sign * 0.002, sign * K_CURVE, cam)
  assert hold.active
  assert out == pytest.approx(sign * H.FLOOR_RATIO * K_CURVE)


def test_never_adds_turning_beyond_what_it_had():
  hold = GmCurveHold()
  # the camera sees a much tighter curve than the car is turning: the floor is capped at the last output
  cam = CameraCurve(left=3 * K_CURVE, right=3 * K_CURVE)
  settle(hold, K_CURVE, cam)
  assert step(hold, 0.002, K_CURVE, cam) == pytest.approx(K_CURVE)
  # an increase is never touched
  assert step(hold, 0.02, K_CURVE, cam) == 0.02


def test_follows_the_model_when_the_camera_eases_too():
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.003, cam=CameraCurve(left=0.002, right=0.002)) == 0.003
  assert not hold.active


@pytest.mark.parametrize("cam", [
  CameraCurve(),                                        # no valid line
  CameraCurve(left=-K_CURVE, right=-K_CURVE),           # camera sees the other way
  CameraCurve(left=K_CURVE, right=0.0),                 # one line straight: the lines disagree (a split)
  CameraCurve(left=K_CURVE, right=2.0 * K_CURVE),       # lines disagree
])
def test_no_hold_without_a_consistent_camera_curve(cam):
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.002, cam=cam) == 0.002
  assert not hold.active


def test_one_valid_line_is_enough():
  assert camera_floor(CameraCurve(left=K_CURVE), 1) == pytest.approx(H.FLOOR_RATIO * K_CURVE)
  assert camera_floor(CameraCurve(right=K_CURVE), 1) == pytest.approx(H.FLOOR_RATIO * K_CURVE)
  assert camera_floor(CameraCurve(left=K_CURVE, right=1.1 * K_CURVE), 1) == pytest.approx(H.FLOOR_RATIO * K_CURVE)


def test_needs_a_steady_curve_first():
  hold = GmCurveHold()
  settle(hold, seconds=H.CURVE_SECONDS - 0.2)
  assert step(hold, 0.002) == 0.002


@pytest.mark.parametrize("prob", [math.nan, H.MAX_LANE_PROB])
def test_no_hold_while_the_model_sees_its_lines_or_unknown(prob):
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.002, prob=prob) == 0.002


@pytest.mark.parametrize("model,clamp", [
  (-0.003, 0.0), (0.0, 0.0),        # S-bend or straight: the model asks for the other way
  (-0.0005, 0.0011),                # ... even while a same-way clamp still keeps the sum this way
  (0.0005, -0.0011),                # the sum turns the other way
])
def test_a_request_turning_the_other_way_is_followed_at_once(model, clamp):
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.002, model=model, clamp=clamp) == 0.002
  assert not hold.active


def test_the_clamp_keeps_priority_but_a_same_way_push_still_holds():
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.002, clamp=-0.0002) == 0.002          # the clamp pushes against the curve: no hold
  assert step(hold, 0.002, clamp=+0.0002, demand=-0.0001) == 0.002   # its latest frame already asks the other way
  assert not hold.active
  assert step(hold, 0.002, clamp=+0.0002, demand=+0.0002) == pytest.approx(H.FLOOR_RATIO * K_CURVE)   # same way


def test_no_floor_no_change_even_for_an_opposite_filtered_request():
  hold = GmCurveHold()
  settle(hold, cam=CameraCurve())                           # the camera vouches for nothing
  assert step(hold, -0.0001, cam=CameraCurve(), model=0.001) == -0.0001
  assert not hold.active


def test_hold_ends_after_hold_max_and_rearms_only_after_the_request_rises():
  hold = GmCurveHold()
  settle(hold)
  floor = H.FLOOR_RATIO * K_CURVE
  frames = round(H.HOLD_MAX / DT_CTRL)
  for _ in range(frames):
    assert step(hold, 0.002, floor) == pytest.approx(floor)
  assert step(hold, 0.002, floor) == 0.002
  assert step(hold, 0.002, 0.004) == 0.002                  # spent for this drop
  settle(hold)                                              # back in the curve
  assert step(hold, 0.002) == pytest.approx(floor)


@pytest.mark.parametrize("gap", ["prob", "camera"])
def test_hold_max_counts_from_the_first_hold_through_a_let_go(gap):
  hold = GmCurveHold()
  settle(hold)
  floor = H.FLOOR_RATIO * K_CURVE
  frames = round(H.HOLD_MAX / DT_CTRL)
  outs = []
  for i in range(frames + 60):
    let_go = 40 <= i < 45 if gap == "prob" else i == 40
    prob = 0.9 if gap == "prob" and let_go else LOW_PROB
    cam = CameraCurve() if gap == "camera" and let_go else CAM
    outs.append(step(hold, 0.002, floor, cam, prob))
  held = [i for i, out in enumerate(outs) if out == pytest.approx(floor)]
  assert held[0] == 0 and held[-1] < frames                 # nothing held one HOLD_MAX after the first hold


def test_only_the_model_recovering_gives_a_drop_new_time():
  # the model drops once and stays; a same-way clamp lifts the filtered request above the output for a while
  hold = GmCurveHold()
  settle(hold)
  floor = H.FLOOR_RATIO * K_CURVE
  frames = round(H.HOLD_MAX / DT_CTRL)
  outs = []
  for i in range(frames + 100):
    new = floor + 0.0005 if 30 <= i < 50 else 0.002
    outs.append(step(hold, new, floor, model=0.002, clamp=new - 0.002, demand=new - 0.002))
  held = [i for i, out in enumerate(outs) if out == pytest.approx(floor)]
  assert held[0] == 0 and held[-1] < frames


def test_hold_max_is_time_not_calls():
  hold = GmCurveHold()
  settle(hold)
  floor = H.FLOOR_RATIO * K_CURVE
  t = []
  for _ in range(150):                                      # 12 ms per carState: 1 s is 84 calls, not 100
    if step(hold, 0.002, floor, dt=0.012) == pytest.approx(floor):
      t.append(hold.test_t)
  assert t and t[-1] - t[0] < H.HOLD_MAX


def test_a_gap_in_carstate_starts_the_camera_history_again():
  hold = GmCurveHold()
  settle(hold)
  assert step(hold, 0.002, dt=H.MAX_GAP + 0.01) == 0.002   # a camera frame may have been missed
  for _ in range(round(H.CAMERA_WINDOW / DT_CTRL) - 1):
    assert step(hold, 0.002, desired=K_CURVE) == 0.002
  assert step(hold, 0.002) == pytest.approx(H.FLOOR_RATIO * K_CURVE)


@pytest.mark.parametrize("enabled,v,new", [(False, V, 0.002), (True, 4.0, 0.002), (True, V, math.nan)])
def test_disabled_slow_or_invalid_resets(enabled, v, new):
  hold = GmCurveHold()
  settle(hold)
  out = step(hold, new, v=v, enabled=enabled)
  assert out == new or (math.isnan(out) and math.isnan(new))
  assert hold.curve_frames == 0


def test_camera_curve_reads_car_state_and_checks_the_age_again():
  now = 5_000_000_000

  class M:
    supported = True
    leftCurvature, rightCurvature = 0.004, 0.005
    leftCurvatureValid, rightCurvatureValid = True, False
    leftCurvatureMonoTime, rightCurvatureMonoTime = now - 10_000_000, now - 10_000_000

  class CS:
    stockLaneMarkings = M()
  cam = camera_curve(CS(), now)
  assert cam.left == pytest.approx(0.004) and math.isnan(cam.right)
  # valid when published, but too old now, or no time, or from the future: not used
  for t in (now + STOCK_LANE_MAX_AGE_NS, now - 20_000_000):
    assert math.isnan(camera_curve(CS(), t).left)
  M.leftCurvatureMonoTime = 0
  assert math.isnan(camera_curve(CS(), now).left)
  M.supported = False
  cam = camera_curve(CS(), now)
  assert math.isnan(cam.left) and math.isnan(cam.right)

  class Old:            # a carState from before these fields
    supported = True
    leftCurvature = 0.004

  class OldCS:
    stockLaneMarkings = Old()
  cam = camera_curve(OldCS(), now)
  assert math.isnan(cam.left) and math.isnan(cam.right)


@pytest.mark.parametrize("probs,expected", [
  ([0.0, 0.3, 0.6, 0.0], 0.3), ([0.0, 0.5, math.nan, 0.0], math.nan), ([0.0, math.nan, 0.5, 0.0], math.nan),
  ([0.0, -0.1, 0.9, 0.0], math.nan), ([0.0, math.inf, 0.5, 0.0], math.nan), ([0.0, 0.5], math.nan),
])
def test_model_lane_prob_needs_two_real_probabilities(probs, expected):
  class Model:
    laneLineProbs = probs
  got = model_lane_prob(Model())
  assert (math.isnan(got) and math.isnan(expected)) or got == pytest.approx(expected)


def test_floor_is_the_lowest_camera_curvature_of_the_window():
  hold = GmCurveHold()
  settle(hold, cam=CameraCurve(left=0.8 * K_CURVE, right=0.8 * K_CURVE))
  # a line jumping up does not raise the floor while the lower values are still in the window
  jump = CameraCurve(left=1.5 * K_CURVE, right=1.5 * K_CURVE)
  assert step(hold, 0.002, cam=jump) == pytest.approx(H.FLOOR_RATIO * 0.8 * K_CURVE)


def test_needs_a_full_window_of_camera_frames():
  hold = GmCurveHold()
  settle(hold, cam=CameraCurve())                  # in the curve, but the camera has seen no line
  frames = round(H.CAMERA_WINDOW / DT_CTRL)
  for _ in range(frames - 2):
    assert step(hold, K_CURVE) == K_CURVE
  assert step(hold, 0.002) == 0.002                # an invalid frame 0.49 s ago is still inside
  assert step(hold, K_CURVE) == K_CURVE
  assert step(hold, 0.002) == pytest.approx(H.FLOOR_RATIO * K_CURVE)
