"""차선 인식 붕괴 시 마지막 경로 유지(홀드) 동작 테스트 — route 161 seg23 대응.

route 161 seg23: 시속 80km 우커브에서 laneLineProbs가 0.9→0.02로 무너지자
모델 경로가 직선으로 풀려 핸들이 -19°→-4°로 풀리고 바깥 차선을 넘었다.
이 테스트는 LateralPlanner가 인식 붕괴 프레임에서 직전의 좋은 곡선 경로를
최대 1초까지 유지하고, 그 뒤 정상 동작으로 부드럽게 복귀하는지 확인한다.
(기존 test_lane_model_speed_planner.py와 같은 AST 추출 방식으로 실제
프로덕션 클래스를 그대로 실행한다.)
"""

import ast
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.lane_model_speed import LaneModelSpeedGuard
# NOTE(port): Carrot-custom의 opendbc에만 있는 lateral_geometry 모듈은
# WIP-FR-plus에 없고, 이쪽 LateralPlanner도 LateralGeometry를 쓰지 않으므로
# 가져오지 않는다.


class StubMpc:
  def reset(self, x0):
    self.x_sol = np.zeros((33, 4))
    self.u_sol = np.zeros((32, 1))
    self.solution_status = 0
    self.cost = 0.0

  def set_weights(self, *args):
    pass

  def run(self, x0, p, y, heading, yaw_rate):
    self.input_speed = p[:, 0].copy()
    self.input_geometry = p[:, 1].copy()


class StubLanePlanner:
  def __init__(self):
    self.debugText = ''

  def parse_model(self, md):
    pass

  def get_d_path(self, cs, speed, t, path, curve_speed):
    return path, self.lanefull_mode

  def apply_min_distance_clamp(self, path, v_ego, clamp_lane_changing=None):
    # WIP-FR-plus 호출부는 clamp_lane_changing 인자를 하나 더 넘긴다.
    return path


def make_planner(cloudlog_calls, cp=None):
  # Compile the complete, unchanged production class. Only the numerical MPC,
  # lane geometry, Params and IPC imports are substituted for routing tests.
  source = Path(__file__).parents[1] / 'lib/lateral_planner.py'
  tree = ast.parse(source.read_text(encoding='utf8'))
  params = SimpleNamespace(get_int=lambda _: 1, get_float=lambda _: 1.0)
  cloudlog = SimpleNamespace(
    warning=lambda *a, **k: cloudlog_calls.append(('warning', a)),
    info=lambda *a, **k: cloudlog_calls.append(('info', a)),
  )
  namespace = {
    'np': np,
    'DT_MDL': 0.05,
    'TRAJECTORY_SIZE': 33,
    'MIN_SPEED': 1.0,
    'LAT_MPC_N': 32,
    'Params': lambda: params,
    'LateralMpc': StubMpc,
    'LanePlanner': StubLanePlanner,
    'LaneModelSpeedGuard': LaneModelSpeedGuard,
    # WIP-FR-plus update()는 liveParameters 기반 동역학 갱신을 부르므로
    # 스텁으로 막는다 (무효 스냅샷이면 프로덕션도 None을 돌려준다).
    'read_live_vehicle_dynamics': lambda sm, cp: None,
    'read_clamp_settings': lambda params: SimpleNamespace(enabled=True, min_lane=1.35, min_edge=1.15, gain=1.0, alert=True),
    'time': SimpleNamespace(monotonic=lambda: 0),
    'log': SimpleNamespace(Desire=SimpleNamespace(none=0),
                           LaneChangeState=SimpleNamespace(off=0)),
    'cloudlog': cloudlog,
    'yaw_from_path_no_scipy': lambda *a, **k: (np.zeros(33), np.zeros(33)),
  }
  exec(
    compile(ast.Module(body=[n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'LateralPlanner'], type_ignores=[]), str(source), 'exec'),
    namespace,
  )
  cp = cp or SimpleNamespace(wheelbase=2.7, centerToFront=1.1, mass=1800, tireStiffnessFront=110000, tireStiffnessRear=100000)
  return namespace['LateralPlanner'](cp)


X_GRID = np.linspace(0, 250, 33)
# 완만한 우커브: y = 0.002 * x^2 (곡률 약 0.004, 반경 약 250m).
# x=75m 지점에서 y 약 11m, x=100m에서 y 20m.
CURVE_Y = 0.002 * X_GRID ** 2
CURVE_YAW = 0.004 * X_GRID
CURVE_YAW_RATE = np.full(33, 0.004 * 22.0)


def model(curved=True, probs=(0.9, 0.9, 0.9, 0.9), speed=22.0):
  if curved:
    y, yaw, yaw_rate = CURVE_Y, CURVE_YAW, CURVE_YAW_RATE
  else:
    # 인식 붕괴 시 모델이 뱉는 직선 경로
    y = np.zeros(33)
    yaw = np.zeros(33)
    yaw_rate = np.zeros(33)
  return SimpleNamespace(
    position=SimpleNamespace(x=X_GRID.copy(), y=y.copy(), z=np.zeros(33), t=np.linspace(0, 10, 33)),
    orientation=SimpleNamespace(x=np.zeros(33), z=yaw.copy()),
    orientationRate=SimpleNamespace(z=yaw_rate.copy()),
    velocity=SimpleNamespace(x=np.full(33, speed), y=np.zeros(33), z=np.zeros(33)),
    acceleration=SimpleNamespace(x=np.zeros(33)),
    laneLineProbs=list(probs),
    meta=SimpleNamespace(desire=0, laneChangeState=0, laneWidthLeft=3.5, laneWidthRight=3.5),
  )


def inputs(speed=22.0, curved=True, probs=(0.9, 0.9, 0.9, 0.9),
           lat_active=True, steering_pressed=False):
  return {
    'modelV2': model(curved=curved, probs=probs, speed=speed),
    'carState': SimpleNamespace(vEgo=speed, useLaneLineSpeed=0, steeringPressed=steering_pressed,
                                leftBlinker=False, rightBlinker=False),
    'carControl': SimpleNamespace(latActive=lat_active),
    'controlsState': SimpleNamespace(curvature=0.0),
    'liveParameters': SimpleNamespace(centerToFrontRatio=0.0),
    'carrotMan': SimpleNamespace(vTurnSpeed=200),
  }


def update(planner, sm):
  planner.update(sm, SimpleNamespace(atc_active=False))
  return planner


def path_y_at(planner, idx=10):
  # x 약 76m 지점의 경로 y. 커브면 약 11m, 직선이면 0에 가깝다.
  return float(planner.path_xyz[idx, 1])


def log_texts(calls, level='warning'):
  return [' '.join(str(a) for a in args) for lvl, args in calls if lvl == level]


@pytest.fixture
def planner_with_log():
  calls = []
  return make_planner(calls), calls


def test_hold_keeps_curved_path_during_collapse(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  assert path_y_at(planner) == pytest.approx(12.2, abs=0.5)

  # 인식 붕괴: 모델은 직선 경로를 뱉지만 홀드가 곡선 경로를 유지한다.
  for _ in range(10):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert planner.lane_hold_active
  assert path_y_at(planner) > 5.0
  starts = [t for t in log_texts(calls) if 'lane hold start' in t]
  assert len(starts) == 1


def test_hold_expires_after_one_second_and_does_not_reenter(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  # 30프레임(1.5초) 내내 붕괴: 1초에 타임아웃되고, 쿨다운 때문에 재진입하지 않는다.
  for _ in range(30):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert not planner.lane_hold_active
  assert planner.lane_hold_blend_frames == 0
  assert path_y_at(planner) == pytest.approx(0.0, abs=0.5)
  starts = [t for t in log_texts(calls) if 'lane hold start' in t]
  timeouts = [t for t in log_texts(calls) if 'timeout' in t]
  assert len(starts) == 1
  assert len(timeouts) == 1


def test_hold_recovers_when_lanes_return(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert planner.lane_hold_active
  # 인식 복구: 홀드가 끝나고 블렌드를 거쳐 곡선 경로로 돌아온다.
  for _ in range(10):
    update(planner, inputs())
  assert not planner.lane_hold_active
  assert planner.lane_hold_blend_frames == 0
  assert path_y_at(planner) == pytest.approx(12.2, abs=0.5)
  assert any('recovered' in t for t in log_texts(calls))


def test_hold_releases_immediately_on_steering_override(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert planner.lane_hold_active
  # 운전자가 핸들을 잡는 순간 즉시 해제되고, 다음 붕괴 프레임에도 낡은
  # 스냅샷으로 재진입하지 않는다.
  update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02), steering_pressed=True))
  assert not planner.lane_hold_active
  assert path_y_at(planner) == pytest.approx(0.0, abs=0.5)
  update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert not planner.lane_hold_active
  assert any('cancelled' in t for t in log_texts(calls))


def test_hold_releases_when_lat_inactive(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert planner.lane_hold_active
  update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02), lat_active=False))
  assert not planner.lane_hold_active
  assert path_y_at(planner) == pytest.approx(0.0, abs=0.5)
  # 비활성 뒤 다시 켜져도 스냅샷이 버려져 있어 바로 재진입하지 않는다.
  update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert not planner.lane_hold_active


def test_no_hold_without_prior_good_path(planner_with_log):
  planner, calls = planner_with_log
  # 첫 프레임부터 붕괴: 저장된 좋은 경로가 없어 홀드가 안 들어간다.
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert not planner.lane_hold_active
  assert path_y_at(planner) == pytest.approx(0.0, abs=0.5)
  assert not any('lane hold start' in t for t in log_texts(calls))


def test_no_hold_at_low_speed(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs(speed=5.0))
  for _ in range(5):
    update(planner, inputs(speed=5.0, curved=False, probs=(0.02, 0.02, 0.02, 0.02)))
  assert not planner.lane_hold_active
  assert not any('lane hold start' in t for t in log_texts(calls))


def test_single_lane_visible_does_not_trigger_hold(planner_with_log):
  planner, calls = planner_with_log
  for _ in range(5):
    update(planner, inputs())
  # 한쪽만 보이면 홀드가 안 들어간다 (양쪽이 다 떨어져야 붕괴).
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.9, 0.9, 0.02, 0.02)))
  assert not planner.lane_hold_active
  for _ in range(5):
    update(planner, inputs(curved=False, probs=(0.02, 0.02, 0.9, 0.9)))
  assert not planner.lane_hold_active
  assert not any('lane hold start' in t for t in log_texts(calls))
