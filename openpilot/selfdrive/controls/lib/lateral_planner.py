import time
import numpy as np
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.lateral_mpc_lib.lat_mpc import LateralMpc
from openpilot.selfdrive.controls.lib.lateral_mpc_lib.lat_mpc import N as LAT_MPC_N
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, MIN_SPEED
# from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
import openpilot.cereal.messaging as messaging
from openpilot.cereal import log

from openpilot.common.params import Params
from openpilot.common.vehicle_dynamics import read_live_vehicle_dynamics
#from openpilot.selfdrive.controls.lib.lane_planner import LanePlanner
from openpilot.selfdrive.controls.lib.lane_planner_2 import LanePlanner
from openpilot.selfdrive.controls.lib.min_distance_clamp import read_clamp_settings
from openpilot.selfdrive.controls.lib.lane_model_speed import LaneModelSpeedGuard
from collections import deque

TRAJECTORY_SIZE = 33
CAMERA_OFFSET = 0.04


PATH_COST = 1.0
LATERAL_MOTION_COST = 0.11
LATERAL_ACCEL_COST = 0.0
LATERAL_JERK_COST = 0.04
# Extreme steering rate is unpleasant, even
# when it does not cause bad jerk.
# TODO this cost should be lowered when low
# speed lateral control is stable on all cars
STEERING_RATE_COST = 700.0


class LateralPlanner:
  # 차선 인식 붕괴 시 마지막 경로 유지(홀드) 설정 — route 161 seg23 대응
  # (시속 80km 우커브에서 laneLineProbs 0.9→0.02 붕괴 시 모델 경로가 직선으로
  # 풀려 핸들이 -19°→-4°로 풀린 사고)
  LANE_HOLD_PROB = 0.5          # 양쪽 차선 확률이 모두 이 아래면 붕괴로 본다
  LANE_HOLD_MAX_FRAMES = 20     # 최대 유지 20프레임 = DT_MDL 0.05s × 20 = 1.0초
  LANE_HOLD_MIN_SPEED = 8.0     # 이 속도(m/s) 이상에서만 동작 (저속·주차장 오동작 방지)
  LANE_HOLD_BLEND_FRAMES = 5    # 홀드 종료 후 복귀 블렌드 프레임 수 (0.25초)

  def __init__(self, CP, debug=False):
    #self.DH = DesireHelper()
    self.CP = CP

    # Vehicle model parameters used to calculate lateral movement of car
    self.factor1 = CP.wheelbase - CP.centerToFront
    self.factor2 = (CP.centerToFront * CP.mass) / (CP.wheelbase * CP.tireStiffnessRear)
    self.last_cloudlog_t = 0
    self.solution_invalid_cnt = 0

    # 차선 인식 붕괴 홀드 상태 (route 161 seg23 대응)
    self.lane_hold_active = False
    self.lane_hold_frames = 0
    self.lane_hold_blend_frames = 0
    self._lane_hold_cooldown = False
    self._held_path_x = None
    self._held_path_y = None
    self._held_plan_yaw = None
    self._held_plan_yaw_rate = None
    self._held_v_plan = None
    self._held_distance = 0.0

    self.path_xyz = np.zeros((TRAJECTORY_SIZE, 3))
    self.velocity_xyz = np.zeros((TRAJECTORY_SIZE, 3))
    self.v_plan = np.zeros((TRAJECTORY_SIZE,))
    self.x_sol = np.zeros((TRAJECTORY_SIZE, 4), dtype=np.float32)
    self.v_ego = MIN_SPEED
    self.l_lane_change_prob = 0.0
    self.r_lane_change_prob = 0.0

    self.debug_mode = debug

    self.params = Params()

    self.latDebugText = ""
    # lane_mode
    self.LP = LanePlanner()
    self.readParams = 0
    self.lanelines_active = False
    self.lanelines_active_tmp = False

    self.useLaneLineSpeedApply = self.params.get_int("UseLaneLineSpeed")
    self.pathOffset = float(self.params.get_int("PathOffset")) * 0.01
    self.useLaneLineMode = False
    self.plan_a = np.zeros((TRAJECTORY_SIZE, ))
    self.plan_yaw = np.zeros((TRAJECTORY_SIZE,))
    self.plan_yaw_rate = np.zeros((TRAJECTORY_SIZE,))
    self.t_idxs = np.arange(TRAJECTORY_SIZE)
    self.y_pts = np.zeros((TRAJECTORY_SIZE,))
    self.d_path_w_lines_xyz = np.zeros((TRAJECTORY_SIZE, 3))

    self.lat_mpc = LateralMpc()
    self.reset_mpc(np.zeros(4))
    self.curve_speed = 0
    self.lane_model_speed_guard = LaneModelSpeedGuard(recovery_frames=int(1 / DT_MDL))
    self.laneless_only = True

  def reset_mpc(self, x0=None):
    if x0 is None:
      x0 = np.zeros(4)
    self.x0 = x0
    self.lat_mpc.reset(x0=self.x0)

  def update(self, sm, carrot):
    global LATERAL_ACCEL_COST, LATERAL_JERK_COST, STEERING_RATE_COST
    dynamics = read_live_vehicle_dynamics(sm, self.CP)
    if dynamics is not None:
      self.factor1 = dynamics.wheelbase - dynamics.centerToFront
      self.factor2 = dynamics.centerToFront * dynamics.mass / (dynamics.wheelbase * dynamics.tireStiffnessRear)
    self.readParams -= 1
    if self.readParams <= 0:
      self.readParams = 10
      self.useLaneLineSpeedApply = sm['carState'].useLaneLineSpeed
      self.pathOffset = float(self.params.get_int("PathOffset")) * 0.01
      self.lateralPathCost = self.params.get_float("LatMpcPathCost") * 0.01
      self.lateralMotionCost = self.params.get_float("LatMpcMotionCost") * 0.01
      LATERAL_ACCEL_COST = self.params.get_float("LatMpcAccelCost") * 0.01
      LATERAL_JERK_COST = self.params.get_float("LatMpcJerkCost") * 0.01
      STEERING_RATE_COST = self.params.get_float("LatMpcSteeringRateCost")
      self.LP.clamp_settings = read_clamp_settings(self.params)

    # clip speed , lateral planning is not possible at 0 speed
    measured_curvature = sm['controlsState'].curvature
    v_ego_car = max(sm['carState'].vEgo, MIN_SPEED)
    speed_kph = v_ego_car * 3.6
    self.v_ego = v_ego_car
    self.curve_speed = sm['carrotMan'].vTurnSpeed

    # Parse model predictions
    md = sm['modelV2']
    model_active = False
    if (len(md.position.x) == TRAJECTORY_SIZE and len(md.orientation.x) == TRAJECTORY_SIZE and
        len(md.velocity.x) == TRAJECTORY_SIZE):
      model_active = True
      self.path_xyz = np.column_stack([md.position.x, md.position.y, md.position.z])
      self.t_idxs = np.array(md.position.t)
      self.plan_yaw = np.array(md.orientation.z)
      self.plan_yaw_rate = np.array(md.orientationRate.z)
      self.velocity_xyz = np.column_stack([md.velocity.x, md.velocity.y, md.velocity.z])
      car_speed = np.linalg.norm(self.velocity_xyz, axis=1)# - get_speed_error(md, v_ego_car)
      self.v_plan = np.clip(car_speed, MIN_SPEED, np.inf)
      self.v_ego = self.v_plan[0]
      self.plan_a = np.array(md.acceleration.x)
      self.laneless_only = not self.lane_model_speed_guard.update(sm['carState'].vEgo, md.velocity.x[0], md.velocity.x[-1])
    else:
      self.lane_model_speed_guard.update(sm['carState'].vEgo, float('nan'), float('nan'))
      self.laneless_only = True

    # 차선 인식 붕괴 시 마지막 좋은 경로를 짧게 유지한다 (route 161 seg23 대응).
    # 인식이 무너진 프레임의 모델 경로는 직선으로 풀려 핸들이 풀리므로, 붕괴
    # 직전의 좋은 경로를 최대 1초까지 재사용한다.
    self._update_lane_hold(sm, md, model_active)

    # Parse model predictions
    self.LP.parse_model(md)
    #lane_change_prob = self.LP.l_lane_change_prob + self.LP.r_lane_change_prob
    #self.DH.update(sm['carState'], md, sm['carControl'].latActive, lane_change_prob, sm)

    if self.useLaneLineSpeedApply == 0 or self.laneless_only:
      self.useLaneLineMode = False
    elif speed_kph >= self.useLaneLineSpeedApply + 2:
      self.useLaneLineMode = True
    elif speed_kph < self.useLaneLineSpeedApply - 2:
      self.useLaneLineMode = False

    # Turn off lanes during lane change
    #if self.DH.desire == log.Desire.laneChangeRight or self.DH.desire == log.Desire.laneChangeLeft:
      
    if md.meta.desire != log.Desire.none or carrot.atc_active:
      self.LP.lane_change_multiplier = 0.0 #md.meta.laneChangeProb
    else:
      self.LP.lane_change_multiplier = 1.0

    # lanelines calculation?
    self.LP.lanefull_mode = self.useLaneLineMode
    self.LP.lane_width_left = md.meta.laneWidthLeft
    self.LP.lane_width_right = md.meta.laneWidthRight
    self.LP.curvature = measured_curvature
    self.path_xyz, self.lanelines_active = self.LP.get_d_path(sm['carState'], v_ego_car, self.t_idxs, self.path_xyz, self.curve_speed)

    self.latDebugText = self.LP.debugText
    #self.lanelines_active = True if self.LP.d_prob > 0.3 and self.LP.lanefull_mode else False

    self.path_xyz[:, 1] += self.pathOffset
    # minimum-distance clamp on the final path (PathOffset included): it keeps off the lines and the road edge, and rests
    # during a lane change, while a turn signal is on and 2 s after (as the laneless correction in controlsd)
    cs = sm['carState']
    clamp_lane_changing = md.meta.desire != log.Desire.none or md.meta.laneChangeState != log.LaneChangeState.off or \
                          cs.leftBlinker or cs.rightBlinker
    self.path_xyz = self.LP.apply_min_distance_clamp(self.path_xyz, v_ego_car, clamp_lane_changing)

    if self.lanelines_active:
      # the heading from the clamped final path
      self.plan_yaw, self.plan_yaw_rate = yaw_from_path_no_scipy(
        self.path_xyz, self.v_plan,
        smooth_window=5,
        clip_rate=2.0,
        align_first_yaw=None #md.orientation.z[0]  # 초기 정렬
      )

    self.lat_mpc.set_weights(self.lateralPathCost, self.lateralMotionCost,
                             LATERAL_ACCEL_COST, LATERAL_JERK_COST,
                             STEERING_RATE_COST)

    y_pts = self.path_xyz[:LAT_MPC_N+1, 1]
    heading_pts = self.plan_yaw[:LAT_MPC_N+1]
    yaw_rate_pts = self.plan_yaw_rate[:LAT_MPC_N+1]
    self.y_pts = y_pts

    assert len(y_pts) == LAT_MPC_N + 1
    assert len(heading_pts) == LAT_MPC_N + 1
    assert len(yaw_rate_pts) == LAT_MPC_N + 1
    lateral_factor = np.clip(self.factor1 - (self.factor2 * self.v_plan**2), 0.0, np.inf)
    p = np.column_stack([self.v_plan, lateral_factor])
    self.lat_mpc.run(self.x0,
                     p,
                     y_pts,
                     heading_pts,
                     yaw_rate_pts)
    # init state for next iteration
    # mpc.u_sol is the desired second derivative of psi given x0 curv state.
    # with x0[3] = measured_yaw_rate, this would be the actual desired yaw rate.
    # instead, interpolate x_sol so that x0[3] is the desired yaw rate for lat_control.
    self.x0[3] = np.interp(DT_MDL, self.t_idxs[:LAT_MPC_N + 1], self.lat_mpc.x_sol[:, 3])

    #  Check for infeasible MPC solution
    mpc_nans = np.isnan(self.lat_mpc.x_sol[:, 3]).any()
    t = time.monotonic()
    if mpc_nans or self.lat_mpc.solution_status != 0:
      self.reset_mpc()
      self.x0[3] = measured_curvature * self.v_ego
      if t > self.last_cloudlog_t + 5.0:
        self.last_cloudlog_t = t
        cloudlog.warning("Lateral mpc - nan: True")

    if self.lat_mpc.cost > 1e6 or mpc_nans:
      self.solution_invalid_cnt += 1
    else:
      self.solution_invalid_cnt = 0

    self.x_sol = self.lat_mpc.x_sol

  def _cancel_lane_hold(self):
    self.lane_hold_active = False
    self.lane_hold_frames = 0
    self.lane_hold_blend_frames = 0
    self._held_distance = 0.0

  def _invalidate_lane_hold_snapshot(self):
    # 저장된 경로는 낡았으므로 버린다. 다음 좋은 프레임에서 새로 저장된다.
    self._held_path_x = None
    self._held_path_y = None
    self._held_plan_yaw = None
    self._held_plan_yaw_rate = None
    self._held_v_plan = None

  def _store_lane_hold_snapshot(self):
    # NaN이 섞인 경로는 저장하지 않는다 (홀드가 NaN을 퍼뜨리는 것 방지).
    if not (np.isfinite(self.path_xyz).all() and np.isfinite(self.plan_yaw).all()
            and np.isfinite(self.plan_yaw_rate).all() and np.isfinite(self.v_plan).all()):
      return
    self._held_path_x = self.path_xyz[:, 0].copy()
    self._held_path_y = self.path_xyz[:, 1].copy()
    self._held_plan_yaw = np.array(self.plan_yaw, dtype=np.float64)
    self._held_plan_yaw_rate = np.array(self.plan_yaw_rate, dtype=np.float64)
    self._held_v_plan = np.array(self.v_plan, dtype=np.float64)
    self._held_distance = 0.0

  def _resample_held_path(self, x_new):
    # 차가 이동한 거리만큼 앞당긴 held 경로를 현재 x 그리드에서 재샘플링한다.
    # (held 경로는 저장 당시 차 위치 기준이므로, 이동 거리만큼 s를 더한다.
    # s가 held 경로 끝을 넘으면 np.interp이 마지막 값으로 고정해 직선 연장한다.)
    s = np.asarray(x_new, dtype=np.float64) + self._held_distance
    y = np.interp(s, self._held_path_x, self._held_path_y)
    yaw = np.interp(s, self._held_path_x, self._held_plan_yaw)
    yaw_rate = np.interp(s, self._held_path_x, self._held_plan_yaw_rate)
    v = np.interp(s, self._held_path_x, self._held_v_plan)
    return y, yaw, yaw_rate, v

  def _apply_lane_hold(self):
    if self._held_path_x is None:
      return
    y, yaw, yaw_rate, v = self._resample_held_path(self.path_xyz[:, 0])
    self.path_xyz[:, 1] = y
    self.plan_yaw = yaw.astype(np.float32)
    self.plan_yaw_rate = yaw_rate.astype(np.float32)
    self.v_plan = np.clip(v, MIN_SPEED, np.inf)

  def _apply_lane_hold_blend(self):
    # 홀드 종료 후 5프레임 동안 저장된 경로에서 새 모델 경로로 서서히 복귀한다.
    # 복귀 첫 프레임은 held 80% + fresh 20%에서 시작한다.
    if self._held_path_x is None or self.lane_hold_blend_frames <= 0:
      self.lane_hold_blend_frames = 0
      return
    w = 0.8 * self.lane_hold_blend_frames / self.LANE_HOLD_BLEND_FRAMES
    y, yaw, yaw_rate, v = self._resample_held_path(self.path_xyz[:, 0])
    self.path_xyz[:, 1] = (1.0 - w) * self.path_xyz[:, 1] + w * y
    self.plan_yaw = ((1.0 - w) * self.plan_yaw + w * yaw).astype(np.float32)
    self.plan_yaw_rate = ((1.0 - w) * self.plan_yaw_rate + w * yaw_rate).astype(np.float32)
    self.v_plan = (1.0 - w) * self.v_plan + w * v
    self.lane_hold_blend_frames -= 1

  def _update_lane_hold(self, sm, md, model_active):
    """차선 인식 붕괴 시 마지막 좋은 경로를 짧게 유지한다.

    route 161 seg23: 시속 80km 우커브에서 laneLineProbs가 0.9→0.02로
    무너지자 모델 경로가 직선으로 풀려 원하는 횡가속도가 0이 되고 핸들이
    -19°→-4°로 풀렸다. 이 홀드는 모델(신경망) 자체를 고치는 게 아니라,
    붕괴한 프레임에서 직전의 좋은 경로를 최대 1초까지 재사용해 핸들이
    풀리는 것을 막는다. 선이 아예 없는 구간에서는 어차피 못 보므로,
    1초가 지나면 정상 동작으로 부드럽게(5프레임 블렌드) 복귀한다.

    - 진입: 양쪽 차선 확률이 모두 0.5 미만 + 조향 중(latActive) + 운전자
      미개입 + 속도 8m/s 이상 + 저장된 좋은 경로가 있을 때
    - 해제: 운전자 개입·조향 비활성·모델 무효 시 즉시, 인식 복구 또는
      1초 경과 시 블렌드와 함께 종료. 타임아웃 후에는 인식이 돌아올 때까지
      재진입하지 않으며(쿨다운), 조향 해제·개입 시 스냅샷을 버려 낡은
      경로로 홀드가 다시 들어가지 않게 한다.
    """
    # 조향 중이 아니거나 운전자가 핸들을 잡으면 홀드는 즉시 해제한다.
    try:
      lat_active = bool(getattr(sm['carControl'], 'latActive', False))
    except Exception:
      lat_active = False
    steering_pressed = bool(getattr(sm['carState'], 'steeringPressed', False))

    if not model_active or not lat_active or steering_pressed:
      if self.lane_hold_active:
        cloudlog.warning("lane hold cancelled: latActive=%s steeringPressed=%s model_active=%s",
                         lat_active, steering_pressed, model_active)
      self._cancel_lane_hold()
      # 조향이 꺼지거나 운전자가 개입하면 저장된 경로는 낡는다. 재개입 시
      # 낡은 경로로 홀드가 들어가는 것을 막기 위해 스냅샷을 버린다.
      self._invalidate_lane_hold_snapshot()
      return

    # 양쪽 자차 차선 확률 ([1]=우, [2]=좌). 필드가 없으면(구 메시지 등)
    # 붕괴를 판단할 수 없으므로 홀드를 쓰지 않는다.
    l_prob = float('nan')
    r_prob = float('nan')
    collapsed = False
    probs = None
    try:
      probs = md.laneLineProbs
    except Exception:
      probs = None
    if probs is not None and len(probs) >= 3:
      l_prob = float(probs[1])
      r_prob = float(probs[2])
      collapsed = ((not np.isfinite(l_prob)) or (not np.isfinite(r_prob))
                   or (l_prob < self.LANE_HOLD_PROB and r_prob < self.LANE_HOLD_PROB))

    if self.lane_hold_active:
      self.lane_hold_frames += 1
      self._held_distance += self.v_ego * DT_MDL
      if not collapsed:
        cloudlog.warning("lane hold end: recovered after %.2fs (probs=%.2f/%.2f)",
                         self.lane_hold_frames * DT_MDL, l_prob, r_prob)
        self.lane_hold_active = False
        self.lane_hold_blend_frames = self.LANE_HOLD_BLEND_FRAMES
        self._apply_lane_hold_blend()
      elif self.lane_hold_frames >= self.LANE_HOLD_MAX_FRAMES:
        cloudlog.warning("lane hold end: timeout after %.2fs, still collapsed",
                         self.lane_hold_frames * DT_MDL)
        self.lane_hold_active = False
        # 타임아웃으로 끝났으면 인식이 돌아올 때까지 재진입하지 않는다.
        # (선이 아예 없는 구간에서 1초짜리 낡은 경로를 계속 붙잡지 않기 위함)
        self._lane_hold_cooldown = True
        self.lane_hold_blend_frames = self.LANE_HOLD_BLEND_FRAMES
        self._apply_lane_hold_blend()
      else:
        self._apply_lane_hold()
      return

    if collapsed:
      if (self._held_path_x is not None and self.v_ego >= self.LANE_HOLD_MIN_SPEED
          and not self._lane_hold_cooldown):
        self.lane_hold_active = True
        self.lane_hold_frames = 0
        self._held_distance = 0.0
        cloudlog.warning("lane hold start: probs=%.2f/%.2f vEgo=%.1f m/s",
                         l_prob, r_prob, self.v_ego)
        self._apply_lane_hold()
      elif self.lane_hold_blend_frames > 0:
        # 진입 불가(쿨다운·저속·스냅샷 없음)여도 진행 중인 블렌드는 끝까지 간다.
        self._held_distance += self.v_ego * DT_MDL
        self._apply_lane_hold_blend()
      return

    # 좋은 프레임: 쿨다운을 풀고 스냅샷을 갱신한다. 블렌드 중이면 스냅샷은
    # 건드리지 않고 저장된 경로 쪽으로 서서히 복귀한다.
    self._lane_hold_cooldown = False
    if self.lane_hold_blend_frames > 0:
      self._held_distance += self.v_ego * DT_MDL
      self._apply_lane_hold_blend()
    else:
      self._store_lane_hold_snapshot()

  def publish(self, sm, pm, carrot):
    plan_solution_valid = self.solution_invalid_cnt < 2
    plan_send = messaging.new_message('lateralPlan')
    plan_send.valid = sm.all_checks(service_list=['carState', 'controlsState', 'modelV2'])
    if not plan_send.valid:
      #print("lateralPlan_valid=", sm.valid)
      #print("lateralPlan_alive=", sm.alive)
      #print("lateralPlan_freq_ok=", sm.freq_ok)
      #print(sm.avg_freq)
      pass

    lateralPlan = plan_send.lateralPlan
    lateralPlan.modelMonoTime = sm.logMonoTime['modelV2']
    lateralPlan.dPathPoints = self.y_pts.tolist()
    lateralPlan.psis = self.lat_mpc.x_sol[0:CONTROL_N, 2].tolist()
    lateralPlan.distances = self.lat_mpc.x_sol[0:CONTROL_N, 0].tolist()

    v_div = np.maximum(self.v_plan[:CONTROL_N], 6.0)
    if len(self.v_plan) == TRAJECTORY_SIZE:
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / v_div).tolist()
    else:
      lateralPlan.curvatures = (self.lat_mpc.x_sol[0:CONTROL_N, 3] / self.v_ego).tolist()

    v_div2 = max(self.v_ego, 6.0)
    lateralPlan.curvatureRates = [float(x.item() / v_div2) for x in self.lat_mpc.u_sol[0:CONTROL_N - 1]] + [0.0]

    lateralPlan.mpcSolutionValid = bool(plan_solution_valid)
    lateralPlan.solverExecutionTime = self.lat_mpc.solve_time
    if self.debug_mode:
      lateralPlan.solverCost = self.lat_mpc.cost
      lateralPlan.solverState = log.LateralPlan.SolverState.new_message()
      lateralPlan.solverState.x = self.lat_mpc.x_sol.tolist()
      lateralPlan.solverState.u = self.lat_mpc.u_sol.flatten().tolist()

    #lateralPlan.desire = self.DH.desire
    lateralPlan.useLaneLines = self.lanelines_active
    # DesireHelper runs in modeld in this branch. Mirror its published model
    # metadata into lateralPlan so compact HUD clients receive the same manual
    # and automatic lane-change state used by the on-road UI.
    lateralPlan.laneChangeState = sm['modelV2'].meta.laneChangeState
    lateralPlan.laneChangeDirection = sm['modelV2'].meta.laneChangeDirection
    lateralPlan.laneWidth = float(self.LP.lane_width)

    #plan_send.lateralPlan.dPathWLinesX = [float(x) for x in self.d_path_w_lines_xyz[:, 0]]
    #plan_send.lateralPlan.dPathWLinesY = [float(y) for y in self.d_path_w_lines_xyz[:, 1]]
    #lateralPlan.laneWidthLeft = float(self.DH.lane_width_left)
    #lateralPlan.laneWidthRight = float(self.DH.lane_width_right)

    lateralPlan.position.x = self.x_sol[:, 0].tolist()
    lateralPlan.position.y = self.x_sol[:, 1].tolist()
    lateralPlan.position.z = self.path_xyz[:, 2].tolist()
    #lateralPlan.distances = self.lat_mpc.x_sol[0:CONTROL_N, 0].tolist()

    self.x_sol = self.lat_mpc.x_sol

    debugText = (
      f"{'lanemode' if self.lanelines_active else 'laneless'} | " +
      f"{self.LP.lane_width_left:.1f}m | " +
      f"{self.LP.lane_width:.1f}m | " +
      f"{self.LP.lane_width_right:.1f}m" +
      f"{f' | clamp={self.LP.clamp_sides}{self.LP.clamp_max_correction * 100.0:.0f}cm' if self.LP.clamp_max_correction > 0.005 else ''}" +
      f"{f' | offset={self.LP.offset_total * 100.0:.1f}cm turn={np.clip(self.curve_speed, -200, 200):.0f}km/h' if self.lanelines_active else ''}"
    )

    lateralPlan.latDebugText = debugText
    if self.lane_hold_active:
      # 홀드 동작 중임을 rlog(lateralPlan)에서도 볼 수 있게 표시한다.
      lateralPlan.latDebugText = debugText + " | lanehold"
    #lateralPlan.latDebugText = self.latDebugText
    #lateralPlan.laneWidthLeft = float(self.DH.lane_width_left)
    #lateralPlan.laneWidthRight = float(self.DH.lane_width_right)
    #lateralPlan.distanceToRoadEdgeLeft = float(self.DH.distance_to_road_edge_left)
    #lateralPlan.distanceToRoadEdgeRight = float(self.DH.distance_to_road_edge_right)

    pm.send('lateralPlan', plan_send)


def smooth_moving_avg(arr, window=5):
  if window < 2:
    return arr
  if window % 2 == 0:
    window += 1
  pad = window // 2
  arr_pad = np.pad(arr, (pad, pad), mode='edge')
  kernel = np.ones(window) / window
  return np.convolve(arr_pad, kernel, mode='same')[pad:-pad]

def yaw_from_path_no_scipy(path_xyz, v_plan, smooth_window=5,
                           clip_rate=2.0, align_first_yaw=None):

  v0 = float(np.asarray(v_plan)[0]) if len(v_plan) else 0.0
  # 저속(≤6 m/s)에서는 창을 크게
  if v0 <= 6.0:
    smooth_window = max(smooth_window, 9)   # 9~11 권장
    
  N = path_xyz.shape[0]
  x = path_xyz[:, 0].astype(float)
  y = path_xyz[:, 1].astype(float)

  if N < 5:
    return np.zeros(N, np.float32), np.zeros(N, np.float32)

  # 1) s(호길이) 계산
  dx = np.diff(x)
  dy = np.diff(y)
  ds_seg = np.sqrt(dx*dx + dy*dy)
  ds_seg[ds_seg < 0.05] = 0.05
  s = np.zeros(N, float)
  s[1:] = np.cumsum(ds_seg)
  if s[-1] < 0.5:  # 총 호길이 < 0.5m면 미분 결과 의미가 약함
    return np.zeros(N, np.float32), np.zeros(N, np.float32)

  # 2) smoothing (이동평균)
  x_smooth = smooth_moving_avg(x, smooth_window)
  y_smooth = smooth_moving_avg(y, smooth_window)

  # 3) 1·2차 도함수(s축 미분)
  dx_ds  = np.gradient(x_smooth, s)
  dy_ds  = np.gradient(y_smooth, s)
  d2x_ds2 = np.gradient(dx_ds, s)
  d2y_ds2 = np.gradient(dy_ds, s)

  # 4) yaw = atan2(dy/ds, dx/ds)
  yaw = np.unwrap(np.arctan2(dy_ds, dx_ds))

  # 5) 곡률 kappa = ...
  denom = (dx_ds*dx_ds + dy_ds*dy_ds)**1.5
  denom[denom < 1e-9] = 1e-9
  kappa = (dx_ds * d2y_ds2 - dy_ds * d2x_ds2) / denom

  # 6) yaw_rate = kappa * v
  v = np.asarray(v_plan, float)
  yaw_rate = kappa * v
  if v0 <= 6.0:
    # 이동평균으로 미세 요동 감쇄(창 5~7)
    yaw_rate = smooth_moving_avg(yaw_rate, window=7)

  # 7) 초기 yaw 정렬 (선택)
  if align_first_yaw is not None:
    bias = yaw[0] - float(align_first_yaw)
    yaw = yaw - bias

  # 8) 안정화
  yaw     = np.where(np.isfinite(yaw), yaw, 0.0)
  yaw_rate = np.where(np.isfinite(yaw_rate), yaw_rate, 0.0)
  yaw_rate = np.clip(yaw_rate, -abs(clip_rate), abs(clip_rate))

  return yaw.astype(np.float32), yaw_rate.astype(np.float32)
