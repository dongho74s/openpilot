"""HUD layout 2 (ClusterHudDisplayMode 2) for the 1920x480 TURZX 9.2-inch panel: pure geometry and presentation.

Left: speed, speed limit, gear, set speed with follow-gap bars and an acceleration bar. Middle: a road scene from
the model (road edges, lane lines, planned path) and the radar (moving tracks, the first lead in blue, oncoming cars
dimmed, stationary returns left out). Right: the next maneuver when navigation is running, otherwise the car's own
readings. Everything here is free of raylib so it can be tested on a Mac; cluster_renderer.py does the drawing.

Coordinates are design pixels (1920x480). Lateral distances are right-positive metres, as in the rest of the cluster
(radar yRel is negated before it gets here, model y is already right-positive). Forward distances are compressed the
same way as the 3D view: screen depth z = Z_NEAR + forward * Z_SCALE.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

try:
  from cluster_models import ClusterUiState, DetectedVehicle, HudRouteGuidance, HudVehicleInfo, ModelPathPoint, TripReportState
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import (
    ClusterUiState, DetectedVehicle, HudRouteGuidance, HudVehicleInfo, ModelPathPoint, TripReportState,
  )

Color = tuple[int, int, int, int]


@dataclass(frozen=True, slots=True)
class Layout2Palette:
  bg0: Color
  bg1: Color
  fg: Color
  fg2: Color
  fg3: Color
  line: Color
  card: Color
  card_line: Color
  pill: Color
  accent: Color
  accent_soft: Color
  lead: Color
  warn: Color
  bsm: Color
  red: Color
  road: Color
  lane: Color
  car: Color
  car_top: Color
  ego: Color
  ego_top: Color
  shadow_alpha: float
  body_bottom_alpha: float
  glass_bottom_alpha: float


def _a(rgb: int, alpha: float = 1.0) -> Color:
  return (rgb >> 16) & 0xFF, (rgb >> 8) & 0xFF, rgb & 0xFF, int(round(alpha * 255))


DARK = Layout2Palette(
  bg0=_a(0x07090D), bg1=_a(0x0D1219), fg=_a(0xF3F6F9), fg2=_a(0x97A2B0), fg3=_a(0x5B6575),
  line=_a(0xFFFFFF, .07), card=_a(0xFFFFFF, .035), card_line=_a(0xFFFFFF, .08), pill=_a(0x07090D, .86),
  accent=_a(0x36D7BF), accent_soft=_a(0x7CF0DD), lead=_a(0x58A8FF), warn=_a(0xFFB547), bsm=_a(0xFF9858),
  red=_a(0xFF4D4F), road=_a(0x141B25), lane=_a(0xC4D0DE, .62), car=_a(0x5F6B7B), car_top=_a(0x2A323D),
  ego=_a(0xE9EEF3), ego_top=_a(0x9AA6B3), shadow_alpha=.55, body_bottom_alpha=.62, glass_bottom_alpha=.9,
)
LIGHT = Layout2Palette(
  bg0=_a(0xE9EDF2), bg1=_a(0xF8F9FB), fg=_a(0x0E141B), fg2=_a(0x5D6876), fg3=_a(0x9AA3AF),
  line=_a(0x0A141E, .08), card=_a(0xFFFFFF, .72), card_line=_a(0x0A141E, .08), pill=_a(0xE9EDF2, .9),
  accent=_a(0x10A892), accent_soft=_a(0x7CF0DD), lead=_a(0x2F7FE6), warn=_a(0xE08A00), bsm=_a(0xE8711E),
  red=_a(0xE5383B), road=_a(0xD9DEE5), lane=_a(0x465262, .55), car=_a(0x9AA4B1), car_top=_a(0xC9D0D8),
  ego=_a(0xFFFFFF), ego_top=_a(0xB8C2CD), shadow_alpha=.2, body_bottom_alpha=.82, glass_bottom_alpha=.55,
)


def layout2_palette(is_dark: bool) -> Layout2Palette:
  return DARK if is_dark else LIGHT


# --- road scene projection -----------------------------------------------------------------------------------------
SCENE_LEFT = 520.0
SCENE_WIDTH = 880.0
SCENE_CENTER_X = SCENE_LEFT + SCENE_WIDTH * 0.5
HORIZON_Y = 74.0
FOCAL = 520.0
CAMERA_HEIGHT_M = 3.9
Z_NEAR = 6.2
Z_SCALE = 0.3
ROAD_NEAR_M = -4.2
SCENE_FAR_M = 92.0
PATH_FAR_M = 70.0
LINE_FADE_M = 95.0
SIDE_FADE_FRACTION = 0.16
CAR_WIDTH_M = 1.86
CAR_HEIGHT_M = 1.44
EGO_DEPTH = Z_NEAR - 0.1
STATIONARY_MPS = 2.0
TRACK_MAX_FORWARD_M = 90.0
TRACK_MAX_LATERAL_M = 9.0
LEAD_MATCH_SCORE = 4.0
LANE_DASH_PERIOD_M = 12.0
LANE_DASH_LENGTH_M = 4.0
LANE_WIDTH_SOLID_M = 0.16
LANE_WIDTH_DASHED_M = 0.15
ROAD_EDGE_WIDTH_M = 0.12
ROAD_EDGE_ALPHA = 0.45
PATH_HALF_WIDTH_M = 0.85
FALLBACK_ROAD_HALF_WIDTH_M = 5.4


def scene_depth(forward_m: float) -> float:
  return Z_NEAR + forward_m * Z_SCALE


def project_depth(lateral_m: float, depth: float) -> tuple[float, float]:
  return SCENE_CENTER_X + FOCAL * lateral_m / depth, HORIZON_Y + FOCAL * CAMERA_HEIGHT_M / depth


def project(lateral_m: float, forward_m: float) -> tuple[float, float]:
  return project_depth(lateral_m, scene_depth(forward_m))


def side_fade(x: float) -> float:
  """The scene fades to nothing at its left and right edges (the mock's horizontal mask)."""
  t = (x - SCENE_LEFT) / SCENE_WIDTH
  if t <= 0.0 or t >= 1.0:
    return 0.0
  edge = min(t, 1.0 - t)
  return min(1.0, edge / SIDE_FADE_FRACTION)


def distance_fade(forward_m: float) -> float:
  return max(0.0, min(1.0, 1.1 - forward_m / LINE_FADE_M))


def lateral_at(points: tuple[ModelPathPoint, ...], forward_m: float, shift_m: float = 0.0) -> float | None:
  """Lateral offset of a model line at a forward distance; flat before the first point and after the last."""
  if not points:
    return None
  if forward_m <= points[0].forward_m:
    return points[0].lateral_m + shift_m
  for a, b in zip(points, points[1:], strict=False):
    if b.forward_m >= forward_m:
      span = b.forward_m - a.forward_m
      t = 0.0 if span <= 1e-6 else (forward_m - a.forward_m) / span
      return a.lateral_m + (b.lateral_m - a.lateral_m) * t + shift_m
  return points[-1].lateral_m + shift_m


def forward_samples(start_m: float, end_m: float, step_floor: float = 0.5, step_scale: float = 0.04) -> list[float]:
  """Denser near the car, sparser far away (the projection squeezes distance)."""
  xs = []
  x = start_m
  while x <= end_m + 1e-6:
    xs.append(x)
    x += max(step_floor, (x + 2.0) * step_scale)
  if xs[-1] < end_m:
    xs.append(end_m)
  return xs


@dataclass(frozen=True, slots=True)
class StripSample:
  left: tuple[float, float]
  right: tuple[float, float]
  forward_m: float


def ribbon(points: tuple[ModelPathPoint, ...], start_m: float, end_m: float, half_width_m: float,
           step_floor: float = 0.3, step_scale: float = 0.03, outer_extra_m: float = 0.0) -> list[StripSample]:
  """A ribbon of constant real width along a model line, projected to the screen (left/right pairs)."""
  out: list[StripSample] = []
  for x in forward_samples(start_m, end_m, step_floor, step_scale):
    lat = lateral_at(points, max(0.0, x))
    if lat is None:
      return []
    depth = scene_depth(x)
    out.append(StripSample(project_depth(lat - half_width_m - outer_extra_m, depth),
                           project_depth(lat + half_width_m + outer_extra_m, depth), x))
  return out


def road_surface(left_edge: tuple[ModelPathPoint, ...], right_edge: tuple[ModelPathPoint, ...],
                 center: tuple[ModelPathPoint, ...]) -> list[StripSample]:
  """Road surface between the model road edges (0.3 m past each), from just behind the car to SCENE_FAR_M.

  Without road edges the surface is a fixed-width band around the planned path (or straight ahead)."""
  out: list[StripSample] = []
  for x in forward_samples(ROAD_NEAR_M, SCENE_FAR_M):
    fx = max(0.0, x)
    left = lateral_at(left_edge, fx)
    right = lateral_at(right_edge, fx)
    if left is None or right is None or right - left < 2.0:
      mid = lateral_at(center, fx) or 0.0
      left, right = mid - FALLBACK_ROAD_HALF_WIDTH_M, mid + FALLBACK_ROAD_HALF_WIDTH_M
    depth = scene_depth(x)
    out.append(StripSample(project_depth(left - 0.3, depth), project_depth(right + 0.3, depth), x))
  return out


def road_alpha(sample_y: float, top_y: float, bottom_y: float) -> float:
  """The mock's vertical road gradient: transparent at the far end, 75 % at 45 % of the way down, opaque near."""
  span = max(1.0, bottom_y - top_y)
  t = max(0.0, min(1.0, (sample_y - top_y) / span))
  return t / 0.45 * 0.75 if t < 0.45 else 0.75 + (t - 0.45) / 0.55 * 0.25


@dataclass(frozen=True, slots=True)
class LaneSegment:
  """A piece of line; each sample is further multiplied by distance_fade(sample.forward_m) when drawn."""
  samples: list[StripSample]
  alpha: float


def lane_segments(points: tuple[ModelPathPoint, ...], style: str, shift_m: float = 0.0) -> list[LaneSegment]:
  """A solid line is one ribbon to SCENE_FAR_M; a dashed line is 4 m dashes every 12 m."""
  shifted = tuple(ModelPathPoint(p.forward_m, p.lateral_m + shift_m) for p in points) if shift_m else points
  if style not in ("dashed", "dash", "broken"):
    samples = ribbon(shifted, ROAD_NEAR_M, SCENE_FAR_M, LANE_WIDTH_SOLID_M * 0.5, step_floor=0.5, step_scale=0.04)
    return [LaneSegment(samples, 1.0)] if samples else []
  out: list[LaneSegment] = []
  x = ROAD_NEAR_M
  while x < SCENE_FAR_M:
    samples = ribbon(shifted, x, x + LANE_DASH_LENGTH_M, LANE_WIDTH_DASHED_M * 0.5)
    if samples and distance_fade(x) > 0.0:
      out.append(LaneSegment(samples, 1.0))
    x += LANE_DASH_PERIOD_M
  return out


def road_edge_segments(points: tuple[ModelPathPoint, ...]) -> list[LaneSegment]:
  samples = ribbon(points, ROAD_NEAR_M, SCENE_FAR_M, ROAD_EDGE_WIDTH_M * 0.5, step_floor=0.5, step_scale=0.04)
  return [LaneSegment(samples, ROAD_EDGE_ALPHA)] if samples else []


def path_ribbon(model_path: tuple[ModelPathPoint, ...]) -> list[StripSample]:
  if len(model_path) < 2:
    return []
  out = []
  x = 0.6
  while x <= PATH_FAR_M + 1e-6:
    lat = lateral_at(model_path, x)
    if lat is None:
      return []
    depth = scene_depth(x)
    out.append(StripSample(project_depth(lat - PATH_HALF_WIDTH_M, depth), project_depth(lat + PATH_HALF_WIDTH_M, depth), x))
    x += max(0.3, x * 0.04)
  return out


def path_alpha(forward_m: float) -> float:
  """Accent gradient along the path: 55 % at the car, 14 % at 70 % of its length, gone at the end."""
  t = max(0.0, min(1.0, (forward_m - 0.6) / (PATH_FAR_M - 0.6)))
  return 0.55 + (0.14 - 0.55) * t / 0.7 if t < 0.7 else 0.14 * (1.0 - (t - 0.7) / 0.3)


# --- vehicles ------------------------------------------------------------------------------------------------------
@dataclass(frozen=True, slots=True)
class SceneCar:
  lateral_m: float
  forward_m: float
  depth: float
  lead: bool = False
  oncoming: bool = False
  blindspot: bool = False


@dataclass(frozen=True, slots=True)
class CarBox:
  center_x: float
  ground_y: float
  width: float
  height: float
  scale: float


def car_box(lateral_m: float, depth: float) -> CarBox:
  k = FOCAL / depth
  x, y = project_depth(lateral_m, depth)
  return CarBox(x, y, CAR_WIDTH_M * k, CAR_HEIGHT_M * k, k)


def lead_one(state: ClusterUiState) -> DetectedVehicle | None:
  for vehicle in state.detected_vehicles:
    if vehicle.label == "L1" and vehicle.longitudinal_m > 0.0:
      return vehicle
  return None


def lead_is_radar(vehicle: DetectedVehicle) -> bool:
  """radarState.leadOne carries a radar track id when the radar sees it; a vision-only lead has none."""
  return vehicle.radar_track_id is not None and vehicle.radar_track_id >= 0


def scene_cars(state: ClusterUiState) -> list[SceneCar]:
  """Moving radar tracks plus the first lead, far to near (draw order). Stationary returns are left out."""
  lead = lead_one(state)
  ego_mps = max(0.0, (state.speed_kph or 0.0) / 3.6)
  candidates = []
  for point in state.radar_points:
    if not 0.0 < point.longitudinal_m < TRACK_MAX_FORWARD_M or abs(point.lateral_m) >= TRACK_MAX_LATERAL_M:
      continue
    if point.absolute_speed_kph is not None:
      speed_mps = point.absolute_speed_kph / 3.6
    elif point.relative_speed_mps is not None:
      speed_mps = ego_mps + point.relative_speed_mps
    else:
      continue
    if abs(speed_mps) < STATIONARY_MPS:
      continue
    candidates.append((point, speed_mps))

  lead_index = -1
  if lead is not None:
    best = LEAD_MATCH_SCORE
    for index, (point, _speed) in enumerate(candidates):
      score = abs(point.longitudinal_m - lead.longitudinal_m) + abs(point.lateral_m - lead.lateral_m) * 3.0
      if score < best:
        best, lead_index = score, index

  cars = []
  for index, (point, speed_mps) in enumerate(candidates):
    is_lead = index == lead_index
    blindspot = point.longitudinal_m < 8.0 and (
      (state.left_blindspot and point.lateral_m < -1.5) or (state.right_blindspot and point.lateral_m > 1.5))
    # The lead keeps the lead's own position so its label and box agree with the distance shown.
    forward = lead.longitudinal_m if is_lead and lead is not None else point.longitudinal_m
    lateral = lead.lateral_m if is_lead and lead is not None else point.lateral_m
    cars.append(SceneCar(lateral, forward, scene_depth(forward), lead=is_lead, oncoming=speed_mps < 0.0 and not is_lead,
                         blindspot=blindspot))
  if lead is not None and lead_index < 0:
    cars.append(SceneCar(lead.lateral_m, lead.longitudinal_m, scene_depth(lead.longitudinal_m), lead=True))
  cars.sort(key=lambda car: car.depth, reverse=True)
  return cars


# --- text ----------------------------------------------------------------------------------------------------------
TURN_LEFT = (1, 3)
TURN_RIGHT = (2, 4)
TURN_UTURN = 7
TURN_LABELS = {1: "좌회전", 2: "우회전", 3: "왼쪽 방향", 4: "오른쪽 방향", 5: "회전교차로", 7: "유턴", 8: "도착"}
SOURCE_LABELS = {"navdy": "나브디 경유 안내"}


FIXED_TEXT = (
  "자동 조향 · 차간 유지 수동 운전 차간 단계 앞차 없음 레이더 카메라 방면 남은 시간 분 도착 현재 제한속도 차량 상태",
  "CAN 실측 값 냉각수 배터리 오일 수명 엔진 회전 연료 주행 거리 평균 속도 직진 °C",
  *TURN_LABELS.values(), *SOURCE_LABELS.values(),
)


def fixed_codepoints() -> frozenset[int]:
  return frozenset(ord(ch) for text in FIXED_TEXT for ch in text if ord(ch) >= 0x80)


def turn_icon(turn_info: int) -> str:
  if turn_info in TURN_LEFT:
    return "left"
  if turn_info in TURN_RIGHT:
    return "right"
  if turn_info == TURN_UTURN:
    return "uturn"
  return "straight"


def turn_label(turn_info: int) -> str:
  return TURN_LABELS.get(turn_info, "직진")


def format_turn_distance(distance_m: int, is_metric: bool = True) -> tuple[str, str]:
  """1013 m -> ("1.0", "km"); 350 m -> ("350", "m"); imperial: miles from 0.1 mi up, feet below."""
  distance_m = max(0, int(distance_m))
  if not is_metric:
    miles = distance_m / 1609.344
    if miles >= 0.1:
      return f"{miles:.1f}", "mi"
    return f"{round_half_up(distance_m * 3.28084 / 10.0) * 10}", "ft"
  meters = round_half_up(distance_m / 10.0) * 10
  if meters >= 1000:
    return f"{distance_m / 1000.0:.1f}", "km"
  return f"{meters}", "m"


def format_goal_distance(distance_m: int, is_metric: bool = True) -> str:
  if is_metric:
    return f"{max(0, distance_m) / 1000.0:.1f} km"
  return f"{max(0, distance_m) / 1609.344:.1f} mi"


def kst_clock_12h(epoch_s: float) -> str:
  """Same 12-hour, no AM/PM form as the cluster clock (kst_clock_text_12h)."""
  t = time.gmtime(epoch_s + 9 * 3600)
  return f"{t.tm_hour % 12 or 12}:{t.tm_min:02d}"


def arrival_text(goal_time_s: int, now_epoch_s: float | None = None) -> str:
  now = time.time() if now_epoch_s is None else now_epoch_s  # noqa: TID251 -- an arrival time needs the wall clock
  return kst_clock_12h(now + max(0, goal_time_s))


def remaining_minutes_text(goal_time_s: int) -> str:
  minutes = round_half_up(max(0, goal_time_s) / 60.0)
  if minutes >= 60:
    return f"{minutes // 60}시간 {minutes % 60}분"
  return f"{minutes}분"


def guidance_visible(guidance: HudRouteGuidance | None) -> bool:
  return guidance is not None and guidance.turn_distance_m > 0


def status_chip(state: ClusterUiState) -> tuple[str, bool]:
  """The top-centre chip: what openpilot is doing right now, and whether it is engaged."""
  longitudinal = state.cruise_display_state == "engaged"
  lateral = bool(state.lfa_active)
  if longitudinal and lateral:
    return "자동 조향 · 차간 유지", True
  if lateral:
    return "자동 조향", True
  if longitudinal:
    return "차간 유지", True
  return "수동 운전", False


def speed_unit(is_metric: bool) -> str:
  return "km/h" if is_metric else "mph"


def round_half_up(value: float) -> int:
  """60.5 -> 61 like the car's own cluster (Python's round() would give 60)."""
  return int(math.floor(value + 0.5))


def display_speed(value_kph: float | None, is_metric: bool) -> int:
  value = max(0.0, float(value_kph or 0.0))
  return round_half_up(value if is_metric else value / 1.609344)


def lead_speed_kph(vehicle: DetectedVehicle, ego_kph: float) -> float | None:
  if vehicle.absolute_speed_kph is not None:
    return vehicle.absolute_speed_kph
  if vehicle.relative_speed_mps is not None:
    return ego_kph + vehicle.relative_speed_mps * 3.6
  return None


def vehicle_card_cells(info: HudVehicleInfo | None, trip: TripReportState | None,
                       is_metric: bool = True) -> list[tuple[str, str, str]]:
  """Up to six (label, value, unit) cells for the right card when no route is running: what the car reports, then
  this drive (time, distance, average speed)."""
  cells: list[tuple[str, str, str]] = []
  if info is not None:
    if info.coolant_temp_c is not None:
      cells.append(("냉각수", f"{round_half_up(info.coolant_temp_c):d}", "°C"))
    if info.battery_voltage is not None:
      cells.append(("배터리", f"{info.battery_voltage:.1f}", "V"))
    if info.oil_life_percent is not None:
      cells.append(("오일 수명", f"{round_half_up(info.oil_life_percent):d}", "%"))
    if info.engine_rpm is not None:
      cells.append(("엔진 회전", f"{round_half_up(info.engine_rpm):,d}", "rpm"))
    if info.fuel_percent is not None:
      cells.append(("연료", f"{round_half_up(info.fuel_percent):d}", "%"))
  if trip is not None:
    cells.append(("주행 시간", f"{int(max(0.0, trip.duration_s) // 60):d}", "분"))
    if trip.distance_m > 0.0:
      distance = trip.distance_m / 1000.0 if is_metric else trip.distance_m / 1609.344
      cells.append(("주행 거리", f"{distance:.1f}", "km" if is_metric else "mi"))
    if trip.moving_time_s > 0.0 and trip.average_speed_kph > 0.0:
      cells.append(("평균 속도", f"{display_speed(trip.average_speed_kph, is_metric):d}", speed_unit(is_metric)))
  return cells[:6]


def gear_letter(gear_text: str | None) -> str:
  """P/R/N are shown as is; anything else that moves forward (D, S, L, M, B) lights the fourth slot."""
  gear = (gear_text or "").strip().upper()
  return gear[:1] if gear else ""


def accel_bar(accel_mps2: float | None) -> tuple[float, float]:
  """(start offset, width) in px of the acceleration bar around its centre; +-2 m/s^2 fills each 196 px half."""
  try:
    value = float(accel_mps2 or 0.0)
  except (TypeError, ValueError):
    value = 0.0
  if not math.isfinite(value):
    value = 0.0
  span = max(-2.0, min(2.0, value)) / 2.0 * 196.0
  return (0.0, span) if span >= 0.0 else (span, -span)


# --- live inputs ---------------------------------------------------------------------------------------------------
def _finite(value) -> float | None:
  try:
    out = float(value)
  except (TypeError, ValueError):
    return None
  return out if math.isfinite(out) else None


def _field(obj, name: str, default=None):
  try:
    return getattr(obj, name)
  except Exception:
    return default


def vehicle_info_from_car_state(car_state) -> HudVehicleInfo | None:
  """carState display-only readings (Traverse: outsideAirTemp, vehicleCare; any car: fuelGauge, engineRpm)."""
  if car_state is None:
    return None
  outside = None
  oat = _field(car_state, "outsideAirTemp")
  if oat is not None and bool(_field(oat, "valid", False)):
    outside = _finite(_field(oat, "celsius"))
  fuel = oil = battery = None
  care = _field(car_state, "vehicleCare")
  if care is not None:
    if bool(_field(care, "fuelLevelValid", False)):
      level = _finite(_field(care, "fuelLevel"))
      fuel = None if level is None else max(0.0, min(100.0, level * 100.0))
    if bool(_field(care, "engineValid", False)):
      oil = _finite(_field(care, "oilLifePercent"))
    if bool(_field(care, "batteryValid", False)):
      battery = _finite(_field(care, "batteryVoltage"))
  if fuel is None:
    gauge = _finite(_field(car_state, "fuelGauge"))
    if gauge is not None and 0.0 < gauge <= 1.0:
      fuel = gauge * 100.0
  rpm = _finite(_field(car_state, "engineRpm"))
  if rpm is not None and rpm <= 0.0:
    rpm = None
  info = HudVehicleInfo(outside_temp_c=outside, fuel_percent=fuel, oil_life_percent=oil, battery_voltage=battery,
                        engine_rpm=rpm)
  return None if info == HudVehicleInfo() else info


def route_guidance_from_carrot_man(carrot_man) -> HudRouteGuidance | None:
  """The next maneuver while carrotMan has a route (navigation app or Navdy); None without one."""
  if carrot_man is None:
    return None
  active = bool(_field(carrot_man, "externalNavigationActive", False)) or int(_field(carrot_man, "activeCarrot", 0) or 0) >= 2
  turn_distance = int(_field(carrot_man, "xDistToTurn", 0) or 0)
  if not active or turn_distance <= 0:
    return None
  return HudRouteGuidance(
    turn_distance_m=turn_distance,
    turn_info=int(_field(carrot_man, "xTurnInfo", -1)),
    main_text=str(_field(carrot_man, "szTBTMainText", "") or "").strip(),
    goal_distance_m=max(0, int(_field(carrot_man, "nGoPosDist", 0) or 0)),
    goal_time_s=max(0, int(_field(carrot_man, "nGoPosTime", 0) or 0)),
    source=str(_field(carrot_man, "externalNavigationSource", "") or "").strip().lower(),
  )
