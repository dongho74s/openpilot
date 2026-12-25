"""Driving-screen road overlays (traffic light + stop line + crosswalk + speed bump) and distinct
pedestrian/motorcycle/truck drawing, all data-gated: no nav data, no overlay; no camera
class, no kind sprite. A crosswalk has no data source of its own, so it is drawn from the
traffic-light position, as one set with the stop line — never without a light."""
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_config import LIGHT_CLUSTER_THEME
from cluster_models import (
  CameraObject,
  ClusterUiState,
  DetectedVehicle,
  LaneMarking,
  ModelPathPoint,
  NaviItemMeta,
  NaviLiveState,
  NaviSpeedInfo,
  NaviTrafficLightInfo,
)
import cluster_renderer
from cluster_renderer import ClusterUiRenderer, _kind_sprite_frame
import cluster_scene
from cluster_scene import (
  VehicleBox,
  build_cluster_scene,
  detected_vehicles_with_camera_kinds,
  render_scene_forward_m,
  vehicle_box,
)


def _state(**changes) -> ClusterUiState:
  state = ClusterUiState(
    speed_kph=60.0,
    accel_mps2=0.0,
    steering=0.0,
    speed_limit_kph=None,
    speed_limit_source=None,
    cruise_kph=None,
    cruise_display_state="off",
    gear_text=None,
    cruise_gap=None,
    lfa_active=None,
    left_signal=False,
    right_signal=False,
    hazard_signal=False,
    left_blindspot=False,
    right_blindspot=False,
    lane_change=None,
    lane_change_phase="off",
    lane_change_progress=0.0,
    highlight_lane=None,
    highlight_lane_offset=None,
    ego_lane_offset=0.0,
    road_view_lane_position=0.0,
    camera_lane_center_offset_m=None,
    lane_width_m=3.6,
    steering_angle_deg=0.0,
    surround_yaw_deg=0.0,
    surround_pitch_deg=0.0,
    surround_view_active=False,
    lanes=(LaneMarking(-1.8), LaneMarking(1.8)),
  )
  return replace(state, **changes)


def _model_path() -> tuple[ModelPathPoint, ...]:
  return tuple(ModelPathPoint(forward_m=float(m), lateral_m=0.0) for m in range(0, 73, 4))


def _navi_meta() -> NaviItemMeta:
  return NaviItemMeta(sequence=1, source_timestamp_ms=0, received_mono_s=0.0)


def _navi_live(*, traffic_light=None, speed=None) -> NaviLiveState:
  return NaviLiveState(generation=1, session_id="test", traffic_light=traffic_light, speed=speed)


# --- camera kinds -------------------------------------------------------------------------------

def test_radar_car_takes_pedestrian_class_at_its_place() -> None:
  car = DetectedVehicle("L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState", primary=True)
  ped = CameraObject(object_id=3, forward_m=30.5, lateral_m=0.3, width_m=0.6, kind="ped")
  merged = detected_vehicles_with_camera_kinds((car,), (ped,))
  assert len(merged) == 1
  assert merged[0].kind == "ped"
  assert merged[0].label == "L1"


def test_far_camera_object_does_not_change_a_radar_car() -> None:
  car = DetectedVehicle("L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState", primary=True)
  ped = CameraObject(object_id=3, forward_m=45.0, lateral_m=0.3, width_m=0.6, kind="ped")
  assert detected_vehicles_with_camera_kinds((car,), (ped,))[0].kind == "car"


def test_camera_car_does_not_change_a_radar_car() -> None:
  car = DetectedVehicle("L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState", primary=True)
  other_car = CameraObject(object_id=3, forward_m=30.2, lateral_m=0.1, width_m=1.8, kind="car")
  merged = detected_vehicles_with_camera_kinds((car,), (other_car,))
  assert len(merged) == 1
  assert merged[0].kind == "car"


def test_unmatched_motorcycle_is_added_as_its_own_vehicle() -> None:
  moto = CameraObject(object_id=4, forward_m=50.0, lateral_m=-2.0, width_m=0.8, kind="moto")
  merged = detected_vehicles_with_camera_kinds((), (moto,))
  assert len(merged) == 1
  assert merged[0].kind == "moto"
  assert merged[0].label == "CAM"
  assert merged[0].source == "camera"
  assert merged[0].longitudinal_m == 50.0
  assert merged[0].lateral_m == -2.0


def test_oncoming_pedestrian_is_still_drawn() -> None:
  # A person has no driving direction: the camera reports ObjDir=0 for a
  # stationary or crossing person, so every pedestrian read as "oncoming"
  # and was dropped — that is why people never appeared while cars did.
  ped = CameraObject(object_id=5, forward_m=20.0, lateral_m=1.5, width_m=0.6, kind="ped", oncoming=True)
  merged = detected_vehicles_with_camera_kinds((), (ped,))
  assert len(merged) == 1
  assert merged[0].kind == "ped"
  assert merged[0].label == "CAM"
  assert merged[0].longitudinal_m == 20.0
  assert merged[0].lateral_m == 1.5


def test_oncoming_motorcycle_is_still_drawn() -> None:
  # Same for a stopped motorcycle: no direction, so ObjDir=0.
  moto = CameraObject(object_id=6, forward_m=25.0, lateral_m=-1.5, width_m=0.8, kind="moto", oncoming=True)
  merged = detected_vehicles_with_camera_kinds((), (moto,))
  assert len(merged) == 1
  assert merged[0].kind == "moto"
  assert merged[0].label == "CAM"


def test_oncoming_truck_is_still_skipped() -> None:
  # A large vehicle's direction is meaningful, so the old skip stands.
  truck = CameraObject(object_id=7, forward_m=30.0, lateral_m=1.5, width_m=2.5, kind="truck", oncoming=True)
  assert detected_vehicles_with_camera_kinds((), (truck,)) == ()


def test_oncoming_pedestrian_reclassifies_a_radar_car() -> None:
  car = DetectedVehicle("L1", longitudinal_m=20.0, lateral_m=1.5, source="radarState", primary=True)
  ped = CameraObject(object_id=5, forward_m=20.0, lateral_m=1.5, width_m=0.6, kind="ped", oncoming=True)
  assert detected_vehicles_with_camera_kinds((car,), (ped,))[0].kind == "ped"


def test_no_camera_objects_returns_the_same_vehicles() -> None:
  car = DetectedVehicle("L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState", primary=True)
  assert detected_vehicles_with_camera_kinds((car,), ()) == (car,)


def test_scene_vehicle_box_carries_the_camera_kind() -> None:
  car = DetectedVehicle("L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState", primary=True)
  ped = CameraObject(object_id=3, forward_m=30.5, lateral_m=0.3, width_m=0.6, kind="ped")
  state = _state(model_path=_model_path(), detected_vehicles=(car,), camera_objects=(ped,))
  scene = build_cluster_scene(state)
  box = next(box for box in scene.vehicles if box.label == "L1")
  assert box.kind == "ped"


def test_scene_vehicle_box_carries_an_oncoming_pedestrian() -> None:
  # No radar car at all: a stationary person the camera reports as
  # oncoming still reaches the scene as her own vehicle box, at her
  # measured distance and lateral — never pulled onto the path.
  ped = CameraObject(object_id=5, forward_m=20.0, lateral_m=1.5, width_m=0.6, kind="ped", oncoming=True)
  state = _state(model_path=_model_path(), detected_vehicles=(), camera_objects=(ped,))
  scene = build_cluster_scene(state)
  box = next(box for box in scene.vehicles if box.kind == "ped")
  assert box.longitudinal_m == pytest.approx(20.0)


def test_kind_vehicle_tints_make_people_and_motorcycles_stand_out() -> None:
  from cluster_renderer import KIND_VEHICLE_TINT

  assert KIND_VEHICLE_TINT["ped"] == (255, 200, 40)  # amber person
  assert KIND_VEHICLE_TINT["moto"] == (255, 140, 40)  # orange motorcycle, not the person's amber
  assert KIND_VEHICLE_TINT["truck"] == (255, 255, 255)  # truck as-is


# --- road overlays ------------------------------------------------------------------------------

def test_traffic_light_draws_stop_line_and_sign_on_red() -> None:
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  assert len(scene.road_overlays) == 8  # 1 stop line + 7 crosswalk stripes
  strip = scene.road_overlays[0]
  assert strip.color[:3] == (255, 255, 255)
  stop_y = render_scene_forward_m(35.0, state)  # the light minus the 5 m stop-line offset (4.5 m crosswalk + 0.35 m gap + 0.15 m end)
  assert min(point.y for point in (*strip.left, *strip.right)) == pytest.approx(stop_y - 0.25)
  assert max(point.y for point in (*strip.left, *strip.right)) == pytest.approx(stop_y + 0.25)
  assert scene.traffic_light_sign is not None
  assert scene.traffic_light_sign.red_on is True
  assert scene.traffic_light_sign.green_on is False
  assert scene.traffic_light_sign.position.y == pytest.approx(render_scene_forward_m(40.0, state))
  assert scene.traffic_light_sign.position.x == pytest.approx(3.6 * 0.75)


def test_traffic_light_draws_crosswalk_with_the_stop_line() -> None:
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  stop_y = render_scene_forward_m(35.0, state)
  cross_near_y = render_scene_forward_m(35.35, state)  # stop line + 0.35 m gap
  cross_far_y = render_scene_forward_m(39.85, state)  # the light minus 0.15 m
  stripes = scene.road_overlays[1:]
  assert len(stripes) == 7
  for stripe in stripes:
    assert stripe.color[:3] == (255, 255, 255)
    # each stripe runs along the road: ~1.0 m wide across, ~4.5 m deep along it (세로폭)
    assert max(point.y for point in (*stripe.left, *stripe.right)) == pytest.approx(cross_far_y)
    assert min(point.y for point in (*stripe.left, *stripe.right)) == pytest.approx(cross_near_y)
    assert max(point.x for point in (*stripe.left, *stripe.right)) - min(
      point.x for point in (*stripe.left, *stripe.right)
    ) == pytest.approx(1.0)
  # the stripes span the same 3-lane width as the speed-bump band, starting just past the stop line
  assert min(point.y for stripe in stripes for point in (*stripe.left, *stripe.right)) > stop_y
  assert max(point.x for stripe in stripes for point in (*stripe.left, *stripe.right)) == pytest.approx(5.0)
  assert min(point.x for stripe in stripes for point in (*stripe.left, *stripe.right)) == pytest.approx(-5.0)


def test_crosswalk_moves_with_the_stop_line() -> None:
  near = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  near_state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=near))
  near_scene = build_cluster_scene(near_state)
  far = NaviTrafficLightInfo(distance_m=55, red_on=True, meta=_navi_meta())
  far_state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=far))
  far_scene = build_cluster_scene(far_state)
  shift = render_scene_forward_m(55.0, far_state) - render_scene_forward_m(40.0, near_state)
  assert len(near_scene.road_overlays) == len(far_scene.road_overlays) == 8
  for near_strip, far_strip in zip(near_scene.road_overlays, far_scene.road_overlays):
    assert max(point.y for point in (*far_strip.left, *far_strip.right)) == pytest.approx(
      max(point.y for point in (*near_strip.left, *near_strip.right)) + shift
    )


def test_speed_bump_alone_draws_no_crosswalk() -> None:
  speed = NaviSpeedInfo(meta=_navi_meta(), current_kph=60.0, sdi_type=22, sdi_distance_m=60)
  state = _state(model_path=_model_path(), navi_live=_navi_live(speed=speed))
  scene = build_cluster_scene(state)
  # the amber bump band with its black hazard diagonals; the crosswalk needs a light
  assert scene.road_overlays[0].color[:3] == (244, 172, 54)
  assert len(scene.road_overlays) > 1
  assert all(strip.color[:3] == (18, 18, 20) for strip in scene.road_overlays[1:])


def test_traffic_light_sign_lights_green_on_straight() -> None:
  traffic = NaviTrafficLightInfo(distance_m=55, red_on=False, straight_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  assert scene.traffic_light_sign is not None
  assert scene.traffic_light_sign.red_on is False
  assert scene.traffic_light_sign.green_on is True


def test_speed_bump_draws_an_amber_strip_not_a_sign() -> None:
  speed = NaviSpeedInfo(meta=_navi_meta(), current_kph=60.0, sdi_type=22, sdi_distance_m=60)
  state = _state(model_path=_model_path(), navi_live=_navi_live(speed=speed))
  scene = build_cluster_scene(state)
  strip = scene.road_overlays[0]
  assert strip.color[:3] == (244, 172, 54)  # amber band across the road, never a speed-limit sign
  hazard = scene.road_overlays[1:]
  assert len(hazard) >= 6, "black hazard diagonals over the band"
  for stripe in hazard:
    assert stripe.color[:3] == (18, 18, 20)
    # clipped inside the band, above it so the pattern is not z-fought away
    assert min(point.y for point in (*stripe.left, *stripe.right)) >= render_scene_forward_m(60.0, state) - 1.8 - 1e-6
    assert max(point.y for point in (*stripe.left, *stripe.right)) <= render_scene_forward_m(60.0, state) + 1.8 + 1e-6
    assert all(point.z > strip.left[0].z for point in (*stripe.left, *stripe.right))
  middle = hazard[len(hazard) // 2]
  assert middle.left[-1].x > middle.left[0].x, "the stripe drifts sideways: a diagonal, not a bar"
  bump_y = render_scene_forward_m(60.0, state)
  assert min(point.y for point in (*strip.left, *strip.right)) == pytest.approx(bump_y - 1.8)
  assert max(point.y for point in (*strip.left, *strip.right)) == pytest.approx(bump_y + 1.8)
  assert max(point.x for point in (*strip.left, *strip.right)) - min(
    point.x for point in (*strip.left, *strip.right)
  ) == pytest.approx(3.6 * 3.0)


def test_secondary_sdi_speed_bump_is_used_when_primary_is_not_a_bump() -> None:
  speed = NaviSpeedInfo(
    meta=_navi_meta(), current_kph=60.0, sdi_type=26, sdi_distance_m=80,
    secondary_sdi_type=22, secondary_sdi_distance_m=45,
  )
  state = _state(model_path=_model_path(), navi_live=_navi_live(speed=speed))
  scene = build_cluster_scene(state)
  bump_y = render_scene_forward_m(45.0, state)
  strip = scene.road_overlays[0]
  assert strip.color[:3] == (244, 172, 54)
  assert len(scene.road_overlays) > 1, "hazard diagonals ride along"
  assert min(point.y for point in (*strip.left, *strip.right)) == pytest.approx(bump_y - 1.8)


def test_no_navi_data_draws_no_overlays_and_no_sign() -> None:
  state = _state(model_path=_model_path())
  scene = build_cluster_scene(state)
  assert scene.road_overlays == ()
  assert scene.traffic_light_sign is None


def test_traffic_light_beyond_the_model_path_is_not_drawn() -> None:
  traffic = NaviTrafficLightInfo(distance_m=200, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  assert scene.road_overlays == ()
  assert scene.traffic_light_sign is None


def test_overlays_need_a_model_path_to_place_them_on() -> None:
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  assert scene.road_overlays == ()
  assert scene.traffic_light_sign is None


# --- kind sprites -------------------------------------------------------------------------------

def test_kind_sprite_frames_are_real_world_sizes() -> None:
  width_m, height_m, ground_m = _kind_sprite_frame("ped")
  assert (width_m, height_m) == pytest.approx((0.725, 1.8))
  assert ground_m == pytest.approx(0.03125)
  width_m, height_m, _ = _kind_sprite_frame("moto")
  assert (width_m, height_m) == pytest.approx((0.725, 1.8625))
  width_m, height_m, ground_m = _kind_sprite_frame("truck")
  assert (width_m, height_m) == pytest.approx((2.5, 3.4375))
  assert ground_m == 0.0


def test_kind_sprite_frame_missing_raises() -> None:
  with pytest.raises(RuntimeError):
    _kind_sprite_frame("bicycle")  # the GM camera has no bicycle class


def test_kind_vehicle_billboard_is_drawn_at_its_real_size(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  texture = SimpleNamespace(width=58, height=144)
  monkeypatch.setattr(renderer, "_kind_vehicle_sprites", lambda: {"ped": (texture, 0.725, 1.8, 0.03125)})
  calls = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_billboard_pro", lambda *args: calls.append(args))
  box = vehicle_box(0.0, 30.0, 0.0, 3.6, (200, 200, 200), False, kind="ped")
  camera = SimpleNamespace()
  assert renderer._draw_kind_vehicle(box, camera) is True
  assert len(calls) == 1
  _cam, _tex, _src, _pos, _up, size, origin, _rot, _tint = calls[0]
  assert (size.x, size.y) == pytest.approx((0.725, 1.8))
  assert (origin.x, origin.y) == pytest.approx((0.3625, 0.03125))


def test_kind_vehicle_without_sprites_falls_back_to_the_car(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  monkeypatch.setattr(renderer, "_kind_vehicle_sprites", lambda: None)
  monkeypatch.setattr(renderer, "_vehicle_image_ready", lambda: False)
  monkeypatch.setattr(renderer, "_vehicle_model", None, raising=False)
  monkeypatch.setattr(renderer, "_uses_other_model", lambda _vehicle: False)
  drawn = []
  monkeypatch.setattr(renderer, "_draw_vehicle_marker", lambda vehicle: drawn.append(vehicle))
  box = vehicle_box(0.0, 30.0, 0.0, 3.6, (200, 200, 200), False, source="camera", kind="ped")
  renderer._draw_vehicle(box, SimpleNamespace())
  assert drawn == [box]


def test_traffic_light_hud_hidden_without_nav_light(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=None))
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == []


def test_traffic_light_hud_shows_yellow_without_nav_light(monkeypatch) -> None:
  # Camera-only yellow preparation: no nav light at all, yet the HUD must
  # show the yellow lamp so the driver sees why the car is slowing down.
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=None), signal_yellow_prepare=True)
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == [((), {"red_on": False, "green_on": False, "left_on": False, "yellow_on": True, "remain_s": None})]


def test_traffic_light_hud_yellow_wins_over_nav_red(monkeypatch) -> None:
  # The car is decelerating for the yellow the camera confirmed; the HUD
  # explains that, not the nav's possibly stale red.
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic), signal_yellow_prepare=True)
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == [((), {"red_on": False, "green_on": False, "left_on": False, "yellow_on": True, "remain_s": None})]


def test_traffic_light_hud_lights_only_the_yellow_lamp(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  circles = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda center, radius, color: circles.append((center, radius, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_triangle", lambda v1, v2, v3, color: None)
  monkeypatch.setattr(cluster_renderer.rl, "draw_line_ex", lambda start, end, thick, color: None)
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: None)
  renderer._draw_traffic_light_hud(red_on=False, green_on=False, yellow_on=True)
  lamps = [c for c in circles if c[1] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R)]
  assert len(lamps) == 3
  assert [c[0].x for c in lamps] == [855.0, 925.0, 1065.0]
  assert (lamps[0][2].r, lamps[0][2].g, lamps[0][2].b) == (60, 60, 60)
  assert (lamps[1][2].r, lamps[1][2].g, lamps[1][2].b) == (255, 200, 40)
  assert (lamps[2][2].r, lamps[2][2].g, lamps[2][2].b) == (60, 60, 60)
  glows = [c for c in circles if c[1] > cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R]
  assert len(glows) == 1
  assert glows[0][0].x == pytest.approx(925.0)


def test_traffic_light_hud_shows_red_when_nav_reports_red(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == [((), {"red_on": True, "green_on": False, "left_on": False, "remain_s": None})]


def test_traffic_light_hud_lights_only_the_red_lamp_on_red(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  circles = []
  housing = []
  triangles = []
  lines = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda center, radius, color: circles.append((center, radius, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_triangle", lambda v1, v2, v3, color: triangles.append((v1, v2, v3, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_line_ex", lambda start, end, thick, color: lines.append((start, end, thick, color)))
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: housing.append(args))
  renderer._draw_traffic_light_hud(red_on=True, green_on=False)
  # dark housing centred at the top centre of the screen, widened for the left-turn arrow
  assert len(housing) == 1
  assert housing[0][0] == pytest.approx(960.0 - 147.0)
  assert housing[0][1] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y - 42.0)
  lamps = [c for c in circles if c[1] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R)]
  assert len(lamps) == 3  # red, yellow, green in a row
  assert [c[0].x for c in lamps] == [855.0, 925.0, 1065.0]
  assert all(c[0].y == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y) for c in lamps)
  assert (lamps[0][2].r, lamps[0][2].g, lamps[0][2].b) == (255, 40, 40)
  assert (lamps[1][2].r, lamps[1][2].g, lamps[1][2].b) == (60, 60, 60)
  assert (lamps[2][2].r, lamps[2][2].g, lamps[2][2].b) == (60, 60, 60)
  # one glow behind the lit red lamp
  glows = [c for c in circles if c[1] > cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R]
  assert len(glows) == 1
  assert glows[0][0].x == pytest.approx(855.0)
  # the left-turn arrow sits inside the housing between yellow and green, dim when off
  assert len(triangles) == 1
  assert triangles[0][0].x == pytest.approx(971.0)  # tip points left
  assert (triangles[0][3].r, triangles[0][3].g, triangles[0][3].b) == (60, 60, 60)
  assert len(lines) == 1
  assert lines[0][0].x == pytest.approx(991.0)
  assert (lines[0][3].r, lines[0][3].g, lines[0][3].b) == (60, 60, 60)


def test_traffic_light_hud_lights_only_the_green_lamp_on_green(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  circles = []
  triangles = []
  lines = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda center, radius, color: circles.append((center, radius, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_triangle", lambda v1, v2, v3, color: triangles.append((v1, v2, v3, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_line_ex", lambda start, end, thick, color: lines.append((start, end, thick, color)))
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: None)
  renderer._draw_traffic_light_hud(red_on=False, green_on=True)
  lamps = [c for c in circles if c[1] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R)]
  assert len(lamps) == 3
  assert [c[0].x for c in lamps] == [855.0, 925.0, 1065.0]
  assert (lamps[0][2].r, lamps[0][2].g, lamps[0][2].b) == (60, 60, 60)
  assert (lamps[1][2].r, lamps[1][2].g, lamps[1][2].b) == (60, 60, 60)
  assert (lamps[2][2].r, lamps[2][2].g, lamps[2][2].b) == (40, 220, 80)
  glows = [c for c in circles if c[1] > cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R]
  assert len(glows) == 1
  assert glows[0][0].x == pytest.approx(1065.0)
  # left-turn arrow stays dim when the nav reports no left turn
  assert (triangles[0][3].r, triangles[0][3].g, triangles[0][3].b) == (60, 60, 60)
  assert (lines[0][3].r, lines[0][3].g, lines[0][3].b) == (60, 60, 60)


def test_traffic_light_hud_shows_left_arrow_when_nav_reports_left(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, left_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == [((), {"red_on": True, "green_on": False, "left_on": True, "remain_s": None})]


def test_traffic_light_hud_shows_left_arrow_from_countdown(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))
  traffic = NaviTrafficLightInfo(distance_m=40, left_s=12, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  renderer._draw_traffic_light_hud_for_state(state)
  assert calls == [((), {"red_on": False, "green_on": False, "left_on": True, "remain_s": 12})]


def test_traffic_light_hud_lights_the_left_arrow_on_left(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  circles = []
  triangles = []
  lines = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda center, radius, color: circles.append((center, radius, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_triangle", lambda v1, v2, v3, color: triangles.append((v1, v2, v3, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_line_ex", lambda start, end, thick, color: lines.append((start, end, thick, color)))
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: None)
  renderer._draw_traffic_light_hud(red_on=True, green_on=False, left_on=True)
  # the left-turn arrow sits inside the housing between yellow and green, lit green:
  # a green arrow only, no glow disc behind it
  assert len(triangles) == 1
  assert triangles[0][0].x == pytest.approx(971.0)  # tip points left
  assert triangles[0][0].y == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y)
  assert triangles[0][1].x == pytest.approx(991.0)  # head base, right of the tip
  assert triangles[0][1].y == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y + 18.0)
  assert triangles[0][2].y == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y - 18.0)
  assert (triangles[0][3].r, triangles[0][3].g, triangles[0][3].b) == (40, 220, 80)
  assert len(lines) == 1
  assert lines[0][0].x == pytest.approx(991.0)
  assert lines[0][1].x == pytest.approx(1017.0)
  assert lines[0][2] == pytest.approx(14.0)
  assert (lines[0][3].r, lines[0][3].g, lines[0][3].b) == (40, 220, 80)
  # one glow only: the lit red lamp — the arrow has no glow disc
  glows = [c for c in circles if c[1] > cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R]
  assert len(glows) == 1
  assert sorted(g[0].x for g in glows) == [855.0]


def test_traffic_light_hud_left_arrow_off_is_dim_with_no_glow(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  circles = []
  triangles = []
  lines = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda center, radius, color: circles.append((center, radius, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_triangle", lambda v1, v2, v3, color: triangles.append((v1, v2, v3, color)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_line_ex", lambda start, end, thick, color: lines.append((start, end, thick, color)))
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: None)
  renderer._draw_traffic_light_hud(red_on=True, green_on=False, left_on=False)
  # the unlit arrow is still drawn, dim grey like an unlit lamp
  assert len(triangles) == 1
  assert (triangles[0][3].r, triangles[0][3].g, triangles[0][3].b) == cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_OFF
  assert len(lines) == 1
  assert (lines[0][3].r, lines[0][3].g, lines[0][3].b) == cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_OFF
  # one glow only: the lit red lamp
  glows = [c for c in circles if c[1] > cluster_renderer.TRAFFIC_LIGHT_HUD_LAMP_R]
  assert len(glows) == 1
  assert sorted(g[0].x for g in glows) == [855.0]


def test_traffic_light_hud_countdown_uses_the_lit_lamp_time(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  calls = []
  monkeypatch.setattr(renderer, "_draw_traffic_light_hud", lambda *args, **kwargs: calls.append((args, kwargs)))

  def _remain(traffic):
    calls.clear()
    renderer._draw_traffic_light_hud_for_state(_state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic)))
    return calls[0][1]["remain_s"]

  # red only: the red wait
  assert _remain(NaviTrafficLightInfo(distance_m=40, red_on=True, red_s=15, meta=_navi_meta())) == 15
  # green only: the straight-green remaining time
  assert _remain(NaviTrafficLightInfo(distance_m=40, straight_on=True, straight_s=8, meta=_navi_meta())) == 8
  # red + left arrow: the left-turn time (the go signal), not the red wait
  assert _remain(NaviTrafficLightInfo(distance_m=40, red_on=True, red_s=20, left_on=True, left_s=5, meta=_navi_meta())) == 5
  # lit lamp but no remaining time: no countdown
  assert _remain(NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())) is None


def test_traffic_light_hud_draws_countdown_right_of_the_housing(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  texts = []
  monkeypatch.setattr(renderer, "_rounded_rect", lambda *args, **kwargs: None)
  monkeypatch.setattr(renderer, "_draw_left_turn_arrow", lambda *args, **kwargs: None)
  monkeypatch.setattr(renderer, "_draw_text", lambda *args, **kwargs: texts.append((args, kwargs)))
  monkeypatch.setattr(cluster_renderer.rl, "draw_circle_v", lambda *args: None)
  renderer._draw_traffic_light_hud(red_on=True, green_on=False, remain_s=12)
  assert len(texts) == 1
  (args, kwargs) = texts[0]
  assert args[0] == "12초"  # the number plus the unit
  # just right of the housing (housing right edge 960 + 147), centred on the lamps
  assert args[1] == pytest.approx(960.0 + 147.0 + cluster_renderer.TRAFFIC_LIGHT_HUD_REMAIN_GAP)
  assert args[2] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_CENTER_Y)
  assert args[3] == pytest.approx(cluster_renderer.TRAFFIC_LIGHT_HUD_REMAIN_SIZE)
  assert (args[4][0], args[4][1], args[4][2]) == (255, 40, 40)  # red, like the lit lamp
  assert kwargs.get("anchor") == "left"
  # no countdown, no text
  texts.clear()
  renderer._draw_traffic_light_hud(red_on=True, green_on=False)
  assert texts == []


def test_ego_vehicle_image_is_shrunk_and_tilted_with_the_path(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer._vehicle_image_textures = {
    "base": SimpleNamespace(width=899, height=1081),
    "bolt_base": SimpleNamespace(width=900, height=1000),
    "left": None, "right": None, "brake": None, "mirror_left": None, "mirror_right": None,
  }
  renderer._frame_signal_lights = (False, False)
  renderer._frame_brake_lit = False
  calls = []
  monkeypatch.setattr(cluster_renderer.rl, "draw_billboard_pro", lambda *args: calls.append(args))
  monkeypatch.setattr(cluster_renderer.rl, "Vector3", lambda x, y, z: SimpleNamespace(x=x, y=y, z=z))
  monkeypatch.setattr(cluster_renderer.rl, "Vector2", lambda x, y: SimpleNamespace(x=x, y=y))
  monkeypatch.setattr(cluster_renderer.rl, "Rectangle", lambda x, y, w, h: SimpleNamespace(x=x, y=y, width=w, height=h))
  camera = object()
  # the ego photo is shrunk to 0.85 so its front fits inside the lane lines
  ego = replace(
    vehicle_box(0.0, 4.0, 0.0, 3.6, (32, 89, 179), True, None, ego=True),
    billboard_rotation_deg=-5.0,
  )
  assert renderer._draw_vehicle_image(ego, camera) is True
  assert len(calls) == 1
  (_cam, _base, _src, _pos, _up, size, _origin, rotation, _tint) = calls[0]
  assert size.y == pytest.approx(1.35 * cluster_renderer.VEHICLE_IMAGE_HEIGHT_SCALE * cluster_renderer.EGO_VEHICLE_IMAGE_SCALE)
  assert size.x == pytest.approx(size.y / cluster_renderer.VEHICLE_IMAGE_ASPECT)
  assert rotation == pytest.approx(-5.0)
  # a surrounding car is drawn full size, upright
  calls.clear()
  other = vehicle_box(0.5, 20.0, 0.0, 3.6, (200, 200, 200), True, None)
  assert renderer._draw_vehicle_image(other, camera) is True
  assert len(calls) == 1
  (_cam, _base, _src, _pos, _up, size, _origin, rotation, _tint) = calls[0]
  assert size.y == pytest.approx(1.35 * cluster_renderer.VEHICLE_IMAGE_HEIGHT_SCALE)
  assert rotation == pytest.approx(0.0)


def test_draw_scene_draws_overlays(monkeypatch) -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer.profile_enabled = False
  traffic = NaviTrafficLightInfo(distance_m=40, red_on=True, meta=_navi_meta())
  state = _state(model_path=_model_path(), navi_live=_navi_live(traffic_light=traffic))
  scene = build_cluster_scene(state)
  strips = []
  monkeypatch.setattr(renderer, "_draw_strip", lambda strip: strips.append(strip))
  monkeypatch.setattr(renderer, "_draw_vehicle", lambda *_args: None)
  monkeypatch.setattr(renderer, "_draw_radar_point", lambda *_args: None)
  monkeypatch.setattr(renderer, "_world_view_shift_x", lambda _state: 0.0)
  monkeypatch.setattr(renderer, "_profile_start", lambda: None)
  monkeypatch.setattr(renderer, "_profile_add", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer.rl, "Camera3D", lambda *args: SimpleNamespace())
  monkeypatch.setattr(cluster_renderer.rl, "Vector3", lambda x, y, z: SimpleNamespace(x=x, y=y, z=z))
  monkeypatch.setattr(cluster_renderer.rl, "CameraProjection", SimpleNamespace(CAMERA_PERSPECTIVE=0))
  monkeypatch.setattr(cluster_renderer.rl, "begin_mode_3d", lambda _cam: None)
  monkeypatch.setattr(cluster_renderer.rl, "end_mode_3d", lambda: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_push_matrix", lambda: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_pop_matrix", lambda: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_translatef", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer.rl, "rl_viewport", lambda *_args: None)
  monkeypatch.setattr(cluster_renderer, "clean_ui_enabled", lambda: False)
  monkeypatch.setattr(renderer, "_draw_radar_point_labels", lambda *_args: None)
  monkeypatch.setattr(renderer, "_draw_vehicle_badges", lambda *_args: None)
  renderer._draw_scene(scene, state)
  assert scene.road_overlays[0] in strips


def test_shadow_kinds_relabel_only_cars_and_add_nothing() -> None:
  from cluster_models import VehicleClassDetection
  from cluster_scene import detected_vehicles_with_shadow_kinds
  from cluster_vehicle_class import FOCAL_FRAC, WIDTH_M

  def det(kind, forward, lateral):
    return VehicleClassDetection(kind, 0.5 + FOCAL_FRAC * lateral / forward,
                                 WIDTH_M[kind] / forward * FOCAL_FRAC, 0.9)

  lead = DetectedVehicle(label="L1", longitudinal_m=30.0, lateral_m=0.0, source="radarState")
  gm_moto = DetectedVehicle(label="M2", longitudinal_m=25.0, lateral_m=-3.6, source="modelV2.leadsV3", kind="moto")
  out = detected_vehicles_with_shadow_kinds(
    (lead, gm_moto), (det("truck", 30.0, 0.0), det("car", 25.0, -3.6), det("ped", 15.0, 3.6)))
  assert [v.kind for v in out] == ["truck", "moto"], "GM class wins; unmatched ped adds no vehicle"
  assert detected_vehicles_with_shadow_kinds((lead,), ()) == (lead,)


def test_kind_vehicle_sprite_cache_does_not_shadow_its_loader() -> None:
  renderer = object.__new__(ClusterUiRenderer)
  renderer._load_icon_texture = lambda path, label: object()
  first = renderer._kind_vehicle_sprites()
  assert first and set(first) == {"ped", "moto", "truck"}
  assert renderer._kind_vehicle_sprites() is first, "second frame must reuse the cache, not call it"
