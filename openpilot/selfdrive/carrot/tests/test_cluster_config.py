from pathlib import Path
import sys


CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

from cluster_config import (
  CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA,
  CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA,
  CLUSTER_PANEL_LAYOUT_DRIVING_LEFT,
  CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT,
  cluster_camera_view_is_road_camera,
  cluster_camera_view_prefers_wide,
  cluster_wide_camera_zoom_factor,
  normalize_cluster_camera_view_mode,
  normalize_cluster_panel_layout,
  normalize_cluster_screen_mode,
  resolved_usb_h264_bitrate,
)




def test_cluster_h264_auto_bitrate_preserves_per_frame_budget_through_60_fps():
  expected = {
    10: "2333k",
    20: "4667k",
    30: "7M",
    40: "9333k",
    50: "11667k",
    60: "14M",
  }
  assert {fps: resolved_usb_h264_bitrate("auto", fps, 30) for fps in expected} == expected
  assert resolved_usb_h264_bitrate("auto", 0, 30) == "7M"
  assert resolved_usb_h264_bitrate("12M", 60, 30) == "12M"


def test_retired_screen_modes_fall_back_to_default():
  # -1, 1, 2, 3, 5, 6, 7, 9 were retired 2026-12-17; only 0, 4, 8, 10 remain (11 and 12, HLV, came later).
  for retired in (-1, 1, 2, 3, 5, 6, 7, 9, "trip-report", "system", "3d-fullscreen", "navi", "layout2"):
    assert normalize_cluster_screen_mode(retired) == 0
  for kept in (0, 4, 8, 10, 11, 12):
    assert normalize_cluster_screen_mode(kept) == kept


def test_cluster_panel_layout_accepts_named_and_numeric_sides():
  assert normalize_cluster_panel_layout(0) == CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
  assert normalize_cluster_panel_layout("driving-left") == CLUSTER_PANEL_LAYOUT_DRIVING_LEFT
  assert normalize_cluster_panel_layout(1) == CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
  assert normalize_cluster_panel_layout("driving-right") == CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
  assert normalize_cluster_panel_layout("swap") == CLUSTER_PANEL_LAYOUT_DRIVING_RIGHT
  assert normalize_cluster_panel_layout("invalid") == CLUSTER_PANEL_LAYOUT_DRIVING_LEFT


def test_cluster_camera_view_modes_two_through_four_select_camera_sources():
  assert normalize_cluster_camera_view_mode("road-camera") == CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA
  assert normalize_cluster_camera_view_mode("wide-camera") == CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA
  assert normalize_cluster_camera_view_mode("auto-camera") == CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA
  assert all(cluster_camera_view_is_road_camera(mode) for mode in (2, 3, 4))
  assert not cluster_camera_view_is_road_camera(1)


def test_cluster_road_camera_auto_mode_has_speed_hysteresis():
  assert cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA, 20.0, False)
  assert not cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA, 45.0, False)
  assert cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA, 45.0, True)
  assert not cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_AUTO_CAMERA, 60.0, True)
  assert cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_WIDE_CAMERA, 100.0, False)
  assert not cluster_camera_view_prefers_wide(CLUSTER_CAMERA_VIEW_MODE_ROAD_CAMERA, 0.0, True)


def test_cluster_wide_camera_zoom_increases_smoothly_with_speed():
  factors = [cluster_wide_camera_zoom_factor(speed) for speed in (0.0, 18.0, 36.0, 54.0, 90.0)]
  assert factors == sorted(factors)
  assert factors[0] == 1.0
  assert factors[-1] == 1.55
