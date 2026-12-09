"""NAVI status label colour on the external monitor (cluster).

External navigation (NOO, mode 4) shows a red NAVI label; vehicle
navigation (mode 3) stays purple (VEHICLE_NAVI).

Kept in its own file because test_cluster_display.py currently cannot be
collected on this checkout: it imports ClusterVehicleSlotsParamReader from
cluster/main.py, which no longer exports that name (pre-existing failure,
unrelated to the NAVI colour change).
"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace


CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER_DIR))

import cluster_renderer
from cluster_renderer import ClusterUiRenderer


def test_navi_label_color_is_red_for_external_navigation():
  # NOO (external navigation, mode 4) shows a red NAVI label; vehicle
  # navigation (mode 3) stays purple.
  assert cluster_renderer.navi_label_color(4) == cluster_renderer.RED
  assert cluster_renderer.navi_label_color(3) == cluster_renderer.VEHICLE_NAVI


def test_center_clock_draws_red_navi_label_for_external_navigation():
  renderer = ClusterUiRenderer(screen_mode=0, panel_layout=1)
  calls = []
  renderer._draw_text_with_stroke = lambda *args, **_kwargs: calls.append(args)

  state = SimpleNamespace(
    center_clock_text="",
    navi_dashboard=None,
    external_nav_active=True,
    vehicle_navi_available=False,
  )
  renderer._draw_center_clock(state)

  navi_calls = [c for c in calls if c[0] == "NAVI"]
  assert len(navi_calls) == 1
  assert navi_calls[0][4] == cluster_renderer.RED


def test_center_clock_keeps_purple_vnavi_label_for_vehicle_navigation():
  renderer = ClusterUiRenderer(screen_mode=0, panel_layout=1)
  calls = []
  renderer._draw_text_with_stroke = lambda *args, **_kwargs: calls.append(args)

  state = SimpleNamespace(
    center_clock_text="",
    navi_dashboard=None,
    external_nav_active=False,
    vehicle_navi_available=True,
  )
  renderer._draw_center_clock(state)

  vnavi_calls = [c for c in calls if c[0] == "vNAVI"]
  assert len(vnavi_calls) == 1
  assert vnavi_calls[0][4] == cluster_renderer.VEHICLE_NAVI
