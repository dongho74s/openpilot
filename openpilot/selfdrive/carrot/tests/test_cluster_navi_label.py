"""NAVI status label on the external monitor (cluster).

Only vehicle navigation (mode 3) shows a label, purple vNAVI
(VEHICLE_NAVI). The red external-navigation NAVI label was removed at
the owner's request (2026-12-12).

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


def test_navi_label_color_is_purple_for_vehicle_navigation():
  assert cluster_renderer.navi_label_color(3) == cluster_renderer.VEHICLE_NAVI


def test_center_clock_draws_no_navi_label_for_external_navigation():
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

  assert [c for c in calls if c[0] in ("NAVI", "vNAVI")] == []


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
