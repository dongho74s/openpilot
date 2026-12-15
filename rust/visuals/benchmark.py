"""Offline A/B benchmark for the modified operations, without a device or live data."""
import argparse
import json
from pathlib import Path
from statistics import median
import sys
from time import thread_time_ns
from types import SimpleNamespace

import numpy as np

from openpilot.common import _carrot_visuals as native
from openpilot.selfdrive.carrot.server.live_runtime.normalize import to_transport_safe
from openpilot.selfdrive.carrot.server.services import json_response
from openpilot.selfdrive.ui import road_markings
from openpilot.selfdrive.ui.onroad import path_geometry
from openpilot.system.ui.lib import native_geometry

ROOT = Path(__file__).resolve().parents[2]


def measure(name, module, run, iterations):
  samples = [[], []]
  saved = module._native
  try:
    for i in range(10):
      for mode in (i % 2, 1 - i % 2):
        module._native = native if mode else None
        run()
        start = thread_time_ns()
        for _ in range(iterations):
          run()
        elapsed = thread_time_ns() - start
        if i:
          samples[mode].append(elapsed / (iterations * 1000))
  finally:
    module._native = saved
  before, after = map(median, samples)
  print(f"{name:32} {before:10.2f} {after:10.2f} {before/after:8.2f}x")


def hud():
  sys.path.insert(0, str(ROOT / "openpilot/selfdrive/carrot/cluster"))
  import cluster_layout2 as layout
  import cluster_layout2_draw as draw
  import cluster_rust as adapter
  rl = draw.rl
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(960, 240, "HUD offline comparison")
  try:
    target = rl.load_render_texture(960, 240)
    def line(offset):
      return tuple(layout.ModelPathPoint(float(x), offset + x*x*0.0012) for x in range(0, 96, 4))

    view = layout.Layout2View(left_edge=line(-5.4), right_edge=line(5.4), path=line(0), path_opacity=0.87, travel_m=2.5,
                             edges=((line(-5.4), .72), (line(5.4), .3)),
                             lanes=tuple((line(off), style, .95) for off, style in
                                         [(-5., 'solid'), (-1.8, 'broken'), (1.8, 'dashed'), (5., 'solid')]))
    state = SimpleNamespace(model_path=())
    renderer = draw.Layout2DrawMixin()
    assert adapter.prepare(rl, view, state, layout.DARK)
    def paint():
      rl.begin_texture_mode(target)
      rl.clear_background(rl.BLACK)
      rl.rl_push_matrix()
      rl.rl_scalef(.5, .5, 1.)
      mesh = adapter.prepare(rl, view, state, layout.DARK)
      if mesh:
        mesh[0].draw(mesh[2])
      else:
        renderer._l2_road_surface(view, state, layout.DARK)
      renderer._l2_ego_beams(2, view)
      if mesh:
        mesh[1].draw(mesh[2])
      else:
        renderer._l2_road_lines(view, layout.DARK)
      rl.rl_pop_matrix()
      rl.end_texture_mode()
    measure("HUD road, markings, headlights", adapter, paint, 18)
    frames = layout.load_sprite_meta(kind="truck").values()
    sizes = [(f.width, f.height) for f in frames]
    measure("HUD atlas placement, 68 bodies", adapter, lambda: draw.sprite_atlas_layout(sizes), 15)
    bodies = [w*h*4 for w, h in sizes]
    print(f"Atlas decoded body pixels, bytes: all={sum(bodies)}, largest={max(bodies)}")
  finally:
    rl.unload_render_texture(target)
    rl.close_window()


def full_frame():
  from dataclasses import replace
  import cluster_rust as adapter
  from cluster_models import LaneMarking, ModelPathPoint, SimulatorInput
  from cluster_renderer import ClusterUiRenderer
  from cluster_simulator import ClusterSimulator

  def curve(offset):
    return tuple(ModelPathPoint(float(x), offset + x*x*.0012) for x in range(0, 96, 4))

  state = replace(ClusterSimulator().update(SimulatorInput(), 0.05), speed_kph=70., display_speed_kph=70.,
                  cruise_display_state="engaged", cruise_kph=90, lfa_active=True, model_path=curve(0.), exterior_lamps=2,
                  left_road_edge_points=curve(-5.4), right_road_edge_points=curve(5.4),
                  lanes=tuple(LaneMarking(offset=0., style="dashed", visible=True, model_points=curve(v)) for v in (-1.8, 1.8)))
  renderer = ClusterUiRenderer()
  renderer.set_display_layout(3)
  renderer.set_theme_mode("dark")
  clock = [0.]
  renderer._l2_now = lambda: clock[0]
  renderer._l3_epoch = lambda: 1700000000.
  try:
    renderer.open(hidden=True)
    for _ in range(24):
      clock[0] += 0.1
      renderer.render_to_rgba_bytes(state)
    # Freeze transitions for both measurements. This includes GPU readback,
    # without image encoding, display transmission, or vehicle communication.
    def draw():
      with renderer.render_to_rgba_buffer(state) as (_, w, h):
        assert (w, h) == (1920, 480)

    before = adapter._native
    try:
      adapter._native = None
      reference = renderer.render_to_rgba_bytes(state)
      adapter._native = native
      result = renderer.render_to_rgba_bytes(state)
      assert not renderer._ambient_step_errors_logged
      assert result == reference, "RGBA mismatch"
      print(f"Layout 3 RGBA identical, {renderer._frame_supersample()}x supersampling")
    finally:
      adapter._native = before
    measure("Layout 3 full frame to RGBA", adapter, draw, 8)
    assert not renderer._ambient_step_errors_logged
  finally:
    renderer.close()


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("--gl", action="store_true", help="also measure HUD drawing in a hidden Raylib window")
  args = parser.parse_args()
  print("Median thread CPU microseconds per call, 9 alternating batches")
  print(f"Existing native UI geometry = {native_geometry.active()}")
  print(f"{'operation':32} {'original':>10} {'Rust':>10} {'ratio':>9}")
  catalog = json.loads((ROOT / "openpilot/selfdrive/carrot_settings.json").read_text())
  measure("Web settings JSON", json_response, lambda: json_response.read_response(catalog), 24)
  route = {"services": {"navRoute": {"coordinates": [{"latitude": i/50., "longitude": i/20.} for i in range(250)]}}}
  measure("Web route JSON with normalize", json_response,
          lambda: json_response.read_response(route, normalize=to_transport_safe), 80)
  x = np.linspace(-1., 100., 33, dtype=np.float32)
  line = np.array([x, np.sin(x * .1), x * .05]).T
  distances = np.linspace(2., 95., 34).tolist()
  measure("Main UI path sampling", path_geometry, lambda: path_geometry.sample_path(line, distances), 800)
  transform = np.array([[1080., -950., 0.], [540., 0., 950.], [1., 0., 0.]], dtype=np.float32)
  clip = SimpleNamespace(x=0., y=0., width=2160., height=1080.)
  def dashes():
    projected = road_markings.projected_dashes(line, 95., .05, transform, clip)
    if projected is not None:
      return projected
    parts = road_markings.lane_dash_segments(line, 95.)
    return [p for s in parts if (p := native_geometry.project_ribbon(s, .05, 0., len(s)-1, transform, clip)).size]
  measure("C4 dashed line incl. projection", road_markings, dashes, 200)
  if args.gl:
    hud()
    full_frame()


if __name__ == "__main__":
  main()
