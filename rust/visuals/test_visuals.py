"""Differential tests. Run from the repository root after build.py."""
import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common import visuals
from openpilot.common.visuals import native_visuals
from openpilot.selfdrive.carrot.server.live_runtime.normalize import to_transport_safe
from openpilot.selfdrive.carrot.server.services import json_response
from openpilot.selfdrive.ui import road_markings
from openpilot.selfdrive.ui.onroad import path_geometry

native = pytest.importorskip("openpilot.common._carrot_visuals")
ROOT = Path(__file__).resolve().parents[2]


def test_component_selection(monkeypatch):
  monkeypatch.setenv("CARROT_RUST_VISUALS", "cluster,ui")
  assert native_visuals("ui") is native and native_visuals("web") is None
  monkeypatch.setenv("CARROT_RUST_VISUALS", "0")
  assert native_visuals("cluster") is None
  monkeypatch.setattr(visuals, "PREBUILT", ROOT / "missing.so")
  monkeypatch.setattr(native, "ABI", 0)
  monkeypatch.setenv("CARROT_RUST_VISUALS", "all")
  assert native_visuals("ui") is None


def test_display_samples(monkeypatch):
  rng = np.random.default_rng(158)
  for i in range(400):
    # Actual model lines are transposed, strided float32 arrays.
    line = rng.normal(size=(3, int(rng.integers(2, 90)))).astype(np.float32).T
    line[:, 0] = np.cumsum(np.abs(line[:, 0])) * 5 - 2
    if i % 11 == 0:
      line[1, 0] = line[0, 0]
    if i % 13 == 0:
      line[-1, 1] = np.nan
    if i % 17 == 0:
      line[-1, 0] = line[0, 0] - 1
    if i % 19 == 0:
      line = line.astype(np.float64)
    if i % 23 == 0:
      line[0, 0] = 5.2
    limit = rng.uniform(0, 150)
    samples = [float(line[0, 0]), float(line[-1, 0]), *rng.uniform(-4, 155, 50).tolist()]
    with monkeypatch.context() as m:
      m.setattr(path_geometry, "_native", None)
      m.setattr(road_markings, "_native", None)
      want = path_geometry.sample_path(line, samples)
      segments = road_markings.lane_dash_segments(line, limit)
    assert road_markings._native is path_geometry._native is native
    np.testing.assert_array_equal(want, path_geometry.sample_path(line, samples))
    actual = road_markings.lane_dash_segments(line, limit)
    for a, b in zip(segments, actual, strict=True):
      np.testing.assert_array_equal(a, b)


def test_c4_dash_projection():
  from openpilot.system.ui.lib import native_geometry
  rng = np.random.default_rng(584)
  clip = SimpleNamespace(x=0., y=0., width=1920., height=1080.)
  for i in range(128):
    line = rng.normal(size=(3, 33)).astype(np.float32).T
    line[:, 0] = np.linspace(0. if i % 2 else 1e-8, 110., len(line))
    transform = np.array([[960., -800., 0.], [500., 0., 800.], [1., 0., 0.]], dtype=np.float32)
    if i % 3:
      transform[:2] += rng.uniform(-80., 80., (2, 3))
    limit = float(rng.uniform(0., 110.))
    segments = road_markings.lane_dash_segments(line, limit)
    original = [native_geometry.project_ribbon(s, .05, 0., len(s) - 1, transform, clip) for s in segments]
    actual = road_markings.projected_dashes(line, limit, .05, transform, clip)
    for a, b in zip((s for s in original if s.size), actual, strict=True):
      np.testing.assert_array_equal(a, b)


def test_web_plain_and_special():
  assert json_response._native is native
  catalog = json.loads((ROOT / "openpilot/selfdrive/carrot_settings.json").read_text())
  for value in [catalog, {"메뉴": [None, True, False, 3, -0., 0.1, 1e-20, 1e60, '🛣️\n"\\']},
                {"a": (1, 2, -1, -2**63, 2**63 - 1)}]:
    result = json_response.read_response(value)
    assert result.content_type == 'application/json' and result.charset == 'utf-8'
    assert native.json_bytes(value) == result.body
    assert json.loads(result.body) == json.loads(json.dumps(value))
  for value in [b"abc", {"n": 2**72}, {"car": SimpleNamespace(raw=3)}, {1: "key"},
                {"a": {1, 2}}, np.arange(4), {"x": float("inf")}, {"lone": "\ud800"}]:
    assert native.json_bytes(value) is None
    response = json_response.read_response(value, normalize=to_transport_safe)
    assert json.loads(response.body) == json.loads(json.dumps(to_transport_safe(value)))
  cycle = []
  cycle.append(cycle)
  assert native.json_bytes(cycle) is None


def test_read_only_endpoints(monkeypatch):
  import asyncio
  from openpilot.selfdrive.carrot.server.features import params, settings, system
  data = {"ok": True, "settings": {"name": "한국어", "value": 123}}
  result = settings._compressed_json_response(data)
  assert result.body == native.json_bytes(data) and result.compression
  assert result.headers["Cache-Control"] == "no-store"
  sm = SimpleNamespace(last_snapshot={"meta": {"v": 2}, "runtime": {"params": {"unit": 1}}, "services": {}},
                       snapshot_age_ms=lambda: 25)
  request = SimpleNamespace(app={"realtime_broker": sm, "live_runtime_broker": sm}, query={})
  response = asyncio.run(system.api_live_runtime(request))
  assert response.status == 200 and json.loads(response.body)["runtime"] == sm.last_snapshot["runtime"]
  monkeypatch.setattr(params, "get_settings_cached", lambda: ({}, {}, {"X": {"default": 0}}, []))
  monkeypatch.setattr(params, "get_param_values", lambda names, defaults: {"X": 42})
  monkeypatch.setattr(params, "observe_param_values", lambda values, allowed: None)
  request.query = {"names": "X"}
  response = asyncio.run(params.api_params_bulk(request))
  assert response.body == native.json_bytes({"ok": True, "values": {"X": 42}})
  monkeypatch.setattr(json_response, "_native", None)
  assert json.loads(response.body) == json.loads(asyncio.run(params.api_params_bulk(request)).body)


@pytest.fixture
def cluster(monkeypatch):
  monkeypatch.syspath_prepend(str(ROOT / "openpilot/selfdrive/carrot/cluster"))
  import cluster_layout2 as layout
  import cluster_layout2_draw as draw
  import cluster_rust as adapter
  assert adapter._native is native
  return layout, draw, adapter


def scene(layout, bend=0.0012, travel=2.5):
  def line(offset):
    return tuple(layout.ModelPathPoint(float(x), offset + bend*x*x) for x in range(0, 96, 4))
  return layout.Layout2View(left_edge=line(-5.4), right_edge=line(5.4), path=line(0), path_opacity=0.87, travel_m=travel,
                            edges=((line(-5.4), 0.72), (line(5.4), 0.3)),
                            lanes=tuple((line(off), style, 0.95) for off, style in
                                        [(-5., 'solid'), (-1.8, 'broken'), (1.8, 'dashed'), (5., 'solid')]))


def test_every_hud_vertex_and_color(cluster, monkeypatch):
  layout, draw, adapter = cluster
  renderer = draw.Layout2DrawMixin()
  state = SimpleNamespace(model_path=())
  vertices = []
  color = None

  def set_color(*rgba):
    nonlocal color
    color = bytes(rgba)

  def capture(x, y):
    vertices.append((float(np.float32(x)), float(np.float32(y)), color))

  monkeypatch.setattr(draw, "_COLOR4UB", set_color)
  monkeypatch.setattr(draw, "_VERTEX2F", capture)
  monkeypatch.setattr(renderer, "_l2_begin", lambda *args: None)
  monkeypatch.setattr(draw.rl, "rl_end", lambda: None)
  monkeypatch.setattr(adapter, "prepare_beams", lambda *args: None)
  for i in range(18):
    view = scene(layout, (i-9)*0.0006, i*4.135-2) if i else layout.Layout2View()
    pal = layout.layout2_palette(i % 2 == 0)
    surface, lines = adapter.road_mesh(view, state.model_path, pal)
    vertices.clear()
    renderer._l2_road_surface(view, state, pal)
    assert vertices == surface.snapshot()
    vertices.clear()
    renderer._l2_road_lines(view, pal)
    assert vertices == lines.snapshot()
    for mode in (2, 3):
      vertices.clear()
      renderer._l2_ego_beams(mode, view)
      mesh = native.headlights(adapter._line(view.left_edge), adapter._line(view.right_edge),
                               draw.HEADLIGHT_BEAMS[mode], draw.HEADLIGHT)
      assert vertices == mesh.snapshot()


def test_same_atlas_positions(cluster, monkeypatch):
  _, draw, adapter = cluster
  rng = np.random.default_rng(123)
  for count in (1, 8, 50, 136):
    sizes = [tuple(map(int, row)) for row in rng.integers(1, 300, (count, 2))]
    actual = draw.sprite_atlas_layout(sizes)
    with monkeypatch.context() as m:
      m.setattr(adapter, "_native", None)
      assert actual == draw.sprite_atlas_layout(sizes)


@pytest.mark.skipif(os.environ.get('CLUSTER_RENDER_TESTS') != '1', reason='requires a working graphics context')
def test_same_rendered_pixels(cluster, monkeypatch):
  layout, draw, adapter = cluster
  rl = draw.rl
  rl.set_config_flags(rl.ConfigFlags.FLAG_WINDOW_HIDDEN)
  rl.init_window(960, 240, "HUD parity")
  target = None
  try:
    target = rl.load_render_texture(960, 240)
    renderer = draw.Layout2DrawMixin()
    renderer._l2_view = scene(layout)
    state = SimpleNamespace(model_path=())
    def render(module):
      with monkeypatch.context() as m:
        m.setattr(adapter, "_native", module)
        rl.begin_texture_mode(target)
        rl.clear_background(rl.BLACK)
        rl.rl_push_matrix()
        rl.rl_scalef(.5, .5, 1.)
        mesh = adapter.prepare(rl, renderer._l2_view, state, layout.DARK)
        assert bool(mesh) == bool(module)
        if mesh:
          mesh[0].draw(mesh[2])
        else:
          renderer._l2_road_surface(renderer._l2_view, state, layout.DARK)
        renderer._l2_ego_beams(2, renderer._l2_view)
        if mesh:
          mesh[1].draw(mesh[2])
        else:
          renderer._l2_road_lines(renderer._l2_view, layout.DARK)
        rl.rl_pop_matrix()
        rl.end_texture_mode()
        image = rl.load_image_from_texture(target.texture)
        try:
          return draw._l2_pixels(image).copy()
        finally:
          rl.unload_image(image)
    before = render(None)
    after = render(native)
    assert np.count_nonzero(before[:, :, :3]) > 10000
    np.testing.assert_array_equal(before, after)
  finally:
    if target is not None:
      rl.unload_render_texture(target)
    rl.close_window()
