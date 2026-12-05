from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.ui.mici.tests.test_vision_renderer import mici_modules as mici_modules
from openpilot.selfdrive.ui.tests.test_carrot_model_renderer_lane_visibility import model_renderer_module as model_renderer_module


@pytest.fixture
def path_renderer(mici_modules, monkeypatch):
  module, _ = mici_modules
  renderer = object.__new__(module.ModelRenderer)
  renderer._rect = module.rl.Rectangle(0, 0, 536, 240)
  renderer._path = module.ModelPoints(projected_points=np.ones((6, 2), dtype=np.float32))
  renderer._longitudinal_control = True
  renderer._experimental_mode = False
  renderer._blend_filter = SimpleNamespace(x=1.0, update=lambda value: None)
  renderer._display_clock = SimpleNamespace(update_filter=lambda filt, value: filt.update(value))
  state = SimpleNamespace(new_ui=True, status=module.UIStatus.DISENGAGED, lat_active=False)
  monkeypatch.setattr(module, 'ui_state', state)
  calls = []
  monkeypatch.setattr(module, 'draw_polygon', lambda _rect, points, color=None, gradient=None: calls.append((color, gradient)))
  sm = {'longitudinalPlan': SimpleNamespace(allowThrottle=True)}
  return module, renderer, state, calls, sm


@pytest.mark.parametrize('status', ['DISENGAGED', 'ENGAGED', 'OVERRIDE'])
@pytest.mark.parametrize('lat_active', [False, True])
def test_lateral_only_means_disengaged_and_steering(mici_modules, status, lat_active):
  module, _ = mici_modules
  assert module.lateral_only_path(getattr(module.UIStatus, status), lat_active) == (status == 'DISENGAGED' and lat_active)


@pytest.mark.parametrize('experimental', [False, True])
def test_disengaged_steering_path_is_grey(path_renderer, experimental):
  module, renderer, state, calls, sm = path_renderer
  renderer._experimental_mode = experimental
  state.lat_active = True
  renderer._draw_path(sm)
  assert len(calls) == 1
  color, gradient = calls[0]
  assert color is None and gradient.colors == module.LATERAL_ONLY_COLORS
  assert all(c.r == c.g == c.b for c in gradient.colors)  # grey


@pytest.mark.parametrize('status', ['ENGAGED', 'OVERRIDE'])
def test_engaged_path_is_unchanged(path_renderer, status):
  module, renderer, state, calls, sm = path_renderer
  state.status = getattr(module.UIStatus, status)
  state.lat_active = True
  renderer._draw_path(sm)
  assert len(calls) == 1 and calls[0][1] is not None
  assert calls[0][1].colors != module.LATERAL_ONLY_COLORS
