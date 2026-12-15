"""Exercise the real rate policy without creating an OpenGL window."""
import argparse
import ast
import sys
import types
from pathlib import Path

import pytest


def load_policy(monkeypatch, active=False, device=True):
  params = types.ModuleType('openpilot.common.params')
  state = {'active': active}
  params.Params = lambda: types.SimpleNamespace(get_bool=lambda key: state['active'])
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', params)
  path = Path(__file__).resolve().parents[1] / 'cluster/main.py'
  tree = ast.parse(path.read_text(encoding='utf8'))
  names = {'ClusterUsbFpsReader', 'resolved_usb_display_fps', 'resolved_h264_encoder_fps', 'resolve_usb_output_rate'}
  nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
  scope = {'argparse': argparse, 'TICI': device}
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), scope)
  return scope, state


@pytest.mark.parametrize('codec', ['h264', 'jpeg', 'png'])
@pytest.mark.parametrize('active,expected', [(False, 10), (True, 5)])
def test_device_live_rate_overrides_cli_and_old_environment(monkeypatch, codec, active, expected):
  monkeypatch.setenv('CLUSTER_AUTORUN_FPS', '60')
  scope, state = load_policy(monkeypatch, active)
  args = argparse.Namespace(fps=60, fps_from_cli=True, output='usb', input='live', usb_codec=codec,
                            usb_h264_fps=30, usb_display_fps=60)
  fps, source, reader, controller_fps, auto = scope['resolve_usb_output_rate'](args)
  assert fps == controller_fps == expected and auto
  assert scope['resolved_h264_encoder_fps'](fps, 30) == expected
  assert source == 'ClusterHudFps'
  state['active'] = not active
  assert reader.read() == (10 if active else 5)


def test_desktop_diagnostic_fps_stays_explicit(monkeypatch):
  scope, _ = load_policy(monkeypatch, device=False)
  args = argparse.Namespace(fps=30, fps_from_cli=True, output='usb', input='route', usb_codec='h264',
                            usb_h264_fps=20, usb_display_fps=0)
  fps, _, reader, controller, auto = scope['resolve_usb_output_rate'](args)
  assert (fps, reader, controller, auto) == (30, None, 0, False)


def test_missing_params_uses_ten_fps(monkeypatch):
  scope, _ = load_policy(monkeypatch)
  reader = scope['ClusterUsbFpsReader']()
  reader._params = None
  assert reader.read() == 10


@pytest.mark.parametrize('configured,limited', [(15, 10), (10, 10), (4, 4)])
def test_wifi_rate_allows_ten_fps_with_live_egpu_cap(monkeypatch, configured, limited):
  scope, state = load_policy(monkeypatch)
  reader = scope['ClusterUsbFpsReader'](configured, egpu_max_fps=10)
  assert reader.read() == configured
  state['active'] = True
  assert reader.read() == limited
  state['active'] = False
  assert reader.read() == configured


def load_param_policy(monkeypatch, fps, active=False):
  scope, state = load_policy(monkeypatch, active)
  value = {'fps': fps}

  def get_int(key):
    assert key == 'ClusterHudFps'
    if isinstance(value['fps'], Exception):
      raise value['fps']
    return value['fps']

  params = types.SimpleNamespace(get_bool=lambda key: state['active'], get_int=get_int)
  return scope, state, value, params


@pytest.mark.parametrize('stored,expected', [(20, 20), (5, 5), (30, 30), (45, 45), (60, 60), (61, 60),
                                             (2, 5), (0, 10), (-3, 10),
                                             (ValueError('unset'), 10)])
def test_carrot_web_hud_fps_sets_the_usb_rate(monkeypatch, stored, expected):
  scope, _, _, params = load_param_policy(monkeypatch, stored)
  reader = scope['ClusterUsbFpsReader'](fps_param=True)
  reader._params = params
  assert reader.read() == expected


def test_carrot_web_hud_fps_applies_live_and_egpu_still_caps_it(monkeypatch):
  scope, state, value, params = load_param_policy(monkeypatch, 20)
  reader = scope['ClusterUsbFpsReader'](fps_param=True)
  reader._params = params
  assert reader.read() == 20
  value['fps'] = 60
  assert reader.read() == 60
  state['active'] = True
  assert reader.read() == 5
  state['active'] = False
  assert reader.read() == 60
  value['fps'] = 7
  assert reader.read() == 7


@pytest.mark.parametrize('codec', ['h264', 'jpeg', 'png'])
@pytest.mark.parametrize('stored,active,expected', [(20, False, 20), (60, False, 60), (60, True, 5)])
def test_device_usb_output_starts_at_the_carrot_web_rate(monkeypatch, codec, stored, active, expected):
  scope, _, _, params = load_param_policy(monkeypatch, stored, active)
  monkeypatch.setattr(sys.modules['openpilot.common.params'], 'Params', lambda: params)
  args = argparse.Namespace(fps=10, fps_from_cli=True, output='usb', input='live', usb_codec=codec,
                            usb_h264_fps=30, usb_display_fps=10)
  fps, _, reader, display_fps, auto = scope['resolve_usb_output_rate'](args)
  assert fps == display_fps == expected and auto and reader.fps_param
  if codec == 'h264':
    assert scope['resolved_h264_encoder_fps'](fps, 30) == expected


def test_wifi_rate_ignores_the_usb_hud_fps_setting(monkeypatch):
  scope, _, _, params = load_param_policy(monkeypatch, 60)
  reader = scope['ClusterUsbFpsReader'](15, egpu_max_fps=10)
  reader._params = params
  assert reader.read() == 15


def test_setting_bounds_match_the_reader_and_params_default(monkeypatch):
  import json
  root = Path(__file__).resolve().parents[3]
  settings = json.loads((root / 'selfdrive/carrot_settings.json').read_text(encoding='utf8'))
  entry = next(p for p in settings['params'] if p['name'] == 'ClusterHudFps')
  assert (entry['min'], entry['max'], entry['default'], entry['unit']) == (5, 60, 10, 1)
  keys = (root / 'common/params_keys.h').read_text(encoding='utf8')
  assert '{"ClusterHudFps", {PERSISTENT, INT, "10"}}' in keys
  scope, _ = load_policy(monkeypatch)
  reader = scope['ClusterUsbFpsReader']()
  assert (reader.MIN_FPS, reader.MAX_FPS, reader.normal_fps) == (entry['min'], entry['max'], entry['default'])
