"""Exercise the production PythonProcess without importing device-only services."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import Mock  # noqa: TID251 - use pytest with stdlib call assertions

import pytest


@pytest.fixture
def factories():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definition = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'PythonProcess')
  default, spawned = Mock(), Mock()
  namespace = {'ManagerProcess': type('Base', (), {'proc': None, 'shutting_down': False}),
               'Process': default, 'get_context': Mock(return_value=SimpleNamespace(Process=spawned)),
               'launcher': Mock(), 'cloudlog': Mock()}
  exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace, default, spawned


@pytest.mark.parametrize('spawn', [False, True])
def test_start_uses_selected_context_and_does_not_duplicate_child(factories, spawn):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=spawn)
  process.start()
  process.start()
  selected, unused = (spawned, default) if spawn else (default, spawned)
  selected.assert_called_once_with(name='worker', target=ns['launcher'], args=('worker.module', 'worker'))
  selected.return_value.start.assert_called_once_with()
  unused.assert_not_called()
  if spawn:
    ns['get_context'].assert_called_once_with('forkserver')
  else:
    ns['get_context'].assert_not_called()


@pytest.mark.parametrize('late', [False, True])
def test_a_callable_spawn_is_asked_at_each_start(factories, late):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=lambda: late)
  process.start()
  selected, unused = (spawned, default) if late else (default, spawned)
  selected.assert_called_once_with(name='worker', target=ns['launcher'], args=('worker.module', 'worker'))
  unused.assert_not_called()


def spawn_keywords():
  path = Path(__file__).parents[1] / 'process_config.py'
  calls = [n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
           if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'PythonProcess']
  return {n.args[0].value: k.value for n in calls for k in n.keywords if k.arg == 'spawn'}


def test_deferred_and_restart_sensitive_services_select_spawn():
  always = {name for name, value in spawn_keywords().items() if isinstance(value, ast.Constant) and value.value is True}
  # joystickd and rc2_joystick start when the RC 2 switch is flipped, also in the middle of a drive
  assert {'signalcolord', 'carrot_man', 'xiaoge_data', 'joystickd', 'rc2_joystick'} <= always


def test_controlsd_spawns_only_after_an_rc2_switch_mid_drive():
  value = spawn_keywords()['controlsd']
  assert isinstance(value, ast.Lambda) and ast.unparse(value.body) == 'rc2_drive.switched_onroad'


@pytest.mark.parametrize('legacy_fork', [False, True])
def test_real_crash_restart_and_supervisor_responsiveness(tmp_path, legacy_fork):
  if legacy_fork and not hasattr(os, 'fork'):
    pytest.skip('fork comparison requires POSIX')
  probe = Path(__file__).with_name('process_lifecycle_probe.py')
  result = subprocess.run([sys.executable, str(probe), str(tmp_path), str(int(legacy_fork))],
                          capture_output=True, text=True, timeout=20)
  assert result.returncode == 0, result.stdout + result.stderr
  data = json.loads(result.stdout)
  assert data['pids'][0] != data['pids'][1]
  assert data['crash_exitcode'] != 0
  assert data['max_supervision_s'] < 2.0
  assert data['fork_callbacks'] == (2 if legacy_fork else 0)
  assert data['inherited_parent_state'] == [legacy_fork, legacy_fork]
  assert data['stopped']


def test_forkserver_preloads_spawned_daemons_and_freezes_even_when_an_import_fails():
  preload = Path(__file__).parents[1] / 'forkserver_preload.py'
  tree = ast.parse(preload.read_text(encoding='utf-8'))
  modules = ast.literal_eval(next(n.value for n in tree.body if isinstance(n, ast.Assign) and n.targets[0].id == 'MODULES'))
  config = ast.parse((Path(__file__).parents[1] / 'process_config.py').read_text(encoding='utf-8'))
  spawned = {n.args[1].value for n in ast.walk(config) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)
             and n.func.id == 'PythonProcess' and any(k.arg == 'spawn' and isinstance(k.value, ast.Constant)
                                                      and k.value.value is True for k in n.keywords)}
  assert modules[0] == 'openpilot.system.manager.manager'
  assert set(modules[1:]) <= spawned and 'openpilot.selfdrive.carrot.carrot_man' in modules

  code = "\n".join([
    'import gc, sys, types',
    'sys.modules["openpilot"] = types.ModuleType("openpilot")',
    f'src = open({str(preload)!r}).read().replace("\\npreload()\\n", "\\n")',
    'ns = {}',
    'exec(src, ns)',
    'print(ns["preload"](("json", "no_such_module_x")), gc.get_freeze_count() > 0)',
  ])
  result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=30)
  assert result.returncode == 0, result.stderr
  assert result.stdout.strip() == "['no_such_module_x'] True"
