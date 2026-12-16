"""Exercise the production PythonProcess without importing device-only services."""
import ast
import json
import os
from pathlib import Path
import subprocess
import sys
from unittest.mock import Mock  # noqa: TID251 - use pytest with stdlib call assertions

import pytest


@pytest.fixture
def factories():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definition = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'PythonProcess')
  default, spawned = Mock(), Mock(return_value=(Mock(), None))
  namespace = {'ManagerProcess': type('Base', (), {'proc': None, 'shutting_down': False}),
               'Process': default, 'start_spawned': spawned, 'launcher': Mock(), 'cloudlog': Mock()}
  exec('import signal', namespace)
  exec(compile(ast.Module(body=[definition], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace, default, spawned


def check_started(ns, default, spawned, spawn):
  if spawn:
    spawned.assert_called_once_with('worker', ns['launcher'], ('worker.module', 'worker'))
    default.assert_not_called()
  else:
    default.assert_called_once_with(name='worker', target=ns['launcher'], args=('worker.module', 'worker'))
    default.return_value.start.assert_called_once_with()
    spawned.assert_not_called()


@pytest.mark.parametrize('spawn', [False, True])
def test_start_uses_selected_context_and_does_not_duplicate_child(factories, spawn):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=spawn)
  process.start()
  process.start()
  check_started(ns, default, spawned, spawn)


@pytest.mark.parametrize('late', [False, True])
def test_a_callable_spawn_is_asked_at_each_start(factories, late):
  ns, default, spawned = factories
  process = ns['PythonProcess']('worker', 'worker.module', lambda *_: True, spawn=lambda: late)
  process.start()
  check_started(ns, default, spawned, late)


@pytest.fixture
def helpers():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name in {'start_spawned', 'forkserver_usable',
                                                                                   '_start_bounded', '_kill_forkserver'})
          or (isinstance(n, ast.Assign) and ast.unparse(n.targets[0]) in ('_forkserver_ready', 'FORKSERVER_START_TIMEOUT_S'))]
  contexts = {'forkserver': Mock(), 'spawn': Mock()}
  for ctx in contexts.values():
    ctx.Process.return_value.pid = 7
  ns = {'get_context': lambda name: contexts[name], 'cloudlog': Mock(), 'Callable': object, 'Process': object,
        'process_identity': lambda pid: (pid, 1.0) if pid else None, '_forkserver_pid': lambda: None,
        'threading': __import__('threading'), 'os': os, 'signal': __import__('signal')}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  return ns, contexts


def test_spawned_daemons_use_the_forkserver_only_once_it_answered_and_while_it_lives(helpers):
  ns, ctx = helpers
  assert ns['start_spawned']('w', print, ()) == (ctx['spawn'].Process.return_value, None)   # not started: spawn
  ns['_forkserver_ready'] = True
  ns['_forkserver_pid'] = lambda: 5
  assert ns['start_spawned']('w', print, ()) == (ctx['forkserver'].Process.return_value, (7, 1.0))
  ns['_forkserver_pid'] = lambda: None   # the forkserver is gone
  assert ns['start_spawned']('w', print, ())[1] is None and ns['_forkserver_ready'] is False


def test_a_forkserver_failing_mid_start_does_not_take_the_manager_down(helpers):
  ns, ctx = helpers
  ns['_forkserver_ready'] = True
  ns['_forkserver_pid'] = lambda: 5
  ctx['forkserver'].Process.return_value.start.side_effect = EOFError
  assert ns['start_spawned']('w', print, ()) == (ctx['spawn'].Process.return_value, None)
  ctx['spawn'].Process.return_value.start.assert_called_once_with()
  assert ns['_forkserver_ready'] is False


def spawn_keywords():
  path = Path(__file__).parents[1] / 'process_config.py'
  calls = [n for n in ast.walk(ast.parse(path.read_text(encoding='utf-8')))
           if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == 'PythonProcess']
  return {n.args[0].value: k.value for n in calls for k in n.keywords if k.arg == 'spawn'}


def test_deferred_and_restart_sensitive_services_select_spawn():
  always = {name for name, value in spawn_keywords().items() if isinstance(value, ast.Constant) and value.value is True}
  # joystickd and rc2_joystick start when the RC 2 switch is flipped, also in the middle of a drive;
  # carrot_cluster when ClusterHud is turned on from Carrot Web (a mid-drive fork hung the manager, 2026-12-16)
  assert {'signalcolord', 'carrot_man', 'xiaoge_data', 'joystickd', 'rc2_joystick', 'carrot_cluster'} <= always


def test_controlsd_spawns_only_after_an_rc2_switch_mid_drive():
  value = spawn_keywords()['controlsd']
  assert isinstance(value, ast.Lambda) and ast.unparse(value.body) == 'rc2_drive.switched_onroad'


def run_probe(tmp_path, mode):
  probe = Path(__file__).with_name('process_lifecycle_probe.py')
  result = subprocess.run([sys.executable, str(probe), str(tmp_path), mode], capture_output=True, text=True, timeout=40)
  assert result.returncode == 0, result.stdout + result.stderr
  return json.loads(result.stdout.strip().splitlines()[-1])


@pytest.mark.parametrize('mode', ['spawn', 'fork', 'forkserver'])
def test_real_crash_restart_and_supervisor_responsiveness(tmp_path, mode):
  if mode == 'fork' and not hasattr(os, 'fork'):
    pytest.skip('fork comparison requires POSIX')
  data = run_probe(tmp_path, mode)
  assert data['pids'][0] != data['pids'][1]
  assert data['crash_exitcode'] != 0
  assert data['max_supervision_s'] < 2.0
  assert data['fork_callbacks'] == (2 if mode == 'fork' else 0)
  assert data['inherited_parent_state'] == [mode == 'fork'] * 2
  assert data['parents_are_server'] == [mode == 'forkserver'] * 2   # without start_forkserver: a fresh interpreter
  assert data['stopped']


def test_a_child_that_outlives_the_forkserver_is_killed_not_duplicated(tmp_path):
  data = run_probe(tmp_path, 'orphan')
  assert data['first_parent_was_server']
  assert data['alive'] == [data['second']]          # one copy runs: the orphan was killed
  assert data['second_parent'] == data['me']        # spawned, since the forkserver is gone
  assert data['ready'] is False
  assert [r[2] for r in data['reports']] == [255]   # reported once, as the exit code multiprocessing gave it


def test_a_forkserver_dying_while_a_stop_waits_does_not_leave_the_child_running(tmp_path):
  data = run_probe(tmp_path, 'stop_orphan')
  assert data['released'] and data['child_gone'] and data['stop_s'] < 4


def test_a_start_does_not_wait_for_good_on_a_forkserver_that_stopped_answering(tmp_path):
  data = run_probe(tmp_path, 'stuck')
  assert data['took'] < 5 and data['ident'] is None and data['alive']
  assert data['server_gone'] and data['parent'] == data['me'] and data['ready'] is False


def test_a_forkserver_that_does_not_answer_is_killed_and_daemons_spawn(tmp_path):
  hang = tmp_path / 'hang_preload.py'
  hang.write_text('import time\ntime.sleep(60)\n')
  code = "\n".join([
    'import sys, time, psutil',
    f'sys.path.insert(0, {str(Path(__file__).parent)!r})',
    'from process_lifecycle_probe import production, worker',
    f'ns, _ = production(__import__("pathlib").Path({str(Path(__file__).parents[1] / "process.py")!r}))',
    'ns["start_forkserver"](["hang_preload"])',
    't = time.monotonic()',
    'ok = ns["wait_forkserver"](1.5)',
    'waited = time.monotonic() - t',
    'server = ns["_forkserver_pid"]()',
    't = time.monotonic()',
    f'proc, ident = ns["start_spawned"]("w", worker, ({str(tmp_path)!r}, "w"))',
    'started = time.monotonic() - t',
    'time.sleep(0.5)',
    'alive = proc.is_alive()',
    'proc.kill(); proc.join(3)',
    'print(ok, waited < 5, ns["process_identity"](server) is None, ident, started < 2, alive)',
  ])
  env = dict(os.environ, PYTHONPATH=os.pathsep.join([str(tmp_path), os.environ.get('PYTHONPATH', '')]))
  result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=30, env=env)
  assert result.returncode == 0, result.stdout + result.stderr
  assert result.stdout.strip().splitlines()[-1] == 'False True True None True True'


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


def test_a_process_keeps_its_identity_when_the_wall_clock_is_set():
  # The comma sets its clock after the daemons start; a wall-clock start time would then no longer match
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  body = [n for n in tree.body if (isinstance(n, ast.FunctionDef) and n.name == 'process_identity')]
  ns = {'os': os, 'PROCFS': True, 'psutil': None}
  exec(compile(ast.Module(body=body, type_ignores=[]), str(path), 'exec'), ns)
  stat = {}

  def fake_open(name):
    from io import StringIO
    if name not in stat:
      raise FileNotFoundError(name)
    return StringIO(stat[name])
  ns['open'] = fake_open
  stat['/proc/42/stat'] = '42 (python3) S 1 42 42 0 -1 4194560 0 0 0 0 1 2 0 0 20 0 1 0 1234 0 0'
  assert ns['process_identity'](42) == (42, 1234.0)
  stat['/proc/42/stat'] = stat['/proc/42/stat'].replace(' S ', ' Z ')
  assert ns['process_identity'](42) is None
  assert ns['process_identity'](43) is None and ns['process_identity'](None) is None
