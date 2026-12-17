"""Crash-loop backoff in ensure_running(): repeated short-lived crashes back off
exponentially (cap 30 s), while a first crash, a crash after healthy uptime, and
an intentional stop all restart without delay.

The production definitions are extracted by AST, as in test_python_process_spawn,
so the test does not need the device-only imports of process.py."""
import ast
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture(scope="module")
def production():
  path = Path(__file__).parents[1] / 'process.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  definitions = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef))
                 and n.name in {'ManagerProcess', 'ensure_running', 'join_process'}]
  namespace = {'cloudlog': SimpleNamespace(info=lambda *_: None, error=lambda *_: None),
               'flush_crash_reports': lambda: None,
               'report_process_exit': lambda *args: None,
               'car': SimpleNamespace(CarParams=object), 'Params': object,
               'log': SimpleNamespace(ManagerState=SimpleNamespace(ProcessState=SimpleNamespace(new_message=SimpleNamespace)))}
  exec('import os, signal, time\nfrom abc import ABC, abstractmethod\n'
       'from collections.abc import Callable, ValuesView\nfrom multiprocessing import Process', namespace)
  exec(compile(ast.Module(body=definitions, type_ignores=[]), str(path), 'exec'), namespace)
  return namespace


@pytest.fixture()
def fake_process(production):
  class FakeProcess(production['ManagerProcess']):
    def __init__(self, name="fake", restart_if_crash=False):
      self.name = name
      self.restart_if_crash = restart_if_crash
      self.want = True
      self.should_run = lambda started, params, CP: self.want
      self.starts = 0

    def prepare(self):
      pass

    def signal(self, sig):
      # Never signal a real pid from a test; the fake process dies from it instead.
      if self.proc is not None and self.proc.exitcode is None:
        self.proc.exitcode = -int(sig)
        self.proc.is_alive = lambda: False

    def start(self):
      if self.proc is not None:
        return
      self.starts += 1
      proc = SimpleNamespace(exitcode=None, pid=1000 + self.starts, is_alive=lambda: True)
      proc.join = lambda: setattr(proc, "exitcode", -9)
      self.proc = proc
      self.shutting_down = False

    def crash(self, exitcode=1):
      self.proc.exitcode = exitcode
      self.proc.is_alive = lambda: False

  return FakeProcess


def run(production, p, now):
  return production['ensure_running']([p], True, now=now)


def test_first_start_and_first_crash_are_not_delayed(production, fake_process):
  p = fake_process()
  run(production, p, 0.)
  assert p.starts == 1
  p.crash()
  run(production, p, 1.)  # short uptime, but a single crash restarts immediately
  assert p.starts == 2
  assert p.crash_streak == 1


def test_repeated_crashes_back_off_exponentially_to_cap(production, fake_process):
  p = fake_process()
  now = 0.
  run(production, p, now)
  delays = []
  for _ in range(8):
    p.crash()
    run(production, p, now)  # crash noticed; restart may be backed off
    if p.proc is None:
      delays.append(p.restart_not_before - now)
      run(production, p, p.restart_not_before - 0.1)
      assert p.proc is None  # still backing off
      now = p.restart_not_before
      run(production, p, now)
    assert p.proc is not None
    now += 1.  # dies again after 1 s of uptime
  assert delays == [1., 2., 4., 8., 16., 30., 30.]


def test_healthy_uptime_resets_backoff(production, fake_process):
  p = fake_process()
  run(production, p, 0.)
  p.crash()
  run(production, p, 1.)
  p.crash()
  run(production, p, 2.)  # second short crash: 1 s backoff
  assert p.proc is None and p.crash_streak == 2
  run(production, p, 3.)
  assert p.proc is not None
  p.crash()
  run(production, p, 3. + p.CRASH_BACKOFF_HEALTHY_UPTIME_S)
  assert p.proc is not None  # restarted immediately
  assert p.crash_streak == 0


def test_intentional_stop_is_not_a_crash(production, fake_process):
  p = fake_process()
  run(production, p, 0.)
  p.crash()
  run(production, p, 1.)
  p.crash()
  run(production, p, 2.)
  assert p.crash_streak == 2
  run(production, p, 3.)
  p.want = False
  run(production, p, 4.)
  assert p.crash_streak == 0 and p.restart_not_before == 0.
  p.crash(exitcode=-2)  # exits from the intentional stop
  p.want = True
  run(production, p, 4.5)
  assert p.proc is not None  # no backoff after an intentional stop


def test_clean_exit_loop_also_backs_off(production, fake_process):
  p = fake_process()
  run(production, p, 0.)
  p.crash(exitcode=0)
  run(production, p, 1.)
  assert p.proc is not None
  p.crash(exitcode=0)
  run(production, p, 2.)
  assert p.proc is None  # second immediate clean exit is backed off


def test_restart_if_crash_zombie_backs_off(production, fake_process):
  p = fake_process(restart_if_crash=True)
  run(production, p, 0.)
  p.proc.is_alive = lambda: False  # dead, but no exitcode yet
  run(production, p, 1.)
  assert p.starts == 2  # first crash restarts immediately
  p.proc.is_alive = lambda: False
  run(production, p, 2.)
  assert p.starts == 2  # backed off instead of restarting
  assert p.crash_streak == 2
