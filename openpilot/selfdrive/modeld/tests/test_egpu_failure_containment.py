"""Exercise deadline, scheduling, and disposal boundaries without a GPU."""
import ast
import io
from pathlib import Path
import subprocess
import threading
import time
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.modeld import precompiled_runner as runner


@pytest.mark.parametrize('recovery', [False, True])
def test_partial_response_cannot_escape_the_inference_deadline(monkeypatch, tmp_path, recovery):
  model = object.__new__(runner.PrecompiledModelState)
  model.process = SimpleNamespace(stdout=SimpleNamespace(fileno=lambda: 9), pid=987654321)
  model.file = SimpleNamespace(name=str(tmp_path / 'shared'))
  model.recovery_cancel = threading.Event() if recovery else None
  clock = [0.]
  class Selector:
    def __enter__(self): return self
    def __exit__(self, *args): pass
    def register(self, *args): pass
    def select(self, timeout):
      clock[0] += timeout
      return [True]
  monkeypatch.setattr(runner.selectors, 'DefaultSelector', Selector)
  monkeypatch.setattr(runner.os, 'read', lambda *args: b'partial')
  monkeypatch.setattr(runner.time, 'monotonic', lambda: clock[0])
  try:
    with pytest.raises(TimeoutError, match='worker timed out'):
      model._receive(.2)
    assert .2 <= clock[0] <= .25
  finally:
    model.process = None


def test_uninterruptible_exit_does_not_block_fallback_or_allow_another_owner(tmp_path):
  exited, reaped = threading.Event(), threading.Event()
  class Process:
    stdin, stdout = io.BytesIO(), io.BytesIO()
    def poll(self): return 0 if exited.is_set() else None
    def kill(self): self.killed = True
    def wait(self, timeout=None):
      if timeout is not None:
        raise subprocess.TimeoutExpired('worker', timeout)
      exited.wait(5)
      reaped.set()
  process = Process()
  model = object.__new__(runner.PrecompiledModelState)
  model.process, model.views, model.shared, model.output = process, {}, None, None
  model.failed = True
  model.file = (tmp_path / 'shared').open('wb')
  try:
    started = time.monotonic()
    model.close()
    assert time.monotonic() - started < .5
    assert process.killed and process in runner._retiring_workers
    with pytest.raises(RuntimeError, match='still exiting'):
      runner.PrecompiledModelState(1344, 760, tmp_path / 'model.pkl')
  finally:
    exited.set()
    assert reaped.wait(2)
    deadline = time.monotonic() + 2
    while process in runner._retiring_workers and time.monotonic() < deadline:
      time.sleep(.001)
  assert process not in runner._retiring_workers


def test_fallback_handler_discards_failed_camera_before_internal_inference():
  # Execute the real handler in a two-frame loop, without importing modeld's
  # native camera/GPU stack. A same-frame internal run would fail this test.
  source = Path(runner.__file__).with_name('modeld.py').read_text()
  tree = ast.parse(source)
  handler = next(node for node in ast.walk(tree) if isinstance(node, ast.ExceptHandler)
                 and any(isinstance(child, ast.Constant) and child.value == 'eGPU model failed, falling back to internal GPU'
                         for child in ast.walk(node)))
  body = ast.parse('for frame in (1, 2):\n if frame == 1:\n  pass\n published.append(frame)\n').body[0]
  body.body[0].body = handler.body
  module = ast.fix_missing_locations(ast.Module(body=[body], type_ignores=[]))
  reset = []
  events = []
  internal = SimpleNamespace(reset=lambda: reset.append(True), run=lambda *a: pytest.fail('stale frame inference'))
  params = SimpleNamespace(get_bool=lambda _: True, put_bool=lambda *a: None)
  scope = {'params': params, 'small_model': internal, 'cloudlog': SimpleNamespace(exception=lambda *a: None),
           'log_event': lambda event, **fields: events.append((event, fields)),
           'queue_usbgpu_error_tmux': lambda *a: None, 'internal_needs_reset': True,
           'egpu_recovery': None, 'meta_main': SimpleNamespace(frame_id=41), 'published': []}
  exec(compile(module, '<modeld actual fallback>', 'exec'), scope)
  assert scope['published'] == [2] and scope['last_vipc_frame_id'] == 41
  assert scope['model'] is internal and reset == [True]
  assert events == [('retry_stopped', {'reason': 'background recovery unavailable', 'retry': False, 'active_model': 'internal'})]


def test_usb_wait_only_adapts_verified_runtime_and_yields(monkeypatch):
  import sys
  from openpilot.selfdrive.modeld import egpu_usb_wait as wait
  class AMD:
    sleep_timeout_ms = 200
    wait_timeout_ms = 30000
  class USB:
    def sleep(self, timeout): pass
  monkeypatch.setitem(sys.modules, 'tinygrad.runtime.ops_amd', SimpleNamespace(AMDDevice=AMD, USBIface=USB))
  old_sleep = USB.sleep
  assert not wait.configure_usb_wait({'runtime': {'sha256': 'unknown'}})
  assert USB.sleep is old_sleep and AMD.sleep_timeout_ms == 200
  sleeps = []
  monkeypatch.setattr(wait.time, 'sleep', sleeps.append)
  assert wait.configure_usb_wait({'runtime': {'sha256': wait.RUNTIME_SHA}})
  USB().sleep(AMD.sleep_timeout_ms)
  assert sleeps == [.0002] and AMD.sleep_timeout_ms == 1
  assert AMD.wait_timeout_ms == 30000


def test_stall_diagnostic_is_bounded_and_excludes_idle(monkeypatch):
  from openpilot.selfdrive.modeld import precompiled_worker as worker
  progress = SimpleNamespace(current=('output_read', 1, 0.))
  calls = []
  # Four distinct stalled frames, with an idle phase between the first two.
  states = iter([('idle', 2, 0.), ('output_read', 2, 0.), ('output_read', 3, 0.), ('output_read', 4, 0.), None])
  parent = [9]
  def sleep(_):
    state = next(states)
    if state is None:
      parent[0] = 1
    else:
      progress.current = state
  monkeypatch.setattr(worker.os, 'getppid', lambda: parent[0])
  monkeypatch.setattr(worker.os, '_exit', lambda _: None)
  monkeypatch.setattr(worker.time, 'monotonic', lambda: 1.)
  monkeypatch.setattr(worker.time, 'sleep', sleep)
  monkeypatch.setattr(worker.faulthandler, 'dump_traceback', lambda **kw: calls.append(kw))
  worker.watch_parent(9, progress)
  assert len(calls) == 3


def _worker_scheduling(monkeypatch, policy, priority, fail=False):
  from openpilot.selfdrive.modeld import precompiled_worker as worker
  calls = []
  monkeypatch.setattr(worker.sys, 'platform', 'linux')
  monkeypatch.setattr(worker.Path, 'iterdir', lambda p: iter([Path('10'), Path('11')]))
  monkeypatch.setattr(worker.os, 'sched_getscheduler', lambda tid: policy, raising=False)
  monkeypatch.setattr(worker.os, 'sched_getparam',
                      lambda tid: SimpleNamespace(sched_priority=priority), raising=False)
  monkeypatch.setattr(worker.os, 'sched_param', lambda p: SimpleNamespace(sched_priority=p), raising=False)
  def setscheduler(tid, pol, param):
    if fail:
      raise PermissionError('denied')
    calls.append((tid, pol, param.sched_priority))
  monkeypatch.setattr(worker.os, 'sched_setscheduler', setscheduler, raising=False)
  return worker, calls


def test_active_worker_demotes_inherited_modeld_priority_below_control(monkeypatch):
  import os
  worker, calls = _worker_scheduling(monkeypatch, os.SCHED_FIFO, 54)   # inherited from modeld
  assert worker.ACTIVE_WORKER_MAX_RT_PRIORITY < 51   # below plannerd/radard, hence below controlsd (53)
  assert worker.demote_inherited_realtime_priority()
  assert calls == [(10, os.SCHED_FIFO, worker.ACTIVE_WORKER_MAX_RT_PRIORITY),
                   (11, os.SCHED_FIFO, worker.ACTIVE_WORKER_MAX_RT_PRIORITY)]


@pytest.mark.parametrize('policy,priority', [(0, 0), (1, 50), (1, 5)])
def test_worker_scheduling_is_never_raised(monkeypatch, policy, priority):
  # SCHED_OTHER (background recovery / smoke test) and already-low realtime
  # workers keep their scheduling exactly as inherited.
  worker, calls = _worker_scheduling(monkeypatch, policy, priority)
  assert worker.demote_inherited_realtime_priority()
  assert calls == []


def test_worker_demotion_failure_is_reported_not_raised(monkeypatch):
  import os
  worker, _ = _worker_scheduling(monkeypatch, os.SCHED_FIFO, 54, fail=True)
  assert not worker.demote_inherited_realtime_priority()   # main() logs this and inference continues


def test_active_worker_affinity_excludes_control_core(monkeypatch):
  from openpilot.selfdrive.modeld import precompiled_worker as worker
  calls = []
  monkeypatch.setattr(worker.sys, 'platform', 'linux')
  monkeypatch.setattr(worker.os, 'cpu_count', lambda: 8)
  monkeypatch.setattr(worker.os, 'sched_setaffinity', lambda pid, cores: calls.append((pid, set(cores))), raising=False)
  assert worker.configure_active_worker_affinity()
  # Big cores for inference/USB wait, but never core 6 (controlsd/selfdrived/UI).
  assert calls == [(0, {4, 5, 7})]


def test_only_the_active_worker_is_demoted():
  from openpilot.selfdrive.modeld import precompiled_worker as worker
  source = Path(worker.__file__).read_text()
  # Background recovery already runs SCHED_OTHER on the little cores; the
  # demotion sits in the active-worker branch, before any thread is created.
  active = source.index('if not background_recovery:')
  assert active < source.index('demote_inherited_realtime_priority()') < source.index('threading.Thread')
