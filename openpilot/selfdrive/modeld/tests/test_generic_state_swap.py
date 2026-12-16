"""Recurrent state is double-buffered (upstream #39534): the model never writes next_state over the state it reads."""
import numpy as np
import pytest

from openpilot.selfdrive.modeld.generic_model_runtime import GenericModelRuntime
from openpilot.selfdrive.modeld.local_gpu_warp import LocalWarpRuntime


class Buf:
  def __init__(self, name):
    self.name = name
    self.value = np.zeros(3, np.float32)

  def numpy(self):
    return self.value

  def __repr__(self):
    return self.name


class Out:
  def numpy(self):
    return np.zeros(4, np.float32)


def make(cls):
  rt = cls.__new__(cls)
  rt.state_pairs = {'state_a': 'next_state_a', 'state_b': 'next_state_b'}
  rt.queues = {'state_a': Buf('a0'), 'state_b': Buf('b0'), 'desire': Buf('desire')}
  rt.outputs = {'outputs': Buf('outputs'), 'next_state_a': Buf('a1'), 'next_state_b': Buf('b1')}
  rt.calls = []

  def run_model(output_buffers, **inputs):
    rt.calls.append({name: (inputs[name], output_buffers[next_name]) for name, next_name in rt.state_pairs.items()})
  rt.run_model = run_model
  rt.copy_inputs = lambda: None
  rt.copy_outputs = Out
  rt.run_warp = lambda **kwargs: Buf('new_img')
  rt.frames = rt.transforms = None
  # LocalWarpRuntime.run prepares images on the host first.
  rt.prepare_images = lambda: np.zeros(4, np.uint8)
  rt.frames_offset = 4
  rt.compact = np.zeros(8, np.uint8)
  rt.raw = np.zeros(8, np.uint8)
  return rt


def check_alternates(rt):
  for _ in range(4):
    rt.run()
  for call in rt.calls:
    for read, written in call.values():
      assert read is not written
  # each call reads exactly what the previous call wrote
  for previous, current in zip(rt.calls, rt.calls[1:], strict=False):
    for name in rt.state_pairs:
      assert current[name][0] is previous[name][1]
      assert current[name][1] is previous[name][0]
  # inputs that are not recurrent state stay where they are
  assert rt.queues['desire'].name == 'desire'
  assert rt.outputs['outputs'].name == 'outputs'


def test_amd_warp_runtime_swaps_state_after_each_call():
  check_alternates(make(GenericModelRuntime))


def test_local_warp_runtime_swaps_state_after_each_call():
  check_alternates(make(LocalWarpRuntime))


def test_a_failed_call_does_not_advance_state():
  rt = make(GenericModelRuntime)

  def broken(**kwargs):
    raise RuntimeError('usb timeout')
  rt.run_model = broken
  def state(): return [(rt.queues[name], rt.outputs[next_name]) for name, next_name in rt.state_pairs.items()]
  before = state()
  try:
    rt.run()
  except RuntimeError:
    pass
  assert state() == before


def states(rt):
  return {name: rt.queues[name] for name in rt.state_pairs}


@pytest.mark.parametrize('cls', [GenericModelRuntime, LocalWarpRuntime])
def test_rollback_makes_the_state_the_rejected_call_read_current_again(cls):
  rt = make(cls)
  rt.init_recovery_state()
  rt.run()
  rt.save_recovery_state()
  good = states(rt)
  rt.run()  # rejected by OutputRecovery
  rejected = states(rt)
  rt.restore_recovery_state()
  assert states(rt) == good
  rt.run()
  # the call after the rollback reads the good state and writes over the rejected one
  for name in rt.state_pairs:
    assert rt.calls[-1][name] == (good[name], rejected[name])


def test_rollback_needs_exactly_one_call_since_the_last_good_one():
  rt = make(GenericModelRuntime)
  rt.init_recovery_state()
  rt.run()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()  # nothing validated yet
  rt.save_recovery_state()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()  # no call since: nothing to undo
  rt.run()
  rt.run()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()  # the saved state was already overwritten
  rt.save_recovery_state()
  rt.run()
  rt.restore_recovery_state()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()  # one rollback per good state


def test_a_non_finite_saved_state_is_never_restored():
  rt = make(GenericModelRuntime)
  rt.init_recovery_state()
  rt.run()
  rt.save_recovery_state()
  good = states(rt)
  rt.run()
  before = states(rt)
  good['state_b'].value[1] = np.nan
  with pytest.raises(ValueError, match='invalid eGPU recovery state'):
    rt.restore_recovery_state()
  assert states(rt) == before and states(rt) != good


def test_no_backup_copy_or_synchronize_per_frame():
  rt = make(GenericModelRuntime)
  rt.init_recovery_state()
  for _ in range(3):
    rt.run()
    rt.save_recovery_state()
  assert not hasattr(rt, 'recovery_state') and not hasattr(rt, '_save_recovery_state')
  assert not {'state_checkpoint_ms', 'state_checkpoint_cpu_ms'} & set(rt.last_timings)


@pytest.mark.parametrize('cls', [GenericModelRuntime, LocalWarpRuntime])
def test_a_call_that_raises_after_a_good_one_cannot_be_rolled_back(cls):
  rt = make(cls)
  rt.init_recovery_state()
  rt.run()
  rt.save_recovery_state()
  rt.run()
  rt.save_recovery_state()

  def broken(**kwargs):
    raise RuntimeError('usb timeout after writing the outputs')
  rt.run_model = broken
  with pytest.raises(RuntimeError):
    rt.run()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()


def test_rollback_is_refused_after_a_second_call_even_after_a_rollback():
  rt = make(GenericModelRuntime)
  rt.init_recovery_state()
  rt.run()
  rt.save_recovery_state()
  rt.run()
  rt.restore_recovery_state()
  rt.run()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()


def test_reset_between_the_good_call_and_the_rollback_cancels_it(monkeypatch):
  import sys
  import types
  fake = types.ModuleType('tinygrad')
  fake.Tensor = lambda value, device: types.SimpleNamespace(_buffer=lambda: value)
  fake.Device = {'AMD': types.SimpleNamespace(synchronize=lambda: None)}
  monkeypatch.setitem(sys.modules, 'tinygrad', fake)
  rt = make(GenericModelRuntime)
  rt.device, rt.specs = 'AMD', dict.fromkeys(rt.state_pairs, ((3,), np.float32, 'AMD'))
  for buf in list(rt.queues.values()) + list(rt.outputs.values()):
    buf.shape = (3,)
    buf._buffer = lambda buf=buf: types.SimpleNamespace(copy_from=lambda zeros, buf=buf: buf.value.__setitem__(slice(None), zeros))
  rt.init_recovery_state()
  rt.run()
  rt.save_recovery_state()
  rt.run()
  rt.reset_state()
  with pytest.raises(ValueError, match='no eGPU recovery state'):
    rt.restore_recovery_state()
