"""The cars around us (vehicle_class_shadow.py, display only) found on the comma's own GPU, about 5 times a second.

On the CPU a picture is looked at every 1 to 3 s: an oncoming car is gone before it is seen twice. While a USB eGPU
drives, the comma's GPU has only the driver monitoring left to do, and the small detector can run there.

Driving and driver monitoring come first. A signal detector on this GPU once took driver monitoring from 20 to 10 Hz
(docs/signal_dm_flicker_20261011.md), so this runs only when
- it is turned on (gpu_enabled), which needs a passed test on this very comma (tools/vehicle_gpu.sh test, parked in P):
  the same pictures with and without it, counting the pictures driving and driver monitoring miss;
- the eGPU drives. The moment it does not, the worker is stopped: the driving model needs this GPU then;
- neither misses pictures. When one does, the worker is stopped and the CPU finds the cars for the rest of the drive.

The worker is a process of its own, so stopping it gives the GPU and its memory back whatever it is doing. The compiled
network is made on this comma from the pinned model and bound to the tinygrad tree, the Python and the GPU it was made
with; it is never downloaded and never made while driving.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

from openpilot.selfdrive.carrot.vehicle_class_shadow import DIRECTORY, INPUT_SIZE, MODEL_NAME, requested, validate_artifact

ROWS = 256                    # input_height() of both road cameras, 1344x760 and 1928x1208
COMPILED, IDENTITY = 'yolox_nano.qcom.pkl', 'yolox_nano.qcom.json'
CHECK, STATE = 'gpu_check.json', 'gpu_state.json'
PERIOD_S = 0.2
GPU_SHARE = 0.25              # of the time at most
SERVICES = {'modelV2': 2, 'driverStateV2': 3}     # pictures of the last WINDOW_S that may be missed (20 a second come)
WINDOW_S = 3.0
SILENT_S = 0.7
CALM_S = 10.0                 # both have to run this long without a miss before the worker starts
WORKER_SILENT_S, WORKER_START_S = 3.0, 60.0
MEMORY_START_MB, MEMORY_STOP_MB, MEMORY_PREPARE_MB = 400, 200, 600
TEST_S, TEST_BASE_S = 30.0, 15.0
PREPARE_MAX_S = 900.0
MISSED_MORE = {'modelV2': 0.005, 'driverStateV2': 0.01}   # share of the pictures, more than without the worker
DM_MAX_S = 0.040              # its slowest twentieth: 50 ms would be a missed picture
MIN_HZ = 3.0


def _read(path):
  try:
    data = json.loads(Path(path).read_text())
    return data if isinstance(data, dict) else {}
  except (OSError, ValueError):
    return {}


def _write(path, data):
  path = Path(path)
  temporary = path.with_name(f'{path.name}.{os.getpid()}.tmp')
  temporary.write_text(json.dumps(data, ensure_ascii=False))
  temporary.replace(path)


def wanted(directory=DIRECTORY):
  """Turned on, and the test on this comma with this very compiled network was passed."""
  directory = Path(directory)
  try:
    if (directory / 'gpu_enabled').read_text().strip() != '1':
      return False
  except OSError:
    return False
  check, made = _read(directory / CHECK), _read(directory / IDENTITY)
  return check.get('ok') is True and bool(made.get('compiled_sha256')) and check.get('compiled_sha256') == made['compiled_sha256']


def memory_mb():
  for line in Path('/proc/meminfo').read_text().splitlines():
    if line.startswith('MemAvailable:'):
      return int(line.split()[1]) // 1024
  return 0


def may_use_gpu(params):
  """The eGPU drives, and nothing else is about to need the comma's GPU."""
  return (params.get_bool('UsbGpuActive') and
          not any(params.get_bool(key) for key in ('UsbGpuLoading', 'InternalModelSwitching', 'IsDriverViewEnabled')))


def delay(work_wall, work_cpu, gpu_s):
  """5 Hz at most, a third of one CPU and GPU_SHARE of the GPU at most."""
  return max(0.02, PERIOD_S - work_wall, 2 * work_cpu, gpu_s * (1 / GPU_SHARE - 1))


class Missed:
  """Which pictures driving and driver monitoring did not get done lately."""
  def __init__(self):
    self.heard = {name: [] for name in SERVICES}      # (time, frame id)
    self.ever = set()

  def hear(self, name, frame_id, now):
    heard = self.heard[name]
    if heard and frame_id <= heard[-1][1]:
      heard.clear()                                   # the cameras were started again
    heard.append((now, frame_id))
    self.ever.add(name)
    while now - heard[0][0] > WINDOW_S:
      heard.pop(0)

  def trouble(self, now):
    """None, or what is wrong."""
    if 'modelV2' not in self.ever:
      return 'modelV2 silent'
    for name in sorted(self.ever):
      heard = self.heard[name]
      if not heard or now - heard[-1][0] > SILENT_S:
        return f'{name} silent'
      missed = heard[-1][1] - heard[0][1] + 1 - len(heard)
      if missed > SERVICES[name]:
        return f'{name} missed {missed}'
    return None


class Listener:
  """Every modelV2 and driverStateV2, none conflated away."""
  def __init__(self):
    from openpilot.cereal import messaging
    self.messaging = messaging
    self.socks = {name: messaging.sub_sock(name, conflate=False) for name in SERVICES}

  def take(self):
    for name, sock in self.socks.items():
      for event in self.messaging.drain_sock(sock):
        one = getattr(event, name)
        yield name, int(one.frameId), float(one.modelExecutionTime)


class GpuNet:
  """Stands in for the cv2.dnn network in vehicle_class_shadow.detect. Owns its process: tinygrad's device is global."""
  def __init__(self, directory):
    directory = Path(directory)
    made = _read(directory / IDENTITY)
    data = (directory / COMPILED).read_bytes()
    if made != identity(directory, data):
      raise ValueError('the compiled vehicle detector belongs to another version; test again')
    import pickle
    self.forward_jit = pickle.loads(data)       # made on this comma (prepare), never downloaded
    self.input, self.busy_s = None, 0.0

  def setInput(self, blob):
    import numpy as np
    from tinygrad import Tensor
    blob = np.ascontiguousarray(blob, dtype=np.float32)
    if blob.shape != (1, 3, ROWS, INPUT_SIZE):
      raise ValueError(f'unexpected detector input {blob.shape}')
    self.start = time.monotonic()
    if self.input is None:
      self.input = Tensor(blob).realize()
    else:
      self.input.assign(blob).realize()

  def forward(self):
    out = self.forward_jit(self.input).numpy()
    self.busy_s = time.monotonic() - self.start
    return out


def set_flags():
  from tools.signal_analysis.neural_signal import QCOM_FLAGS  # noqa: TID251 - at the repository's root, as signal_neural_shadow
  if 'tinygrad' in sys.modules:
    raise RuntimeError('the GPU flags come too late')
  os.environ.update(QCOM_FLAGS)


def identity(directory, compiled):
  from tools.signal_analysis.neural_signal import qcom_runtime_identity  # noqa: TID251 - at the repository's root, as signal_neural_shadow
  return {'version': 1, 'rows': ROWS, 'runtime': qcom_runtime_identity(), 'compiled_sha256': hashlib.sha256(compiled).hexdigest(),
          'model_sha256': hashlib.sha256((Path(directory) / MODEL_NAME).read_bytes()).hexdigest()}


def build(path):
  """The network as a jit of one (1, 3, ROWS, INPUT_SIZE) float input."""
  from dataclasses import replace
  from tinygrad import TinyJit
  from tinygrad.nn.onnx import OnnxRunner
  runner = OnnxRunner(str(path))
  (name, spec), = runner.graph_inputs.items()
  runner.graph_inputs[name] = replace(spec, shape=(1, 3, ROWS, INPUT_SIZE))     # convolutions only: any multiple of 32 does

  def forward(x):
    return next(iter(runner({name: x}).values())).realize()
  return TinyJit(forward, prune=True)


def samples(count=4):
  """Smooth random pictures: the two networks have to agree on anything."""
  import cv2
  import numpy as np
  rng = np.random.default_rng(0)
  return [cv2.resize(rng.integers(0, 255, (16 * (k + 1), 26 * (k + 1), 3), np.uint8), (INPUT_SIZE, ROWS)).astype(np.float32).transpose(2, 0, 1)[None]
          for k in range(count)]


def prepare(directory=DIRECTORY):
  """Compile the detector for this GPU and compare it with the CPU's. Some minutes."""
  import pickle
  import cv2
  import numpy as np
  from tinygrad import Tensor
  path = validate_artifact(directory)
  cv2.setNumThreads(1)
  net = cv2.dnn.readNetFromONNX(str(path))
  jit = build(path)
  for blob in samples():
    net.setInput(blob)
    cpu, gpu = net.forward(), jit(Tensor(blob).realize()).numpy()
    if gpu.shape != cpu.shape or not np.allclose(gpu, cpu, rtol=5e-3, atol=5e-3):
      raise ValueError('the GPU finds something else than the CPU')
  data = pickle.dumps(jit)
  directory = Path(directory)
  (directory / CHECK).unlink(missing_ok=True)
  temporary = directory / (COMPILED + '.tmp')
  temporary.write_bytes(data)
  temporary.replace(directory / COMPILED)
  _write(directory / IDENTITY, identity(directory, data))


def _die_with_parent():
  import ctypes
  ctypes.CDLL(None).prctl(1, signal.SIGKILL)      # PR_SET_PDEATHSIG


def _worker(directory):
  _die_with_parent()
  signal.signal(signal.SIGTERM, signal.SIG_DFL)
  signal.signal(signal.SIGINT, signal.SIG_DFL)
  set_flags()
  from openpilot.selfdrive.carrot.vehicle_class_shadow import run
  run(directory, backend='gpu')


def _cpu_worker(directory):
  _die_with_parent()
  signal.signal(signal.SIGTERM, signal.SIG_DFL)
  signal.signal(signal.SIGINT, signal.SIG_DFL)
  from openpilot.selfdrive.carrot.vehicle_class_shadow import run
  run(directory)


def _prepare_worker(directory):
  _die_with_parent()
  from openpilot.selfdrive.modeld.signal_color_shadow import configure_worker_scheduling
  configure_worker_scheduling()
  set_flags()
  prepare(directory)


class Child:
  def __init__(self, target, directory):
    import multiprocessing
    self.process = multiprocessing.get_context('spawn').Process(target=target, args=(str(directory),), daemon=True)
    self.process.start()
    self.started = time.monotonic()

  def alive(self):
    return self.process.exitcode is None

  def stop(self):
    for end in (self.process.terminate, self.process.kill):
      if self.process.is_alive():
        end()
        self.process.join(1)
    if self.process.is_alive():
      raise RuntimeError('the vehicle detector did not stop')


def finding_since(directory, start):
  """Seconds since the worker last told of a picture, or None before its first."""
  recorded = _read(Path(directory) / 'latest.json').get('recorded_monotonic_ns')
  if not isinstance(recorded, int) or recorded / 1e9 < start:
    return None
  return time.monotonic() - recorded / 1e9


class Judge:
  """GPU or CPU, decided ten times a second. Once the GPU gave trouble it is the CPU until the next drive."""
  def __init__(self, dm_tested):
    self.dm_tested = dm_tested
    self.calm_since = None
    self.given_up = None

  def choose(self, now, on_gpu, allowed, trouble, memory, dm_runs, worker_fault=None):
    if self.given_up:
      return 'cpu'
    if on_gpu:
      if not allowed:                         # not its fault; it may come back
        self.calm_since = None
        return 'cpu'
      if memory < MEMORY_STOP_MB:
        self.given_up = f'memory {memory} MB'
      else:
        self.given_up = worker_fault or trouble
      if dm_runs and not self.dm_tested:
        self.given_up = 'tested without driver monitoring'
      return 'cpu' if self.given_up else 'gpu'
    if not allowed or trouble or memory < MEMORY_START_MB or dm_runs and not self.dm_tested:
      self.calm_since = None
      return 'cpu'
    if self.calm_since is None:
      self.calm_since = now
    return 'gpu' if now - self.calm_since >= CALM_S else 'cpu'


def supervise(directory=DIRECTORY, duration=None):
  """Runs the GPU worker or the CPU one, never both, while this is wanted."""
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  directory = Path(directory)
  params, listener, missed = Params(), Listener(), Missed()
  judge = Judge(bool(_read(directory / CHECK).get('dm')))
  child, mode, start = None, None, time.monotonic()

  def leave(_signum, _frame):
    raise SystemExit(0)
  previous = {number: signal.signal(number, leave) for number in (signal.SIGTERM, signal.SIGINT)}
  try:
    while requested(directory) and wanted(directory) and (duration is None or time.monotonic() - start < duration):
      now = time.monotonic()
      for name, frame_id, _took in listener.take():
        missed.hear(name, frame_id, now)
      fault = None
      if mode == 'gpu':
        quiet = finding_since(directory, child.started)
        if not child.alive():
          fault = f'worker ended: {child.process.exitcode}'
        elif quiet is None and now - child.started > WORKER_START_S or quiet is not None and quiet > WORKER_SILENT_S:
          fault = 'worker silent'
      choice = judge.choose(now, mode == 'gpu', may_use_gpu(params), missed.trouble(now), memory_mb(), 'driverStateV2' in missed.ever, fault)
      if choice != mode:
        if child is not None:
          child.stop()
        child, mode = Child(_worker if choice == 'gpu' else _cpu_worker, directory), choice
        _write(directory / STATE, {'mode': mode, 'given_up': judge.given_up, 'monotonic_s': now})
        cloudlog.event('vehicleClassBackend', backend=mode, given_up=judge.given_up, display_only=True)
      elif mode == 'cpu' and not child.alive():
        raise RuntimeError(f'vehicle detector ended: {child.process.exitcode}')
      time.sleep(0.1)
  finally:
    for number in previous:                   # a second signal must not keep the worker from being stopped
      signal.signal(number, signal.SIG_IGN)
    if child is not None:
      child.stop()
    for number, handler in previous.items():
      signal.signal(number, handler)


# --- the test, parked in P with the eGPU driving ---

def summary(heard):
  """{service: pictures, share missed, usual and slowest time} of [(name, frame id, seconds)]."""
  out = {}
  for name in SERVICES:
    ids = [frame_id for one, frame_id, _took in heard if one == name]
    took = sorted(t for one, _id, t in heard if one == name)
    if len(ids) > 1:
      span = max(ids) - min(ids) + 1
      out[name] = {'pictures': len(ids), 'missed': 1 - len(ids) / span, 'mean_s': sum(took) / len(took),
                   'p95_s': took[min(len(took) - 1, math.ceil(0.95 * len(took)) - 1)]}
  return out


def verdict(base, load, hz):
  """What speaks against it, [] when nothing does."""
  reasons = []
  if 'modelV2' not in base or 'modelV2' not in load:
    return ['운전 모델이 돌고 있지 않아요']
  if set(base) != set(load):
    return ['시험 중에 운전자 감시가 켜지거나 꺼졌어요']
  for name, label in (('modelV2', '운전 모델이'), ('driverStateV2', '운전자 감시가')):
    if name in base and load[name]['missed'] > base[name]['missed'] + MISSED_MORE[name]:
      reasons.append(f"{label} 사진을 놓쳐요 ({base[name]['missed']:.1%} → {load[name]['missed']:.1%})")
  if 'driverStateV2' in load and load['driverStateV2']['p95_s'] > DM_MAX_S:
    reasons.append(f"운전자 감시가 느려져요 ({load['driverStateV2']['p95_s'] * 1000:.0f}ms)")
  if hz < MIN_HZ:
    reasons.append(f'차 찾기가 충분히 빠르지 않아요 (1초에 {hz:.1f}번)')
  return reasons


class Moved(Exception):
  pass


def _watch(seconds, listener, child=None, folder=None):
  """What both said during that time, and the pictures the worker did. Ends at once when the car leaves P."""
  from openpilot.system.manager.parked import parked_fresh
  heard, done, end = [], {}, time.monotonic() + seconds
  for _ in listener.take():
    pass
  while time.monotonic() < end:
    if not parked_fresh():
      raise Moved
    heard += listener.take()
    if child is not None:
      if not child.alive():
        raise RuntimeError(f'차 찾기가 멈췄어요 ({child.process.exitcode})')
      record = _read(Path(folder) / 'latest.json')
      if record:
        done[record['frame_id'], record['camera']] = record
    time.sleep(0.05)
  return heard, list(done.values())


def test(directory=DIRECTORY):
  import tempfile
  from openpilot.common.params import Params
  from openpilot.system.manager.parked import parked_fresh
  directory, params = Path(directory), Params()
  validate_artifact(directory)
  if not parked_fresh():
    raise SystemExit('시동을 켜고 P단에 둔 뒤 다시 해 주세요.')
  if not may_use_gpu(params):
    raise SystemExit('eGPU가 아직 운전 모델을 맡고 있지 않아요. eGPU가 켜진 뒤 다시 해 주세요.')
  try:
    usable = _read(directory / IDENTITY) == identity(directory, (directory / COMPILED).read_bytes())
  except OSError:
    usable = False
  if not usable:
    if memory_mb() < MEMORY_PREPARE_MB:
      raise SystemExit(f'메모리가 모자라요 ({memory_mb()}MB 남음). 재부팅하고 다시 해 주세요.')
    print('1/3 콤마 GPU용으로 모델을 준비해요. 몇 분 걸려요. P단에 그대로 두세요.', flush=True)
    child = Child(_prepare_worker, directory)
    try:
      while child.alive():
        if not parked_fresh():
          raise Moved
        if memory_mb() < MEMORY_STOP_MB:
          raise SystemExit('메모리가 모자라서 멈췄어요.')
        if time.monotonic() - child.started > PREPARE_MAX_S:
          raise SystemExit('준비가 너무 오래 걸려서 멈췄어요.')
        time.sleep(0.2)
    finally:
      child.stop()
    if child.process.exitcode:
      raise SystemExit('준비하지 못했어요. 위에 나온 오류를 보내 주세요.')
    time.sleep(5)
  listener = Listener()
  print(f'2/3 지금 상태를 {TEST_BASE_S:.0f}초 재요.', flush=True)
  base = summary(_watch(TEST_BASE_S, listener)[0])
  print(f'3/3 콤마 GPU로 차를 찾으면서 {TEST_S:.0f}초 재요.', flush=True)
  with tempfile.TemporaryDirectory(dir='/dev/shm' if os.path.isdir('/dev/shm') else None) as folder:
    for name in (MODEL_NAME, COMPILED, IDENTITY):
      (Path(folder) / name).symlink_to(directory / name)
    (Path(folder) / 'enabled').write_text('1')
    child = Child(_worker, folder)
    try:
      while finding_since(folder, child.started) is None:
        if time.monotonic() - child.started > WORKER_START_S:
          raise SystemExit('차 찾기가 시작되지 않았어요.')
        _watch(0.5, listener, child, folder)
      heard, done = _watch(TEST_S, listener, child, folder)
      memory = memory_mb()
    finally:
      child.stop()
  load, hz = summary(heard), len(done) / TEST_S
  reasons = verdict(base, load, hz)
  if memory < MEMORY_START_MB:
    reasons.append(f'메모리가 {memory}MB밖에 안 남아요')
  result = {'ok': not reasons, 'dm': 'driverStateV2' in load, 'compiled_sha256': _read(directory / IDENTITY).get('compiled_sha256'), 'reasons': reasons,
            'hz': hz, 'gpu_ms': sorted(r['gpu_ms'] for r in done)[len(done) // 2] if done else None, 'memory_mb': memory, 'base': base, 'load': load}
  _write(directory / CHECK, result)
  show(result)
  return result


def show(result):
  took = f", 한 번에 GPU {result['gpu_ms']:.0f}ms" if result['gpu_ms'] else ''
  print(f"차 찾기: 1초에 {result['hz']:.1f}번{took}, 남은 메모리 {result['memory_mb']}MB")
  for name, label in (('modelV2', '운전 모델'), ('driverStateV2', '운전자 감시')):
    if name in result['base'] and name in result['load']:
      a, b = result['base'][name], result['load'][name]
      print(f"{label}: 놓친 사진 {a['missed']:.1%} → {b['missed']:.1%}, 걸린 시간 {a['mean_s'] * 1000:.0f} → {b['mean_s'] * 1000:.0f}ms")
    else:
      print(f'{label}: 꺼져 있음')
  print('합격이에요. 켜려면: bash tools/vehicle_gpu.sh on' if result['ok'] else '불합격이에요. 켜지 않아요: ' + ', '.join(result['reasons']))


def main(arguments):
  what = arguments[0] if arguments else 'status'
  switch = DIRECTORY / 'gpu_enabled'
  if what == 'test':
    switch.unlink(missing_ok=True)            # measured against the CPU's finding, not against itself
    try:
      test()
    except Moved:
      raise SystemExit('P단에서 벗어나서 시험을 멈췄어요. 바뀐 건 없어요.') from None
  elif what == 'on':
    switch.write_text('1')
    if not wanted():
      switch.unlink()
      raise SystemExit('먼저 P단에서 시험에 합격해야 켤 수 있어요: bash tools/vehicle_gpu.sh test')
    print('켰어요. eGPU가 운전할 때 콤마 GPU로 차를 찾아요.')
  elif what == 'off':
    switch.unlink(missing_ok=True)
    print('껐어요. 예전처럼 콤마 CPU로 찾아요.')
  elif what == 'status':
    print('켜짐' if wanted() else '꺼짐')
    state, check = _read(DIRECTORY / STATE), _read(DIRECTORY / CHECK)
    if state:
      print(f"마지막 상태: {state.get('mode')}" + (f" (GPU를 그만 쓴 이유: {state['given_up']})" if state.get('given_up') else ''))
    if check:
      show(check)
  else:
    raise SystemExit('test, on, off, status 가운데 하나를 써 주세요.')


if __name__ == '__main__':
  main(sys.argv[1:])
