"""The head's views of the wide camera and of the car's windows in the driver camera, in a process of their own.

vision/sidenet.py has the two nets in NumPy, 21 and 27 ms of one big core each frame. Here they run on the comma's GPU, which has little
else to do while the Jetson drives: 4 ms each, at the lowest priority, so the camera warp and the driver monitoring go first. modeld sends
the number of frame f in frame f and takes the answers in frame f + 1, whose forecast reads frame f (SOURCE_LAG). The process reads that
frame of both cameras by itself, cuts its pictures and also makes the tokens of the head's small encoder.

No answer in time: the head reads the last one for SIDE_REUSE frames, then goes on without that view, as the rows of the training without
one. A process that dies or hangs is started once more (link.py).

The GPU programs take two minutes to build on the small cores. They are built once, in the background, and kept in CACHE for the next drives,
which load them in 3 s."""
import ctypes
import hashlib
import io
from multiprocessing.connection import Connection
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np

from .context.indexes import SIDE_LOOKS
from .context.runtime import SidePictures
from .heads import v4
from .link import CABIN, DONE, GPU_ENV, HEAD, JOB, MODULE, READY, SIDE, TOKENS, leave_realtime
from .vision import cabin, sidenet
from .vision.side import SideStrips

CACHE = Path('/data/parallax-views')
TRYING = 'trying'  # the kept programs while a process uses them for the first time: gone from their place, should they break it
MAX_CACHE = 64 << 20
BUILD_TIMEOUT = 900.  # s: 104 on a parked comma, with nothing else to do
WIDE_WAIT, CABIN_WAIT = .02, .02  # s for a picture: the wide one was there before the job, the driver camera's comes 10 ms after it


class CameraFrames:
  """The camera's pictures by frame number, for a process that gets the numbers of the frames to read"""
  def __init__(self, stream, client=None):
    if client is None:
      from msgq.visionipc import VisionIpcClient, VisionStreamType
      client = VisionIpcClient('camerad', getattr(VisionStreamType, stream), False)
    self.client = client
    self.buf, self.number = None, -1

  def read(self, frame, wait, passed=None):
    """the camera's buffer of this frame, or None when it is not there within wait seconds. The camera's queue is read up to it (passed(number,
    buffer) gets those before it); a newer one is kept for its own frame"""
    end = time.monotonic() + wait
    while self.buf is None or not 0 <= self.number - frame < 20:  # far ahead: from before the cameras started again
      left = end - time.monotonic()
      if left <= 0 or not (self.client.is_connected() or self.client.connect(False)):
        return None
      buf = self.client.recv(max(1, int(left * 1e3)))
      if buf is not None:
        self.buf, self.number = buf, self.client.frame_id
        if passed is not None and self.number < frame:
          passed(self.number, buf)
    return self.buf if self.number == frame else None


def luma_of(buf):
  return np.frombuffer(buf.data, dtype=np.uint8, count=buf.stride * buf.height).reshape(buf.height, buf.stride)[:, :buf.width]


class GpuNet:
  """sidenet.SideNet of one wide picture in tinygrad. program: of a process before this one, else it is built from the weights."""
  def __init__(self, w, program=None):
    from tinygrad import Tensor
    self.pictures = np.zeros((len(sidenet.SIDE_LOOKS), sidenet.SIZE, sidenet.width(w)), np.uint8)
    self.size = sidenet.answer_size(w)
    self.input = Tensor(self.pictures, device='NPY').realize()  # the array itself: each run() writes into it
    self.program = build(w) if program is None else program

  def run(self, pictures):
    self.pictures[:] = pictures
    out = self.program(self.input).numpy()
    if out.shape != (self.size,) or not np.isfinite(out).all():
      raise ValueError('side net output not finite')
    return out


def build(w):
  from tinygrad import Device, Tensor, TinyJit
  if not sidenet.is_wide(w) or 'raw' not in w or sidenet.side_numbers(w) is not None:
    raise ValueError('not the wide net on raw pictures')
  w = {k: Tensor(np.array(v)).realize() for k, v in w.items()}
  grid, features = sidenet.GRID, sidenet.WIDTH

  def norm(name, x):
    return x.layernorm() * w[name + '.weight'] + w[name + '.bias']

  def linear(name, x):
    return x @ w[name + '.weight'].T + w[name + '.bias']

  @TinyJit
  def net(pictures):
    x = (pictures.to(Device.DEFAULT).cast('float32') - 64.).unsqueeze(0) / 64.
    for n, stride, pad in sidenet.CONVS:
      x = x.conv2d(w[f'enc.net.{n}.weight'], w[f'enc.net.{n}.bias'], stride=stride, padding=pad).silu()
    cells = x.flatten(2).transpose(1, 2)
    y = (linear('read.inp.1', norm('read.inp.0', cells)) + w['read.where']).silu()
    a = linear('read.score', y).softmax(1)
    peak = y.reshape(grid, 2, -1, features).max((0, 2)).reshape(1, -1)
    y = (a.transpose(1, 2) @ y).flatten(1).cat(peak, dim=1).reshape(1, -1)
    root = linear('read.out.1', norm('read.out.0', y)).silu() @ w['root.weight'].T
    small = x.avg_pool2d(2).flatten(2).transpose(1, 2).reshape(-1, features)
    return root.flatten().cat((linear('cell', small) + w['slot'][0]).flatten()).cast('float32').realize()
  return net


def net_weights():
  w = v4.weights()
  return {'side': sidenet.side_weights(w), 'cabin': sidenet.cabin_weights(w)}


def check(net, w, seed):
  """The programs against NumPy: the GPU computes with half the digits."""
  pictures = np.random.default_rng(seed).integers(0, 256, net.pictures.shape, dtype=np.uint8)
  expected = sidenet.SideNet(w)(pictures)
  if np.abs(net.run(pictures) - expected).max() > .02 * max(1., np.abs(expected).max()):
    raise ValueError('the side net on the GPU differs from NumPy')


def cache_key():
  """All that the programs depend on: the weights, this code, tinygrad and the operating system."""
  import tinygrad
  from openpilot.system.hardware import HARDWARE
  digest = hashlib.sha256(repr((1, sys.version, HARDWARE.get_device_type(), HARDWARE.get_os_version(), sorted(GPU_ENV.items()))).encode())
  for path in [Path(__file__), Path(sidenet.__file__), v4.WEIGHTS] + sorted(Path(tinygrad.__file__).parent.rglob('*.py')):
    digest.update(hashlib.sha256(path.read_bytes()).digest())
  return digest.hexdigest()


def kept_programs(key):
  try:
    path = CACHE / key
    if path.stat().st_size > MAX_CACHE:
      return None
    data = path.read_bytes()
    return data[32:] if hashlib.sha256(data[32:]).digest() == data[:32] else None
  except OSError:
    return None


def programs(connection=None):
  """The nets of this process, or None when modeld went away meanwhile (it sends nothing before READY)."""
  from openpilot.selfdrive.modeld.helpers import load_oob
  key, w = cache_key(), net_weights()
  data = kept_programs(key)
  if data is None:
    CACHE.mkdir(mode=0o700, exist_ok=True)
    # apart: it takes the memory that the build needed with it
    process, started = subprocess.Popen([sys.executable, '-m', MODULE, 'build', key, str(os.getpid())]), time.monotonic()
    try:
      while process.poll() is None:
        if connection is not None and connection.poll(.2):
          return None
        if time.monotonic() - started > BUILD_TIMEOUT:
          raise TimeoutError('the build of the programs takes too long')
    finally:
      if process.poll() is None:
        process.kill()
        process.wait()
    data = kept_programs(key)
    if data is None:
      raise ValueError('no programs after the build')
  os.replace(CACHE / key, CACHE / TRYING)
  made = load_oob(io.BytesIO(data))
  nets = {name: GpuNet(w[name], made[name]) for name in w}
  for seed, name in enumerate(nets):
    check(nets[name], w[name], seed)
  os.replace(CACHE / TRYING, CACHE / key)
  return nets


def build_programs(key):
  from openpilot.selfdrive.modeld.helpers import dump_oob
  os.nice(19)
  os.chdir(CACHE)  # dump_oob makes a file here
  made = {}
  for name, w in net_weights().items():
    net = GpuNet(w)
    for seed in range(3):  # compile, capture, the first run of what was captured
      check(net, w, seed)
    made[name] = net.program
  output = io.BytesIO()
  dump_oob(made, output)
  data = output.getvalue()
  new = CACHE / 'new'
  with new.open('wb') as f:
    f.write(hashlib.sha256(data).digest() + data)
    f.flush()
    os.fsync(f.fileno())
  os.replace(new, CACHE / key)
  for path in CACHE.iterdir():  # of older versions
    if path.name != key and path.is_file():
      path.unlink()


class Pictures:
  """The answers for one frame of the two cameras"""
  def __init__(self, nets, wide=None, driver=None):
    self.nets, self.encoder = nets, v4.side_encoder(v4.weights())
    self.wide, self.driver = CameraFrames('VISION_STREAM_WIDE_ROAD', wide), CameraFrames('VISION_STREAM_DRIVER', driver)
    self.cut, self.kept = None, SidePictures()
    self.windows, self.seen = cabin.CabinWindows(), {}

  def side(self, frame, wide_frame, rpy, intrinsics):
    """The side net's answer and the small encoder's tokens, or None without the picture"""
    if self.cut is None or not np.array_equal(self.cut.intrinsics, intrinsics):
      self.cut = SideStrips(intrinsics)
    self.cut.calibrate(rpy)
    if frame < max(self.kept.strips, default=0):  # the cameras started again
      self.kept = SidePictures()

    def keep(number, buf):
      self.kept.add_strips(number, *self.cut.extract(luma_of(buf), True))

    def passed(number, buf):  # a frame that was not asked for: a later one can look back to it
      if wide_frame - number <= max(SIDE_LOOKS):
        keep(number + frame - wide_frame, buf)
    buf = self.wide.read(wide_frame, WIDE_WAIT, passed)
    if buf is None:
      return None
    keep(frame, buf)
    return self.nets['side'].run(self.kept.wide_pictures(frame)), self.encoder.tokens(self.kept.side_pair(frame))

  def cabin(self, frame, rpy, focal):
    """The answer for the car's windows, or None without the picture. An older picture that is not there is black, as in training"""
    self.seen = {f: x for f, x in self.seen.items() if 0 < frame - f <= max(SIDE_LOOKS)}
    buf = self.driver.read(frame, CABIN_WAIT)
    if buf is None:
      return None
    luma = luma_of(buf)
    self.windows.calibrate(rpy, focal, luma.shape)
    now = self.seen[frame] = self.windows.extract(luma)
    return self.nets['cabin'].run(np.stack([self.seen.get(frame - back, np.zeros_like(now)) for back in SIDE_LOOKS]))


def serve(connection, pictures):
  from openpilot.common.swaglog import cloudlog
  failures = {'side': 0, 'cabin': 0}

  def attempt(name, *args):
    if failures[name] >= 5:
      return None
    try:
      answer = getattr(pictures, name)(*args)
      failures[name] = 0
      return answer
    except Exception:
      failures[name] += 1
      cloudlog.exception('Parallax view failed: %s', name)
      return None

  def send(kind, frame, answer=()):
    connection.send_bytes(HEAD.pack(kind, frame) + np.asarray(answer, np.float32).tobytes())
  send(READY, 0)
  while True:
    frame, wide_frame, *numbers = JOB.unpack(connection.recv_bytes(JOB.size))
    rpy, intrinsics, focal = numbers[:3], np.reshape(numbers[3:12], (3, 3)), numbers[12]
    answer = attempt('side', frame, wide_frame, rpy, intrinsics)
    if answer is not None:
      send(SIDE, frame, answer[0])
      send(TOKENS, frame, answer[1])
    answer = attempt('cabin', frame, rpy, focal)
    if answer is not None:
      send(CABIN, frame, answer)
    send(DONE, frame)


def main():
  leave_realtime()
  if sys.argv[1] == 'build':
    if ctypes.CDLL(None).prctl(1, signal.SIGKILL, 0, 0, 0) != 0 or os.getppid() != int(sys.argv[3]):
      raise RuntimeError('the process that asked is gone')
    build_programs(sys.argv[2])
    return
  connection = Connection(int(sys.argv[1]))
  try:
    nets = programs(connection)
    if nets is not None:
      serve(connection, Pictures(nets))
  except (EOFError, ConnectionError):
    pass  # modeld closed it, or is gone


if __name__ == '__main__':
  main()
