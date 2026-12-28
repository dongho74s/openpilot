"""Finds the cars, motorcycles and people around in the road camera's recording, with a small network (cars/README.md): for a car whose own
sensors tell nothing of them (a Bolt EUV knows only the one it follows), and those that a radar or a stock camera has missed. Drawing only.

A program of its own beside hud_marks.py, which gives it every third picture, gets boxes back and goes on without them when this one has
failed. It looks while the driving model does not. How well it does and what it takes: see cars/README.md.
"""
from collections import deque
import math
import mmap
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import threading
import time

WIDE, HIGH = 672, 384  # what the network sees
SIZE = 3 * HIGH * WIDE
APART = 3              # pictures from one look to the next: 20 come in a second
WHEN = struct.Struct('<d')   # a picture is there, and when it was taken
MOST = 100             # boxes
COUNT = struct.Struct('<i')  # how many boxes follow, or
READY = -1             # it can be given pictures now
BOX = struct.Struct('<6f')   # kind, how sure, left, top, right, bottom in what the network sees
KINDS = 'ped', 'moto', 'moto', 'car', 'truck'  # a person, a bicycle, a motorcycle, a car, a bus or a truck
LEAST = .25            # how sure it must be to tell of one
SAME = .6              # of their area two boxes have in common: the same one
AGAIN, LONGEST = 30., 600.  # s until it is started once more after it has ended by itself, twice as long each time
SILENT, STARTS = 5., 60.  # s without an answer, or until it is ready: it hangs
HERE = Path(__file__).resolve().parent
ENGINES = HERE / 'cars'
RUNS = 700             # MB that have to be free
MODEL_BUILD = Path('/sys/fs/cgroup/system.slice/hl-model-build.service')  # a driving model is being built, which needs the memory
BUSY = 75              # it has ended for one of these reasons


def shrink(picture, out):
  """picture: hud_road.Picture. Fills out (3 x HIGH x WIDE: Y, U and V), returns how many of the camera's pixels are one there, and where
  the picture's first column and row are."""
  import numpy as np
  (width, height), (stride, half, other) = picture.size, picture.strides
  k = -(-width // WIDE)
  if half != other or stride < width or half < width // 2 or k < 1 or height < 2 * k:
    raise ValueError(f'Size {picture.size}, {picture.strides}')
  w, h = width // k, height // k
  above = max(0, h - HIGH)  # rather the sky than the road
  h = min(h, HIGH)
  y, u, v = (np.frombuffer(plane, np.uint8)[:line * rows].reshape(rows, line) for plane, line, rows in
             zip(picture.planes, picture.strides, (height, height // 2, height // 2), strict=True))
  bright = np.zeros((h, w), np.uint16)
  for i in range(k):
    for j in range(k):
      bright += y[above * k + i:(above + h) * k:k, j:w * k:k]
  out[0, :h, :w], out[1:, :h, :w] = bright // (k * k), 128
  rows = ((np.arange(h) + above) * k + k // 2) // 2
  if k == 2:
    out[1, :h, :w], out[2, :h, :w] = u[rows[0]:rows[0] + h, :w], v[rows[0]:rows[0] + h, :w]
  else:
    at = np.ix_(rows, (np.arange(w) * k + k // 2) // 2)
    out[1, :h, :w], out[2, :h, :w] = u[at], v[at]
  out[0, h:], out[0, :, w:], out[1:, h:], out[1:, :, w:] = 16, 16, 128, 128
  return k, above


def boxes(found):
  """found: places x 11, what the network says: middle and size as parts of its cells, how sure it is of anything, of a person, a bicycle,
  a car, a motorcycle, a bus and a truck. Returns n x 6 as BOX."""
  import numpy as np
  cells = np.concatenate([np.stack([*(a.ravel() for a in np.meshgrid(np.arange(WIDE // s), np.arange(HIGH // s))),
                                    np.full(WIDE // s * (HIGH // s), s)], 1) for s in (8, 16, 32)])
  sure = found[:, 5:] * found[:, 4:5]
  sure = np.stack([sure[:, 0], sure[:, 1], sure[:, 3], sure[:, 2], sure[:, 4:].max(1)], 1)
  vehicle = sure[:, 3] + sure[:, 4]  # it often cannot tell a van from a truck, but that there is one
  best = sure.argmax(1)
  value = np.where(best >= 3, np.minimum(vehicle, 1), sure.max(1))
  keep = np.flatnonzero((value >= LEAST) & np.isfinite(found).all(1) & np.isfinite(sure).all(1))
  keep = keep[np.argsort(-value[keep], kind='stable')][:600]
  middle, size, cell = found[keep, :2], np.exp(np.minimum(found[keep, 2:4], 8)), cells[keep]
  at, size = (middle + cell[:, :2]) * cell[:, 2:], size * cell[:, 2:] / 2
  box, value, best = np.concatenate([at - size, at + size], 1), value[keep], best[keep]
  box[:, ::2], box[:, 1::2] = box[:, ::2].clip(0, WIDE), box[:, 1::2].clip(0, HIGH)
  area, out, family = (box[:, 2] - box[:, 0]) * (box[:, 3] - box[:, 1]), [], np.array([0, 1, 1, 2, 2])[best]
  left = area > 0
  while left.any() and len(out) < MOST:
    i = int(np.argmax(left))
    out.append(i)
    common = (np.minimum(box[i, 2:], box[:, 2:]) - np.maximum(box[i, :2], box[:, :2])).clip(0).prod(1)
    left &= ~((family == family[i]) & (common > SAME * (area + area[i] - common)))
    left[i] = False
  told = np.concatenate([best[out][:, None], value[out][:, None], box[out]], 1).astype(np.float32)
  # who sits on a motorcycle or a bicycle is no person that walks, and he sits on one of them
  riders, bikes = [], [b for b in told if b[0] in (1, 2)]
  for i, one in enumerate(told):
    middle = (one[2] + one[4]) / 2
    under = [b for b in bikes if one[0] == 0 and b[2] - 2 < middle < b[4] + 2 and one[3] < b[5] and b[3] < one[5] + 2]
    if under:
      riders.append((i, min(under, key=lambda b: abs(b[5] - one[5]) + abs((b[2] + b[4]) / 2 - middle))))
  for i, b in riders:
    b[3] = min(b[3], told[i][3])
  return np.delete(told, [i for i, _ in riders], 0)


class Eye:
  """Has the program run, gives it pictures and takes what it has found. Nothing here waits for it."""
  def __init__(self, python=sys.executable):
    self.python, self.process, self.retry, self.wait = python, None, 0., AGAIN
    self.heard, self.since, self.ready, self.asked = b'', 0., False, None  # asked: of which picture it is to tell, (t, size, k, above)
    self.quiet = None  # since when it has closed its end
    self.frame = None
    self.ending = []

  def _start(self):
    import numpy as np
    self.file = tempfile.TemporaryFile(dir='/dev/shm' if os.path.isdir('/dev/shm') else None)
    self.file.truncate(SIZE)
    self.memory = mmap.mmap(self.file.fileno(), SIZE)
    self.input = np.frombuffer(self.memory, np.uint8).reshape(3, HIGH, WIDE)
    self.heard, self.ready, self.asked, self.quiet, self.since = b'', False, None, None, time.monotonic()
    self.process = subprocess.Popen([self.python, '-Bsu', str(Path(__file__).resolve()), str(self.file.fileno())], stdin=subprocess.PIPE,
                                    stdout=subprocess.PIPE, pass_fds=(self.file.fileno(),))
    os.set_blocking(self.process.stdout.fileno(), False)

  def look(self, picture):
    """picture: the newest one. It is looked at if it is time and the last one is done."""
    now = time.monotonic()
    self.ending = [process for process in self.ending if process.poll() is None]
    if self.process is None:
      if now < self.retry or self.ending:
        return
      try:
        self._start()
      except (OSError, ValueError, MemoryError) as exc:
        self._failed(exc)
      return
    if not self.ready or self.asked is not None or self.frame is not None and 0 <= picture.frame_id - self.frame < APART:
      return
    try:
      k, above = shrink(picture, self.input)
      self.process.stdin.write(WHEN.pack(picture.t))
      self.process.stdin.flush()
    except (OSError, ValueError, MemoryError) as exc:
      self._failed(exc)
      return
    self.asked, self.frame, self.since = (picture.t, picture.size, k, above), picture.frame_id, now

  def found(self):
    """(when, the picture's size, [(kind, how sure, left, top, right, bottom)] in its pixels) once it has told, else None"""
    if self.process is None:
      return None
    try:
      while True:
        said = os.read(self.process.stdout.fileno(), 1 << 14)
        if not said:
          code, self.quiet = self.process.poll(), self.quiet or time.monotonic()
          if code is not None or time.monotonic() - self.quiet > 1:  # it tells why in a moment, which nobody waits for
            self._failed('' if code == BUSY else f'ended with {code}')
          return None
        self.heard += said
    except BlockingIOError:
      pass
    except OSError as exc:
      self._failed(exc)
      return None
    if len(self.heard) >= COUNT.size:
      count, = COUNT.unpack_from(self.heard)
      if count == READY:
        self.heard, self.ready, self.wait = self.heard[COUNT.size:], True, AGAIN
        return None
      if not 0 <= count <= MOST or self.asked is None:
        self._failed(f'{count} boxes')
        return None
      if len(self.heard) >= COUNT.size + count * BOX.size:
        (t, size, k, above), self.asked = self.asked, None
        all_ = [BOX.unpack_from(self.heard, COUNT.size + i * BOX.size) for i in range(count)]
        self.heard = self.heard[COUNT.size + count * BOX.size:]
        return t, size, [(KINDS[int(kind)], sure, left * k, (top + above) * k, right * k, (bottom + above) * k)
                         for kind, sure, left, top, right, bottom in all_]
    if time.monotonic() - self.since > (SILENT if self.asked is not None else STARTS) and (self.asked is not None or not self.ready):
      self._failed('no answer')
    return None

  def _failed(self, why):
    if why:
      print(f'Cars: {why!r}', file=sys.stderr, flush=True)
    self.close()
    self.retry, self.wait = time.monotonic() + self.wait, min(LONGEST, 2 * self.wait)

  def close(self):
    process, self.process = self.process, None
    if process is not None:
      for part in (process.stdin, process.stdout):
        try:
          part.close()
        except OSError:
          pass
      process.kill()
      self.ending.append(process)
    self.input = self.memory = None  # the memory goes with the last of them
    if getattr(self, 'file', None) is not None:
      self.file.close()
      self.file = None


# --- the program -----------------------------------------------------------------------------------------------------
def free():
  return next(int(line.split()[1]) // 1024 for line in Path('/proc/meminfo').read_text().splitlines() if line.startswith('MemAvailable:'))


def leave(why):
  print(f'Cars: {why}', file=sys.stderr, flush=True)
  os._exit(BUSY)


def network(trt, log):
  """The engine was built on an Orin NX beforehand (cars/make_engine.py). Doing that here would slow the driving model down for a minute and
  a half, by 5 ms for a picture and at worst by 27."""
  engine, path = None, ENGINES / f'yolox_tiny.trt{trt.__version__}.engine'
  if path.is_file():
    try:
      engine = trt.Runtime(log).deserialize_cuda_engine(path.read_bytes())
    except RuntimeError:
      pass
  if engine is None:
    leave(f'no engine here for TensorRT {trt.__version__}')
  return engine


class Turns:
  """When to look. The driving model is at work for half of every 50 ms, and whoever wants the GPU then holds it up. How long a look takes
  tells: longer when the two are at it together. So each part of these 50 ms is tried, and then the one amid the fastest is kept to. The
  display draws at times of its own and slows down a look now and then, so what counts is the fastest of a part's last ones. Others are
  tried again once looks have become slower than they were, and one every now and then all the same: it may have had bad luck."""
  PARTS, EVERY = 8, .05
  FIRST, LAST, AGAIN = 2, 5, 6  # looks for a start, those that are remembered, and those until another part is tried
  SELDOM = 60                   # and until one is although all is well: 9 s
  SURE = 100                    # and not so seldom yet for the first 15 s: both of its first looks may have been held up
  SLOWER = 1.12
  ROUND, DRIFT = 100, .003       # 15 s

  def __init__(self):
    self._forget(None)

  def _forget(self, offset):
    self.offset, self.count, self.part = offset, 0, 0       # offset: from the comma's clock to ours, whatever it was at first
    self.took, self.least = [deque(maxlen=self.LAST) for _ in range(self.PARTS)], math.inf
    self.soonest, self.before = math.inf, None

  def start(self, t, now):
    """t: when the picture was taken, by the comma's clock, which the driving model goes by; now: by ours. Returns when to look, by ours."""
    offset = now - t
    if self.offset is None or abs(offset - self.offset) > 1:
      self._forget(offset)                                  # what was learned went by another clock
    self.count += 1
    self.soonest = min(self.soonest, offset)                # some pictures are held up on the way here, the soonest ones are not
    if self.count % self.ROUND == 0:                        # and tell in the long run how the two clocks run apart
      if self.before is not None:
        self.offset += max(-self.DRIFT, min(self.DRIFT, self.soonest - self.before))
      self.before, self.soonest = self.soonest, math.inf
    fewest = min(range(self.PARTS), key=lambda i: len(self.took[i]))
    if len(self.took[fewest]) < self.FIRST:
      self.part = fewest
    else:
      took = [min(last) for last in self.took]
      self.part = min(range(self.PARTS), key=lambda i: took[i] + (took[i - 1] + took[(i + 1) % self.PARTS]) / 2)
      if self.count % self.AGAIN == 0 and took[self.part] > self.SLOWER * self.least:
        self.part = self.count // self.AGAIN % self.PARTS
      else:
        rest = self.SELDOM if self.count > self.SURE else self.AGAIN
        if self.count % rest == 0:
          self.part = self.count // rest % self.PARTS
    begin = t + self.offset + self.part * self.EVERY / self.PARTS
    return begin + math.ceil((now - begin) / self.EVERY) * self.EVERY

  def done(self, took):
    self.took[self.part].append(took)
    self.least = min(took, 1.001 * self.least)              # when all has become slower for good, that is how it is in half a minute


def serve(memory, out):
  """Ends with the one that has started it."""
  import numpy as np
  os.nice(3)
  if MODEL_BUILD.exists():
    leave('a driving model is being built')
  if (have := free()) < RUNS:
    leave(f'{have} MB are not enough')

  def watch():
    """whether the driving models need the memory, and whether there is still somebody to tell"""
    while True:
      if MODEL_BUILD.exists():
        leave('a driving model is being built')
      if os.getppid() != parent:
        os._exit(0)
      time.sleep(.5)
  parent = os.getppid()
  threading.Thread(target=watch, daemon=True).start()

  import tensorrt as trt
  from cuda.bindings import runtime as cuda

  def good(answer):
    if int(answer[0]) != 0:
      raise RuntimeError(f'CUDA {answer[0]}')
    return answer[1] if len(answer) > 1 else None

  log = trt.Logger(trt.Logger.ERROR)
  engine = network(trt, log)
  context, stream = engine.create_execution_context(), good(cuda.cudaStreamCreate())
  shapes = {name: tuple(engine.get_tensor_shape(name)) for name in map(engine.get_tensor_name, range(engine.num_io_tensors))}
  places = sum(WIDE // s * (HIGH // s) for s in (8, 16, 32))
  if shapes != {'yuv': (1, 3, HIGH, WIDE), 'found': (1, places, 11)}:
    raise RuntimeError(f'{shapes}')
  host = {name: np.zeros(shape, np.float32) for name, shape in shapes.items()}
  there = {name: good(cuda.cudaMalloc(array.nbytes)) for name, array in host.items()}
  for name, at in there.items():
    context.set_tensor_address(name, int(at))
  shared = np.frombuffer(mmap.mmap(memory, SIZE, prot=mmap.PROT_READ), np.uint8).reshape(3, HIGH, WIDE)

  turns = Turns()

  def look(t):
    host['yuv'][0] = shared
    good(cuda.cudaMemcpyAsync(there['yuv'], host['yuv'].ctypes.data, host['yuv'].nbytes, cuda.cudaMemcpyKind.cudaMemcpyHostToDevice, stream))
    good(cuda.cudaStreamSynchronize(stream))
    if t is not None:
      time.sleep(max(0, min(turns.EVERY, turns.start(t, time.monotonic()) - time.monotonic())))
    began = time.monotonic()
    if not context.execute_async_v3(int(stream)):
      raise RuntimeError('It cannot look')
    good(cuda.cudaMemcpyAsync(host['found'].ctypes.data, there['found'], host['found'].nbytes, cuda.cudaMemcpyKind.cudaMemcpyDeviceToHost, stream))
    good(cuda.cudaStreamSynchronize(stream))
    if t is not None:
      turns.done(time.monotonic() - began)
    return boxes(host['found'][0])
  look(None)  # the first one takes longer
  out.write(COUNT.pack(READY))
  out.flush()
  while len(said := sys.stdin.buffer.read(WHEN.size)) == WHEN.size:
    told = look(*WHEN.unpack(said))
    out.write(COUNT.pack(len(told)) + told.tobytes())
    out.flush()


def main(memory):
  out = os.fdopen(os.dup(1), 'wb')
  os.dup2(2, 1)  # TensorRT writes its complaints where the boxes go
  serve(memory, out)


if __name__ == '__main__':
  main(int(sys.argv[1]))
