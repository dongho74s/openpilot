"""modeld's side of the views process (views.py). Light: modeld imports it also with Parallax off."""
from multiprocessing.connection import Connection
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import threading
import time

import numpy as np

MODULE = 'openpilot.selfdrive.modeld.parallax.views'
CORES = (0, 1, 2, 3)  # the small ones
# QCOM_PRIORITY: the lowest, the camera warp and the driver monitoring go first
GPU_ENV = {'DEV': 'QCOM', 'FLOAT16': '1', 'IMAGE': '1', 'NOLOCALS': '1', 'JIT_BATCH_SIZE': '0', 'OPENPILOT_HACKS': '1', 'QCOM_PRIORITY': '15'}
JOB = struct.Struct('<qq13d')  # frame, wide camera frame, rpy, wide camera intrinsics, driver camera focal length
HEAD = struct.Struct('<cq')
READY, SIDE, TOKENS, CABIN, DONE = b'r', b's', b't', b'c', b'd'
SIZE = struct.Struct('!i')  # before each message of a multiprocessing Connection
LARGEST = 1 << 20
HANGS = 2.  # s without the end of a job
STARTS = 2


def leave_realtime():
  """A thread or process otherwise inherits modeld's realtime policy and core."""
  if hasattr(os, 'sched_setscheduler'):
    os.sched_setscheduler(0, os.SCHED_OTHER, os.sched_param(0))
    os.sched_setaffinity(0, CORES)


class Views:
  """It never raises, and never waits but in collect()."""

  def __init__(self, command=None):
    self.command = command or [sys.executable, '-m', MODULE]
    self.process = self.connection = None
    self.data = bytearray()  # that has come of the next message
    self.ready = self.closed = False
    self.busy = 0.  # monotonic s of the job without an end yet
    self.starts = 0
    self.lock = threading.Lock()
    self.start()

  def start(self):
    """In a thread: modeld's own must not wait for it."""
    old, self.process, self.connection, self.ready, self.busy = (self.process, self.connection), None, None, False, 0.
    threading.Thread(target=self._start, args=old, name='parallax-views', daemon=True).start()

  def _start(self, process, connection):
    from openpilot.common.swaglog import cloudlog
    try:
      leave_realtime()
      with self.lock:
        stop(process, connection)
        if self.closed or self.starts >= STARTS:
          stop(self.process, self.connection)  # of a start that close() did not see yet
          self.process = self.connection = None
          return
        self.starts += 1
        ours, theirs = socket.socketpair()
        env = {**os.environ, **GPU_ENV, 'OPENBLAS_NUM_THREADS': '1', 'PYTHONPATH': os.pathsep.join(str(Path(p or '.').resolve()) for p in sys.path)}
        with theirs:
          process = subprocess.Popen([*self.command, str(theirs.fileno())], pass_fds=(theirs.fileno(),), env=env)
        self.data = bytearray()
        self.process, self.connection = process, Connection(ours.detach())
    except Exception:
      cloudlog.exception('Parallax views did not start')

  def send(self, frame, wide_frame, rpy, intrinsics, focal):
    """Ask for the views of this frame. False while the process still has the one before."""
    now = time.monotonic()
    if self.connection is None or not self.ready:
      return True
    if self.busy:
      if now - self.busy > HANGS:
        self._failed('no answer')
      return False
    try:
      self.connection.send_bytes(JOB.pack(frame, wide_frame, *map(float, rpy), *map(float, np.ravel(intrinsics)), float(focal)))
      self.busy = now
    except (OSError, ValueError) as e:
      self._failed(e)
    return True

  def collect(self, wait=0.):
    """[(SIDE, TOKENS or CABIN, frame, float32 array)] of what has come. wait: s for the end of the job it has."""
    found, end = [], time.monotonic() + wait
    try:
      while self.connection is not None and (message := self._message(end)) is not None:
        kind, frame = HEAD.unpack_from(message)
        if kind == READY:
          self.ready = True
        elif kind == DONE:
          self.busy = 0.
        else:
          found.append((kind, frame, np.frombuffer(message, np.float32, offset=HEAD.size)))
    except (OSError, EOFError, ValueError, struct.error) as e:
      self._failed(e)
    return found

  def _message(self, end):
    """The next one, or None when it is not there as a whole: Connection.recv_bytes() would wait for the rest of it."""
    connection, data = self.connection, self.data
    while True:
      if len(data) >= SIZE.size:
        whole = SIZE.size + SIZE.unpack_from(data)[0]
        if not SIZE.size < whole <= LARGEST:
          raise ValueError(f'{whole} bytes')
        if len(data) >= whole:
          message = bytes(data[SIZE.size:whole])
          del data[:whole]
          return message
      if not connection.poll(max(0., end - time.monotonic()) if self.busy else 0.):
        return None
      part = os.read(connection.fileno(), LARGEST)
      if not part:
        raise EOFError
      data += part

  def _failed(self, why):
    from openpilot.common.swaglog import cloudlog
    cloudlog.error('Parallax views failed: %r', why)
    self.start()

  def close(self):
    self.closed = True
    self.start()


def stop(process, connection):
  if connection is not None:
    connection.close()
  if process is not None:
    process.kill()
    process.wait()
