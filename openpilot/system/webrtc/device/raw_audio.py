"""WebRTC audio track fed from micd's rawAudioData.

micd already owns the microphone (sounddevice) and publishes 16 kHz
mono PCM16 in 50 ms blocks. Opening the mic again here with pyaudio
would fight micd for the device, so this track subscribes to
rawAudioData instead and re-chunks it into 20 ms WebRTC frames.
Silence is emitted while micd is not publishing (e.g. parked before
micd starts) so the peer connection stays healthy.
"""
import asyncio
import time

try:
  import aiortc
  import av
  import numpy as np
except ImportError:  # off-device test environment
  aiortc = None
  av = None
  np = None

from openpilot.common.swaglog import cloudlog
from openpilot.system.carrot_shock import AUDIO_SAMPLE_RATE, PcmChunkBuffer

FRAME_SAMPLES = AUDIO_SAMPLE_RATE // 50  # 20 ms
SILENCE_AFTER_S = 0.1


class RawAudioDataTrack(aiortc.mediastreams.AudioStreamTrack if aiortc else object):
  kind = "audio"

  def __init__(self):
    if aiortc is None:
      raise RuntimeError("aiortc unavailable")
    super().__init__()
    from openpilot.cereal import messaging
    self._messaging = messaging
    self._sock = messaging.sub_sock("rawAudioData", conflate=False)
    self._buffer = PcmChunkBuffer(FRAME_SAMPLES)
    self._pts = 0
    self._last_data_at = time.monotonic()
    self._closed = False

  def close_sock(self):
    self._closed = True
    self._sock = None

  def _drain_sock(self) -> None:
    while True:
      msg = self._messaging.recv_one_or_none(self._sock)
      if msg is None:
        return
      try:
        data = bytes(msg.rawAudioData.data)
      except Exception:
        continue
      if data:
        self._buffer.push(data)
        self._last_data_at = time.monotonic()
      # Bound latency: drop stale audio instead of playing it late.
      self._buffer.trim_to_seconds(0.5)

  async def recv(self):
    while True:
      if self._sock is not None:
        self._drain_sock()
      frame_bytes = self._buffer.pop_frame()
      if frame_bytes is not None:
        break
      if time.monotonic() - self._last_data_at >= SILENCE_AFTER_S:
        frame_bytes = b"\x00\x00" * FRAME_SAMPLES
        self._last_data_at = time.monotonic()
        break
      await asyncio.sleep(0.005)

    samples = np.frombuffer(frame_bytes, dtype=np.int16).reshape(1, -1)
    frame = av.AudioFrame.from_ndarray(samples, format="s16", layout="mono")
    frame.rate = AUDIO_SAMPLE_RATE
    frame.pts = self._pts
    self._pts += frame.samples
    return frame


def make_audio_track():
  """Best-effort: a broken mic path must not kill the video session."""
  try:
    return RawAudioDataTrack()
  except Exception:
    cloudlog.exception("[webrtcd] failed creating rawAudioData audio track")
    return None
