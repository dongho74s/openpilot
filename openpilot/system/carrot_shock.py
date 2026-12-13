"""Parked shock detection helpers (pure logic, no cereal imports).

Used by carrot_shockd. Kept dependency-free so the trigger, buffering and
event-store logic can be unit tested off-device.
"""
import json
import math
import os
import time
import wave
from collections import deque
from pathlib import Path

SHOCK_DIR = Path(os.getenv("CARROT_SHOCK_DIR", "/data/carrot_shock"))
EVENTS_PATH = SHOCK_DIR / "events.jsonl"
PRESERVE_ATTR_NAME = "user.preserve"
PRESERVE_ATTR_VALUE = b"1"

AUDIO_SAMPLE_RATE = 16000
AUDIO_PRE_SECONDS = 20.0
AUDIO_POST_SECONDS = 40.0
VIDEO_PRE_SECONDS = 20.0
VIDEO_POST_SECONDS = 40.0
VIDEO_FPS = 20
# All three livestream cameras are buffered: wide road, narrow/tele road,
# driver/interior. Keys double as clip filename suffixes.
VIDEO_STREAMS = ("wide", "road", "driver")
# Per-stream ring cap. 600 kbps * 20 s is ~1.5 MB; 16 MB leaves generous
# headroom for bitrate spikes while bounding RAM at ~48 MB for 3 streams.
VIDEO_RING_MAX_BYTES = 16 * 1024 * 1024
# Stream encoder is 600 kbps H264 (StreamEncoderSettings), so a 60 s clip
# is ~4.5 MB per camera, ~13.5 MB for all three plus audio. Cap total
# shock clip storage (audio + all video) at 500 MB, deleting oldest
# clips first; ~35 events fit.
MAX_CLIP_BYTES = 500 * 1024 * 1024
MAX_EVENTS_KEPT = 200


class PcmChunkBuffer:
  """Re-chunk a PCM16 mono stream into fixed-size frames.

  micd publishes rawAudioData in 50 ms blocks; WebRTC wants 20 ms frames
  and the shock recorder wants a rolling pre-trigger window. Both are
  just byte streams with a frame size, so they share this.
  """

  def __init__(self, frame_samples: int):
    self.frame_bytes = frame_samples * 2
    self._buf = bytearray()

  def push(self, data: bytes) -> None:
    self._buf += data

  def pop_frame(self) -> bytes | None:
    if len(self._buf) < self.frame_bytes:
      return None
    frame = bytes(self._buf[:self.frame_bytes])
    del self._buf[:self.frame_bytes]
    return frame

  def buffered_seconds(self, sample_rate: int = AUDIO_SAMPLE_RATE) -> float:
    return len(self._buf) / 2 / sample_rate

  def trim_to_seconds(self, seconds: float, sample_rate: int = AUDIO_SAMPLE_RATE) -> None:
    keep = int(seconds * sample_rate) * 2
    if len(self._buf) > keep:
      del self._buf[:len(self._buf) - keep]

  def drain(self) -> bytes:
    data = bytes(self._buf)
    self._buf.clear()
    return data


class VideoFrameRing:
  """Rolling buffer of encoded H264 frames (one livestream camera).

  Frames are (t, header, data, keyframe): header carries SPS/PPS and is
  only set on keyframes by the encoder. Trimming keeps the newest
  `pre_seconds`, extended back to the keyframe at or before the cutoff
  so a clip always starts decodable. GOP is 15 frames at 20 fps, so the
  extension is under a second.
  """

  def __init__(self, pre_seconds: float = VIDEO_PRE_SECONDS, max_bytes: int = VIDEO_RING_MAX_BYTES):
    self.pre_seconds = pre_seconds
    self.max_bytes = max_bytes
    self._frames: deque = deque()
    self._bytes = 0

  def __len__(self) -> int:
    return len(self._frames)

  @property
  def buffered_seconds(self) -> float:
    if len(self._frames) < 2:
      return 0.0
    return self._frames[-1][0] - self._frames[0][0]

  def push(self, t: float, header: bytes, data: bytes, keyframe: bool) -> None:
    self._frames.append((t, header, data, keyframe))
    self._bytes += len(header) + len(data)
    self._trim(t)

  def _trim(self, now: float) -> None:
    cutoff = now - self.pre_seconds
    # Keep from the last keyframe at or before the cutoff, so the
    # retained window covers pre_seconds and starts decodable.
    keep_from = 0
    for i, frame in enumerate(self._frames):
      if frame[0] > cutoff:
        break
      if frame[3]:
        keep_from = i
    for _ in range(keep_from):
      self._pop_left()
    while self._bytes > self.max_bytes and len(self._frames) > 1:
      self._pop_left()

  def _pop_left(self) -> None:
    _, header, data, _ = self._frames.popleft()
    self._bytes -= len(header) + len(data)

  def snapshot(self) -> list:
    """Frames for a clip, starting at the first keyframe in the ring."""
    frames = list(self._frames)
    for i, frame in enumerate(frames):
      if frame[3]:
        return frames[i:]
    return []

  def clear(self) -> None:
    self._frames.clear()
    self._bytes = 0


def mux_h264_clip(frames: list, clip_dir: Path, clip_stem: str, fps: int = VIDEO_FPS) -> str | None:
  """Write encoded frames as MP4 (PyAV, no re-encode) if available.

  Falls back to a raw Annex-B .h264 file when PyAV is missing (it ships
  with webrtcd on device, but not in every test environment). Returns
  the clip filename, or None if there were no frames.
  """
  if not frames:
    return None
  clip_dir.mkdir(parents=True, exist_ok=True)
  try:
    import av
    from fractions import Fraction
    name = f"{clip_stem}.mp4"
    path = clip_dir / name
    with av.open(str(path), "w") as container:
      stream = container.add_stream("h264", rate=fps)
      stream.time_base = Fraction(1, fps)
      for i, (_, header, data, keyframe) in enumerate(frames):
        packet = av.Packet(header + data)
        packet.stream = stream
        packet.pts = packet.dts = i
        packet.time_base = Fraction(1, fps)
        if keyframe:
          packet.is_keyframe = True
        container.mux(packet)
    return name
  except Exception:
    name = f"{clip_stem}.h264"
    with open(clip_dir / name, "wb") as handle:
      for _, header, data, _ in frames:
        handle.write(header)
        handle.write(data)
    return name


def rotate_clips(clip_dir: Path, max_bytes: int = MAX_CLIP_BYTES) -> list[str]:
  """Delete oldest clips until total size fits the cap. Returns names."""
  try:
    clips = sorted((p for p in Path(clip_dir).iterdir() if p.is_file()),
                   key=lambda p: p.stat().st_mtime)
  except OSError:
    return []
  total = sum(p.stat().st_size for p in clips)
  removed = []
  for clip in clips:
    if total <= max_bytes:
      break
    size = clip.stat().st_size
    try:
      clip.unlink()
    except OSError:
      continue
    total -= size
    removed.append(clip.name)
  return removed


class SoundTrigger:
  """Loud-sound trigger on micd's weighted dB with a cooldown.

  soundPressureWeightedDb is uncalibrated (see micd.py), so the default
  threshold is a starting point to tune on the car, not an absolute SPL.
  """

  def __init__(self, threshold_db: float = 85.0, cooldown_s: float = 30.0):
    self.threshold_db = float(threshold_db)
    self.cooldown_s = float(cooldown_s)
    self._last_trigger_at = -math.inf
    self.peak_db = 0.0

  def update(self, db: float, now: float) -> bool:
    if not math.isfinite(db):
      return False
    self.peak_db = max(self.peak_db, db)
    if db < self.threshold_db or now - self._last_trigger_at < self.cooldown_s:
      return False
    self._last_trigger_at = now
    return True


def voltage_too_low(voltage_mv: float | None, min_voltage_v: float) -> bool:
  """True only for a plausible car-battery reading below the cutoff.

  Bench USB power reads ~5 V and a missing panda reads 0; neither should
  auto-disable the monitor, so only 9-16 V counts as a real battery.
  """
  if voltage_mv is None:
    return False
  voltage_v = voltage_mv / 1000.0
  return 9.0 <= voltage_v <= 16.0 and voltage_v < min_voltage_v


class ShockEventRecorder:
  """Collect pre/post audio + video around a trigger and write clips.

  Audio comes from micd rawAudioData, video from all three livestream
  encoders (wide road, narrow/tele road, driver; H264). Each keeps a
  rolling pre-trigger ring; on trigger the rings are snapshotted and
  post-trigger data is collected until the windows are full (20 s
  before / 40 s after by default). A camera that never produces frames
  (e.g. gated parked) simply has no clip in the event.
  """

  def __init__(self, events_path: Path = EVENTS_PATH, clip_dir: Path | None = None,
               pre_seconds: float = AUDIO_PRE_SECONDS, post_seconds: float = AUDIO_POST_SECONDS,
               video_pre_seconds: float = VIDEO_PRE_SECONDS, video_post_seconds: float = VIDEO_POST_SECONDS,
               max_clip_bytes: int = MAX_CLIP_BYTES,
               video_streams: tuple = VIDEO_STREAMS):
    self.events_path = Path(events_path)
    self.clip_dir = Path(clip_dir) if clip_dir is not None else self.events_path.parent / "clips"
    self.pre_seconds = pre_seconds
    self.post_seconds = post_seconds
    self.video_post_seconds = video_post_seconds
    self.max_clip_bytes = max_clip_bytes
    self.video_streams = tuple(video_streams)
    self._ring = PcmChunkBuffer(frame_samples=AUDIO_SAMPLE_RATE)
    self._video_rings = {s: VideoFrameRing(pre_seconds=video_pre_seconds) for s in self.video_streams}
    self._pending: dict | None = None
    self._post = bytearray()
    self._post_until = 0.0
    self._video_frames: dict[str, list] = {s: [] for s in self.video_streams}
    self._video_post_until = 0.0
    self._video_seen: set = set()
    self._trigger_at = 0.0

  @property
  def recording(self) -> bool:
    return self._pending is not None

  def feed_audio(self, data: bytes, now: float) -> dict | None:
    """Feed rawAudioData; returns the finished event once both clips are in."""
    if self._pending is not None:
      if now <= self._post_until:
        self._post += data
      return self._maybe_finish(now)
    self._ring.push(data)
    self._ring.trim_to_seconds(self.pre_seconds)
    return None

  def feed_video(self, stream: str, header: bytes, data: bytes, keyframe: bool, now: float) -> dict | None:
    """Feed one encoded frame; returns the finished event once clips are in."""
    if stream not in self._video_rings:
      return None
    self._video_seen.add(stream)
    if self._pending is not None:
      if now <= self._video_post_until:
        self._video_frames[stream].append((now, header, data, keyframe))
      return self._maybe_finish(now)
    self._video_rings[stream].push(now, header, data, keyframe)
    return None

  def _maybe_finish(self, now: float) -> dict | None:
    # If no encoder ever produced a frame, don't hold the event open
    # for the video window; audio-only is the fallback. Cameras that
    # are missing individually just have no clip.
    video_done = not self._video_seen or now >= self._video_post_until
    if now >= self._post_until and video_done:
      return self._finish()
    return None

  def trigger(self, event: dict, now: float) -> bool:
    """Start recording. False if a clip is already being recorded."""
    if self._pending is not None:
      return False
    self._pending = dict(event)
    self._pending["audioPreSeconds"] = round(self._ring.buffered_seconds(), 1)
    self._post = bytearray(self._ring.drain())
    self._post_until = now + self.post_seconds
    self._video_frames = {}
    pre_seconds = {}
    for stream, ring in self._video_rings.items():
      frames = ring.snapshot()
      ring.clear()
      self._video_frames[stream] = frames
      if frames:
        pre_seconds[stream] = round(now - frames[0][0], 1)
    self._video_post_until = now + self.video_post_seconds
    self._trigger_at = now
    if pre_seconds:
      self._pending["videoPreSeconds"] = pre_seconds
    return True

  def finish_now(self) -> dict | None:
    return self._finish() if self._pending is not None else None

  def clear_buffers(self) -> None:
    """Drop pre-trigger rings (e.g. battery cutoff stops buffering)."""
    self._ring.drain()
    for ring in self._video_rings.values():
      ring.clear()

  def _finish(self) -> dict:
    event = self._pending
    assert event is not None
    self._pending = None
    pcm = bytes(self._post)
    self._post = bytearray()
    frames_by_stream = self._video_frames
    self._video_frames = {s: [] for s in self.video_streams}
    if pcm:
      self.clip_dir.mkdir(parents=True, exist_ok=True)
      clip_name = f"shock-{event.get('id', 'event')}.wav"
      with wave.open(str(self.clip_dir / clip_name), "wb") as wav:
        wav.setnchannels(1)
        wav.setsampwidth(2)
        wav.setframerate(AUDIO_SAMPLE_RATE)
        wav.writeframes(pcm)
      event["audioClip"] = clip_name
      event["audioSeconds"] = round(len(pcm) / 2 / AUDIO_SAMPLE_RATE, 1)
    video_clips = {}
    for stream in self.video_streams:
      frames = frames_by_stream.get(stream) or []
      if not frames:
        continue
      clip_name = mux_h264_clip(frames, self.clip_dir, f"shock-{event.get('id', 'event')}-{stream}")
      if clip_name:
        video_clips[stream] = {
          "clip": clip_name,
          "seconds": round(frames[-1][0] - frames[0][0], 1),
          "frames": len(frames),
        }
    if video_clips:
      event["videoClips"] = video_clips
      # Legacy single-clip fields point at the wide clip when present.
      wide = video_clips.get("wide")
      if wide:
        event["videoClip"] = wide["clip"]
        event["videoSeconds"] = wide["seconds"]
        event["videoFrames"] = wide["frames"]
    append_event(event, self.events_path)
    rotate_clips(self.clip_dir, self.max_clip_bytes)
    return event


def append_event(event: dict, events_path: Path = EVENTS_PATH) -> None:
  events_path = Path(events_path)
  events_path.parent.mkdir(parents=True, exist_ok=True)
  with events_path.open("a", encoding="utf-8") as handle:
    handle.write(json.dumps(event, ensure_ascii=False, separators=(",", ":")) + "\n")
  # Keep the file bounded; events are small and clips are separate files.
  try:
    lines = events_path.read_text(encoding="utf-8").splitlines()
    if len(lines) > MAX_EVENTS_KEPT:
      events_path.write_text("\n".join(lines[-MAX_EVENTS_KEPT:]) + "\n", encoding="utf-8")
  except OSError:
    pass


def read_events(events_path: Path = EVENTS_PATH, limit: int = 50) -> list[dict]:
  """Newest first. Missing/corrupt lines are skipped, never fatal."""
  try:
    lines = Path(events_path).read_text(encoding="utf-8").splitlines()
  except OSError:
    return []
  events = []
  for line in reversed(lines):
    try:
      event = json.loads(line)
    except ValueError:
      continue
    if isinstance(event, dict):
      events.append(event)
    if len(events) >= limit:
      break
  return events


def newest_segment_dir(log_root: Path) -> Path | None:
  """Most recently modified route segment dir (name contains '--')."""
  try:
    candidates = [p for p in Path(log_root).iterdir() if p.is_dir() and "--" in p.name]
  except OSError:
    return None
  if not candidates:
    return None
  return max(candidates, key=lambda p: p.stat().st_mtime)


def preserve_segment(segment_dir: Path | None) -> str | None:
  """Mark a segment with the same xattr loggerd/deleter already honor.

  The deleter keeps the newest PRESERVE_COUNT preserved segments (plus
  the two before each), so this is retention, not permanent storage.
  Returns the segment name, or None if there was nothing to mark.
  """
  if segment_dir is None:
    return None
  try:
    os.setxattr(segment_dir, PRESERVE_ATTR_NAME, PRESERVE_ATTR_VALUE)
  except OSError:
    return None
  return segment_dir.name


def event_timestamp(now: float | None = None) -> str:
  return time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(now))
