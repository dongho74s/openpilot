import json
import os
import wave

from openpilot.system.carrot_shock import (
  AUDIO_POST_SECONDS, AUDIO_PRE_SECONDS, VIDEO_POST_SECONDS, VIDEO_PRE_SECONDS,
  VIDEO_STREAMS, PcmChunkBuffer, ShockEventRecorder, SoundTrigger, VideoFrameRing,
  append_event, mux_h264_clip, newest_segment_dir, preserve_segment, read_events,
  rotate_clips, voltage_too_low,
)


def test_pcm_chunk_buffer_rechunks_50ms_to_20ms():
  buf = PcmChunkBuffer(frame_samples=320)  # 20 ms at 16 kHz
  buf.push(b"\x01\x00" * 800)  # one micd 50 ms block
  frames = []
  while (frame := buf.pop_frame()) is not None:
    frames.append(frame)
  assert [len(f) for f in frames] == [640, 640]
  buf.push(b"\x02\x00" * 160)
  assert len(buf.pop_frame()) == 640
  assert buf.pop_frame() is None


def test_pcm_chunk_buffer_trim_keeps_newest():
  buf = PcmChunkBuffer(frame_samples=16000)
  buf.push(b"\x01\x00" * 16000 + b"\x02\x00" * 16000)
  buf.trim_to_seconds(1.0)
  assert buf.drain() == b"\x02\x00" * 16000


def test_sound_trigger_threshold_and_cooldown():
  trigger = SoundTrigger(threshold_db=85.0, cooldown_s=30.0)
  assert not trigger.update(80.0, now=100.0)
  assert trigger.update(90.0, now=101.0)
  assert not trigger.update(95.0, now=110.0)  # cooldown
  assert trigger.update(95.0, now=131.0)
  assert not trigger.update(float("nan"), now=200.0)


def test_voltage_too_low_only_real_battery():
  assert voltage_too_low(12100, 12.2)
  assert not voltage_too_low(12400, 12.2)
  assert not voltage_too_low(5000, 12.2)   # bench USB
  assert not voltage_too_low(0, 12.2)      # no panda
  assert not voltage_too_low(None, 12.2)
  assert not voltage_too_low(14400, 12.2)  # charging


def test_recorder_saves_pre_post_clip_and_event(tmp_path):
  events_path = tmp_path / "events.jsonl"
  recorder = ShockEventRecorder(events_path=events_path, pre_seconds=1.0, post_seconds=1.0)
  # 1 s of pre audio, then trigger, then 1 s post.
  assert recorder.feed_audio(b"\x01\x00" * 16000, now=10.0) is None
  assert recorder.trigger({"id": "abc", "kind": "impact"}, now=10.0)
  assert not recorder.trigger({"id": "dup"}, now=10.1)  # already recording
  finished = recorder.feed_audio(b"\x02\x00" * 16000, now=11.0)
  assert finished is not None
  assert finished["audioClip"] == "shock-abc.wav"
  assert finished["audioSeconds"] == 2.0
  assert finished["audioPreSeconds"] == 1.0
  with wave.open(str(tmp_path / "clips" / "shock-abc.wav")) as wav:
    assert wav.getframerate() == 16000
    assert wav.getnframes() == 32000
  events = read_events(events_path)
  assert len(events) == 1 and events[0]["id"] == "abc"


def test_recorder_finish_now_without_audio(tmp_path):
  recorder = ShockEventRecorder(events_path=tmp_path / "events.jsonl")
  assert recorder.trigger({"id": "x", "kind": "sound"}, now=0.0)
  finished = recorder.finish_now()
  assert finished is not None and "audioClip" not in finished
  assert recorder.finish_now() is None


def test_read_events_newest_first_and_skips_corrupt(tmp_path):
  events_path = tmp_path / "events.jsonl"
  append_event({"id": "1"}, events_path)
  with events_path.open("a") as handle:
    handle.write("not json\n")
  append_event({"id": "2"}, events_path)
  assert [e["id"] for e in read_events(events_path)] == ["2", "1"]
  assert read_events(tmp_path / "missing.jsonl") == []


def test_preserve_segment_sets_xattr(tmp_path):
  segment = tmp_path / "2026-12-13--4"
  segment.mkdir()
  assert preserve_segment(segment) == "2026-12-13--4"
  assert os.getxattr(segment, "user.preserve") == b"1"
  assert preserve_segment(None) is None


def test_newest_segment_dir(tmp_path):
  old = tmp_path / "2026-12-13--3"
  new = tmp_path / "2026-12-13--4"
  other = tmp_path / "boot"
  for path in (old, new, other):
    path.mkdir()
  os.utime(old, (1000, 1000))
  os.utime(new, (2000, 2000))
  os.utime(other, (3000, 3000))
  assert newest_segment_dir(tmp_path) == new
  assert newest_segment_dir(tmp_path / "missing") is None


def test_impact_detector_reuse_quiet_then_spike():
  from openpilot.system.wayon_impact import ImpactDetector
  detector = ImpactDetector(min_dynamic_g=0.05)
  gravity = 9.80665
  event = None
  for i in range(104 * 6):  # 6 s quiet, past the arm delay
    event = detector.update((0.0, 0.0, gravity), (0.0, 0.0, 0.0), i / 104, True)
  assert event is None and detector.armed
  for i in range(20):
    event = detector.update((0.2 * gravity, 0.0, gravity), (0.0, 0.0, 0.0), 6 + i / 104, True) or event
  assert event is not None and event["peakDynamicG"] >= 0.19


def test_event_json_roundtrip_korean(tmp_path):
  events_path = tmp_path / "events.jsonl"
  append_event({"id": "k", "kind": "impact"}, events_path)
  line = events_path.read_text(encoding="utf-8").strip()
  assert json.loads(line)["kind"] == "impact"


def _feed_frames(ring_or_recorder_feed, start, seconds, fps=20):
  for i in range(int(seconds * fps)):
    t = start + i / fps
    keyframe = i % 15 == 0  # GOP 15 like StreamEncoderSettings
    ring_or_recorder_feed(b"H" if keyframe else b"", b"D" * 100, keyframe, t)


def test_clip_window_is_20_pre_40_post():
  assert (AUDIO_PRE_SECONDS, AUDIO_POST_SECONDS) == (20.0, 40.0)
  assert (VIDEO_PRE_SECONDS, VIDEO_POST_SECONDS) == (20.0, 40.0)


def test_video_ring_trims_to_pre_window_from_keyframe():
  ring = VideoFrameRing(pre_seconds=20.0)
  _feed_frames(lambda h, d, k, t: ring.push(t, h, d, k), start=0.0, seconds=60.0)
  frames = ring.snapshot()
  assert frames and frames[0][3]  # starts on a keyframe
  # 20 s window plus <1 s keyframe extension (GOP 15 @ 20 fps).
  assert 20.0 <= 60.0 - frames[0][0] <= 21.0
  assert frames[-1][0] >= 59.9


def test_video_ring_snapshot_empty_without_keyframe():
  ring = VideoFrameRing(pre_seconds=20.0)
  ring.push(0.0, b"", b"D", False)
  assert ring.snapshot() == []


def test_recorder_saves_video_clip_20_pre_40_post(tmp_path):
  events_path = tmp_path / "events.jsonl"
  recorder = ShockEventRecorder(events_path=events_path)
  # 25 s of pre video (ring keeps 20), trigger, then 40 s post.
  _feed_frames(lambda h, d, k, t: recorder.feed_video("wide", h, d, k, t), start=0.0, seconds=25.0)
  assert recorder.trigger({"id": "vid", "kind": "impact"}, now=25.0)
  finished = None
  for i in range(40 * 20 + 1):
    t = 25.0 + i / 20
    keyframe = i % 15 == 0
    finished = recorder.feed_video("wide", b"H" if keyframe else b"", b"D" * 100, keyframe, t) or finished
    finished = recorder.feed_audio(b"\x00\x00" * 800, now=t) or finished
  assert finished is not None
  assert finished["videoPreSeconds"]["wide"] >= 20.0
  assert finished["videoSeconds"] >= 59.0  # ~20 pre + 40 post
  clip = tmp_path / "clips" / finished["videoClip"]
  assert clip.is_file() and clip.stat().st_size > 0
  assert finished["videoClip"].startswith("shock-vid-wide.")
  assert finished["videoClip"].endswith((".mp4", ".h264"))


def _run_recorder(tmp_path, streams, event_id="multi"):
  recorder = ShockEventRecorder(events_path=tmp_path / "events.jsonl")
  for stream in streams:
    _feed_frames(lambda h, d, k, t, s=stream: recorder.feed_video(s, h, d, k, t),
                 start=0.0, seconds=25.0)
  assert recorder.trigger({"id": event_id, "kind": "impact"}, now=25.0)
  finished = None
  for i in range(40 * 20 + 1):
    t = 25.0 + i / 20
    keyframe = i % 15 == 0
    for stream in streams:
      finished = recorder.feed_video(stream, b"H" if keyframe else b"", b"D" * 100, keyframe, t) or finished
    finished = recorder.feed_audio(b"\x00\x00" * 800, now=t) or finished
  return finished


def test_recorder_saves_all_three_camera_clips(tmp_path):
  finished = _run_recorder(tmp_path, VIDEO_STREAMS)
  assert finished is not None
  assert set(finished["videoClips"]) == {"wide", "road", "driver"}
  for stream in VIDEO_STREAMS:
    info = finished["videoClips"][stream]
    assert info["clip"].startswith(f"shock-multi-{stream}.")
    assert info["seconds"] >= 59.0
    assert finished["videoPreSeconds"][stream] >= 20.0
    clip = tmp_path / "clips" / info["clip"]
    assert clip.is_file() and clip.stat().st_size > 0
  # Legacy fields point at the wide clip.
  assert finished["videoClip"] == finished["videoClips"]["wide"]["clip"]
  events = read_events(tmp_path / "events.jsonl")
  assert set(events[0]["videoClips"]) == {"wide", "road", "driver"}


def test_recorder_missing_camera_still_saves_event(tmp_path):
  # Driver camera gated/absent parked: event saves with the other two.
  finished = _run_recorder(tmp_path, ("wide", "road"), event_id="partial")
  assert finished is not None
  assert set(finished["videoClips"]) == {"wide", "road"}


def test_recorder_ignores_unknown_stream(tmp_path):
  recorder = ShockEventRecorder(events_path=tmp_path / "events.jsonl")
  assert recorder.feed_video("bogus", b"H", b"D", True, now=0.0) is None


def test_video_ring_byte_cap_per_stream():
  ring = VideoFrameRing(pre_seconds=20.0, max_bytes=1000)
  for i in range(100):
    ring.push(i / 20, b"", b"D" * 100, i % 15 == 0)
  assert ring._bytes <= 1000 + 100  # cap plus the newest frame


def test_rotate_clips_cap_covers_all_cameras_and_audio(tmp_path):
  # One event = audio + 3 video clips; cap must count them all together.
  names = ["shock-a.wav", "shock-a-wide.mp4", "shock-a-road.mp4", "shock-a-driver.mp4",
           "shock-b.wav", "shock-b-wide.mp4"]
  for i, name in enumerate(names):
    clip = tmp_path / name
    clip.write_bytes(b"x" * 100)
    os.utime(clip, (1000 + i, 1000 + i))
  removed = rotate_clips(tmp_path, max_bytes=250)
  assert removed == names[:4]  # oldest event's 4 files go first
  assert (tmp_path / "shock-b-wide.mp4").exists()


def test_mux_fallback_writes_annexb(tmp_path, monkeypatch):
  import builtins
  real_import = builtins.__import__

  def no_av(name, *args, **kwargs):
    if name == "av":
      raise ImportError("no av in test env")
    return real_import(name, *args, **kwargs)

  monkeypatch.setattr(builtins, "__import__", no_av)
  frames = [(0.0, b"HDR", b"KEY", True), (0.05, b"", b"P", False)]
  name = mux_h264_clip(frames, tmp_path, "shock-x")
  assert name == "shock-x.h264"
  assert (tmp_path / name).read_bytes() == b"HDRKEYP"
  assert mux_h264_clip([], tmp_path, "shock-none") is None


def test_rotate_clips_deletes_oldest_over_cap(tmp_path):
  for i, size in enumerate((100, 100, 100)):
    clip = tmp_path / f"shock-{i}.mp4"
    clip.write_bytes(b"x" * size)
    os.utime(clip, (1000 + i, 1000 + i))
  removed = rotate_clips(tmp_path, max_bytes=150)
  assert removed == ["shock-0.mp4", "shock-1.mp4"]
  assert (tmp_path / "shock-2.mp4").exists()
  assert rotate_clips(tmp_path / "missing") == []
