#!/usr/bin/env python3
"""Parked shock monitor: IMU impact + loud sound, with audio clip.

Runs only offroad while CarrotShockMonitorEnabled is on (process_config
gates sensord/micd the same way). On a trigger it:
  - publishes userBookmark so loggerd preserves the current segment
    (only effective while loggerd is recording), and marks the newest
    segment dir with the user.preserve xattr the deleter honors,
  - saves a WAV clip (20 s before / 40 s after the trigger) from micd's
    rawAudioData ring buffer, and video clips over the same window from
    all three livestream encoders (wide road, narrow/tele road, driver;
    H264 frames ring-buffered here; process_config + encoderd run the
    cameras/encoders parked while the shock toggle is on),
  - appends the event to /data/carrot_shock/events.jsonl, served by
    GET /api/shock_events in the carrot web app.

Battery guard: if the panda 12 V rail reads below
CarrotShockMinVoltage (default 12.2 V) the monitor turns its own
toggle param off, which stops this process plus sensord/micd via
process_config. Chat notification is intentionally not done here.
"""
import math
import time
import uuid
from pathlib import Path

from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.carrot_shock import (
  ShockEventRecorder, SoundTrigger, event_timestamp, newest_segment_dir,
  preserve_segment, voltage_too_low,
)
from openpilot.system.hardware.hw import Paths
from openpilot.system.wayon_impact import ImpactDetector

PARAMS_REFRESH_S = 5.0
VOLTAGE_CONFIRM_S = 30.0
VIDEO_SERVICES = {
  "wide": "livestreamWideRoadEncodeData",
  "road": "livestreamRoadEncodeData",
  "driver": "livestreamDriverEncodeData",
}
V4L2_BUF_FLAG_KEYFRAME = 0x00000008


def _vector(msg, measurement):
  try:
    if msg.which() != measurement:
      return None
    values = tuple(float(v) for v in getattr(msg, measurement).v)
    return values if len(values) == 3 and all(math.isfinite(v) for v in values) else None
  except Exception:
    return None


def main():
  params = Params()
  recorder = ShockEventRecorder()
  detector = None
  sound_trigger = None
  min_voltage = 12.2
  params_checked_at = 0.0
  low_voltage_since = None
  was_parked = False

  sm = messaging.SubMaster(
    ["accelerometer", "gyroscope", "soundPressure", "rawAudioData",
     "peripheralState", "deviceState", "pandaStates"],
    poll="accelerometer",
  )
  pm = messaging.PubMaster(["userBookmark"])
  # Encoded video needs every frame, so plain (non-conflated) sockets
  # drained each loop, not SubMaster. One per camera.
  video_socks = {stream: messaging.sub_sock(service, conflate=False)
                 for stream, service in VIDEO_SERVICES.items()}
  cloudlog.info("[carrot_shockd] started")

  while True:
    sm.update(100)
    now = time.monotonic()

    if now - params_checked_at >= PARAMS_REFRESH_S:
      params_checked_at = now
      min_dynamic_g = params.get_float("CarrotShockMinDynamicG") or 0.05
      sound_db = params.get_float("CarrotShockSoundDb") or 85.0
      min_voltage = params.get_float("CarrotShockMinVoltage") or 12.2
      if detector is None or abs(detector.min_dynamic_g - min_dynamic_g) > 1e-9:
        detector = ImpactDetector(min_dynamic_g=min_dynamic_g)
      if sound_trigger is None or abs(sound_trigger.threshold_db - sound_db) > 1e-9:
        sound_trigger = SoundTrigger(threshold_db=sound_db)

    # Parked only: device not started and no ignition. Anything else
    # (driving, remote start) resets the detector so door slams and
    # driving bumps never become parked-shock events.
    started = bool(sm.seen["deviceState"] and sm["deviceState"].started)
    ignition = bool(sm.seen["pandaStates"] and len(sm["pandaStates"]) and any(
      p.ignitionLine or p.ignitionCan for p in sm["pandaStates"]))
    parked = not started and not ignition
    if not parked:
      if was_parked:
        detector.reset()
        recorder.finish_now()
        recorder.clear_buffers()
      was_parked = False
      low_voltage_since = None
      # Drain so stale frames never enter the pre-trigger rings.
      for sock in video_socks.values():
        while messaging.recv_one_or_none(sock) is not None:
          pass
      continue
    was_parked = True

    # Battery guard: sustained low voltage disables the whole monitor.
    voltage_mv = sm["peripheralState"].voltage if sm.seen["peripheralState"] else None
    if voltage_too_low(voltage_mv, min_voltage):
      if low_voltage_since is None:
        low_voltage_since = now
      elif now - low_voltage_since >= VOLTAGE_CONFIRM_S:
        cloudlog.warning(f"[carrot_shockd] battery {voltage_mv / 1000:.2f}V below {min_voltage}V, disabling shock monitor")
        recorder.finish_now()
        recorder.clear_buffers()
        params.put_bool("CarrotShockMonitorEnabled", False)
        return
    else:
      low_voltage_since = None

    if sm.updated["rawAudioData"]:
      finished = recorder.feed_audio(bytes(sm["rawAudioData"].data), now)
      if finished is not None:
        cloudlog.info(f"[carrot_shockd] event saved {finished.get('id')} clip={finished.get('audioClip')} video={finished.get('videoClip')}")

    for stream, sock in video_socks.items():
      while True:
        msg = messaging.recv_one_or_none(sock)
        if msg is None:
          break
        evta = getattr(msg, msg.which())
        finished = recorder.feed_video(
          stream, bytes(evta.header), bytes(evta.data),
          bool(evta.idx.flags & V4L2_BUF_FLAG_KEYFRAME), time.monotonic())
        if finished is not None:
          cloudlog.info(f"[carrot_shockd] event saved {finished.get('id')} clip={finished.get('audioClip')} video={finished.get('videoClips')}")

    trigger_event = None
    if sm.updated["accelerometer"]:
      accel = _vector(sm["accelerometer"], "acceleration")
      gyro = _vector(sm["gyroscope"], "gyroUncalibrated") if sm.seen["gyroscope"] else (0.0, 0.0, 0.0)
      if accel is not None and gyro is not None:
        sample_at = sm["accelerometer"].timestamp / 1e9
        if sample_at > 0 and abs(now - sample_at) < 1.0:
          impact = detector.update(accel, gyro, sample_at, True)
          if impact is not None:
            trigger_event = {
              "id": str(uuid.uuid4()),
              "kind": "impact",
              "detectedAt": event_timestamp(),
              "severity": impact.get("severity"),
              "peakDynamicG": impact.get("peakDynamicG"),
              "peakJerkGPerSec": impact.get("peakJerkGPerSec"),
            }
    if trigger_event is None and sm.updated["soundPressure"]:
      db = float(sm["soundPressure"].soundPressureWeightedDb)
      if sound_trigger.update(db, now):
        trigger_event = {
          "id": str(uuid.uuid4()),
          "kind": "sound",
          "detectedAt": event_timestamp(),
          "peakDb": round(db, 1),
        }

    if trigger_event is not None:
      # Preserve video: bookmark for a recording loggerd, xattr for the
      # newest segment on disk either way.
      try:
        pm.send("userBookmark", messaging.new_message("userBookmark", valid=True))
      except Exception:
        cloudlog.exception("[carrot_shockd] userBookmark publish failed")
      segment = preserve_segment(newest_segment_dir(Path(Paths.log_root())))
      if segment:
        trigger_event["preservedSegment"] = segment
      if recorder.trigger(trigger_event, now):
        cloudlog.info(f"[carrot_shockd] trigger {trigger_event['kind']} {trigger_event}")


if __name__ == "__main__":
  main()
