EBCM_VEHICLE_DYNAMIC_ADDR = 0x1E9

# Ready once 0x1E9 frames without the flag have kept coming for this long (50 Hz): the EPS sees the same frames, so a
# request right after the change would most likely be taken too; the margin only avoids a refusal, which costs
# controlsd's 3 s hold.
READY_NANOS = 200_000_000
# No 0x1E9 frame for this long (CAN update time): no longer known, so nothing is held back (as before this watch).
STALE_NANOS = 500_000_000
# Frames without the flag further apart than this (5 periods) are not one run: the count starts again at the later one.
GAP_NANOS = 100_000_000
# 0x1E9's length (DLC 8). The parser reads bytes a shorter frame lacks as 0, which would look verified.
FRAME_LENGTH = 8
# SensorStatus (0x1E9 byte4 high nibble) while the sensors are not verified yet. Only 0x0 and 0xA were ever seen; any
# other value is not known to make the EPS refuse, so it holds nothing back (as before this watch).
UNVERIFIED = 0xA


class LateralSensorsWatch:
  """Traverse: whether the EPS will refuse lateral because the EBCM has not verified its yaw and lateral sensors yet.

  The EBCM sends 0x1E9 (EBCMVehicleDynamic, 50 Hz) byte4 high nibble 0xA from ignition until it verifies them, once per
  drive after driving off: 8-64 s and 16-151 m of moving on 17 of 18 drives (12/03-12/07), 355 s and 717 m on 000002bd.
  The EPS refused every lateral request while it was set (33 of 33, PSCMStatus LKATorqueDeliveredStatus 2) and took every
  one after it cleared (92 of 92).

  Frame by frame, each at its own CAN time: not ready from a frame with UNVERIFIED until frames without it, none more
  than GAP_NANOS apart, have spanned READY_NANOS. Ready (as before this watch) before any frame and once none came for
  STALE_NANOS; frames coming back without the flag then count as verified. Only the newest frame's length is known: if
  it is short, it counts only with UNVERIFIED (that needs byte 4), and is otherwise as if not received."""

  def __init__(self):
    self.last_frame_nanos = 0  # newest counted 0x1E9 frame, 0 before any
    self.unverified = False    # the newest counted frame had UNVERIFIED
    self.clear_since = None    # first frame without it after one with it, until READY_NANOS of such frames

  def update(self, status_values, frame_times, now_nanos: int, newest_length: int = FRAME_LENGTH) -> bool:
    """status_values and frame_times: SensorStatus and CAN time of each 0x1E9 frame received in this update, oldest
    first; newest_length: the newest one's length; now_nanos: this CAN update's time (same clock). Returns not ready."""
    # the parser keeps the last 500 frame times: with more frames in one update (10 s behind), the newest ones only
    n = min(len(status_values), len(frame_times))
    status_values, frame_times = list(status_values)[len(status_values) - n:], list(frame_times)[len(frame_times) - n:]
    last = n - 1
    for i, (value, t) in enumerate(zip(status_values, frame_times)):
      if int(value) == UNVERIFIED:
        self.unverified, self.clear_since = True, None
      elif i < last or newest_length == FRAME_LENGTH:
        if self.unverified:
          self.unverified, self.clear_since = False, t
        elif self.clear_since is not None and t - self.last_frame_nanos > GAP_NANOS:
          self.clear_since = t
      else:
        continue
      self.last_frame_nanos = t

    if self.last_frame_nanos == 0 or now_nanos - self.last_frame_nanos >= STALE_NANOS:
      self.unverified, self.clear_since = False, None
      return False
    if self.unverified:
      return True
    if self.clear_since is not None:
      if self.last_frame_nanos - self.clear_since < READY_NANOS:
        return True
      self.clear_since = None
    return False
