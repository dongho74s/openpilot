"""Cancel pressed twice in a row switches the Navdy ambient light off or on, for this drive only.

Every drive starts with the light on: the switch goes back to on whenever the car is known to be off (ignition off)
or a new drive starts (deviceState.startedMonoTime changes). The choice is kept in STORE_PATH (/dev/shm, gone at
reboot) under that drive id, so a navdy_bridge restarted in the middle of a drive keeps it; a write that failed is
tried again on the next loop. Double clicks wait until the drive id is known, and one begun before the current drive
started (one the bridge had not taken yet when the car went off and on again) is dropped. The off itself only goes out
while the bridge has watched this drive without a break: its id was seen, and every observe since saw the car onroad
(never an unknown road state or an ignition-off) with no gap of more than ONROAD_GAP_S. So a deviceState that stops in
the middle of the drive (the panda still says onroad) keeps the light off, while a bridge that may have missed an
ignition-off (an unknown road state or a blocked loop in between) cannot carry the last drive's off into a new drive
whose id is not known yet: the light is on, as every drive starts, until the id is back. Every ignition-off the
bridge sees also clears STORE_PATH (also on a bridge's first look, before it read the file) and voids any stored choice
for the rest of this bridge's run, and the id deviceState still reported then is not taken as the current drive for
ENDED_ID_HOLD_S: hardwared starts a new id at the next ignition, so a deviceState from before the ignition-off can
neither bring the stored off back nor take the new drive's double clicks (they wait for the new id instead).
While it is off, the car is onroad, the gear is known and not Park, and the doors are closed, the bridge sends a manual
override with both zones disabled, like DarkAmbient, plus 'blockOverspeed': true. Navdy HUD v195 or later then also
keeps the overspeed warning blink dark (v194 and earlier ignore the key and can still blink). Nothing else goes out
meanwhile, a changed Wayon profile included; the HUD gets that profile at the next release. Park, an open door or a
gear unknown for GEAR_UNKNOWN_HOLD_S (stale or invalid carState) releases the override, the same way DarkAmbient
does for Park and doors, so the door lighting and the HUD's own onroad-to-offroad transition (exit lighting) run
unmodified; the light goes off again when the doors are closed and the car is out of Park. A release keeps going out
for RELEASE_S, as with DarkAmbient, and a bridge that starts releases too, so the HUD is never left dark by a bridge
that stopped.

The presses are read from every carState frame (100 Hz) on a thread of their own: the bridge's SubMaster keeps only
the newest message and would miss presses. A double click is exactly two short presses (each released within
CLICK_HOLD_S), the second starting within CLICK_GAP_S of the first, and no third press within CLICK_GAP_S of the
second. It counts CLICK_GAP_S after the second press started and is dated by its first press, so one begun before
an ignition-off is never taken as the next drive's (Codex re-review 8). Three or more quick presses, a long press (the long
cancel has its own job) or another wheel button in between count as nothing, and so does a run with a frame that had
invalid CAN or no CAN at all, up to the frame that would complete it, or with a gap of more than FRAME_GAP_S between
carState frames or between their CAN data (a whole tap could hide in it), or a frame with both a cancel press and
release: a real button changes at most once per frame, while GM's synthetic stock-long cancel puts both edges in one
message (opendbc gm carstate create_stock_long_cancel_button_events), also while the real button is held. Cancel edges that echo openpilot's own
cancel request (carControl.cruiseControl.cancel) are dropped first with the driver monitoring filter
(dm2_context.AutomaticCancelFilter) wherever the car can send a cancel button itself, so openpilot cancelling the
stock cruise never reads as a double click. Each press is still an ordinary cancel for the car. Note that the driver monitoring switch counts
three cancel presses within 3 seconds (dm2_context.CancelPressSequence) whatever the gap, so a third press within
3 seconds of the first one of a double click also switches driver monitoring off for the drive.
"""
from __future__ import annotations

import json
import os
import threading
import time

from openpilot.selfdrive.monitoring.dm2_context import AutomaticCancelFilter
from openpilot.selfdrive.navdy.ambient_dark import RELEASE_S, USER_OVERRIDE_MODES, off_override, profile_key

GM_OWN_CANCEL_FLAGS = 1 | 2  # opendbc GMFlags.PEDAL_LONG | GMFlags.CC_LONG: the GM paths that send CANCEL themselves

CLICK_GAP_S = 0.6       # the second press starts within this of the first; a third this soon cancels the double click
CLICK_HOLD_S = 0.5      # a press held longer is not a click
# carState frames (or their CAN data) further apart than this may have lost a whole tap. Traverse logs (about 42,000
# carState frames, 2026-12) never had a gap over 26 ms (CAN data 23 ms); GM's wheel-button frame is 33 Hz.
FRAME_GAP_S = 0.05
GAP_TOLERANCE_S = 1e-6  # float slack so a press exactly CLICK_GAP_S after the last start is still inside the window
MAX_FRAME_AGE_S = 2.0   # frames older than this when read (a stalled reader) are not trusted
POLL_S = 0.05
QUIET_ID_PREFIX = 'carrot-quiet-'
GEAR_UNKNOWN_HOLD_S = 1.0  # a gear unknown this long may be Park: release
HELD_MAX = 8               # double clicks kept while the drive id is unknown
ONROAD_GAP_S = 1.0         # observes further apart (a blocked bridge loop; it runs every 0.2 s) may hide an ignition-off
# An id seen at an ignition-off is not taken as the current drive for this long. A deviceState from before it is stale
# after the bridge's DEVICE_MAX_AGE (1.5 s); one still carrying the id later means hardwared kept the drive (hardwared
# publishes deviceState at 2 Hz and at once on an ignition edge).
ENDED_ID_HOLD_S = 3.0
STORE_PATH = '/dev/shm/navdy-ambient-toggle.json'


def quiet_override(wall: float) -> dict:
  """DarkAmbient's off override under its own id, also asking the HUD to keep the overspeed blink dark."""
  command = off_override(wall)
  command['id'] = QUIET_ID_PREFIX + command['id'].rsplit('-', 1)[1]
  command['blockOverspeed'] = True
  return command


class DoubleClick:
  """Finds double clicks of the cancel button in carState frames fed in order (times in seconds)."""

  def __init__(self):
    self.starts: list[float] = []   # start times of the presses in the current run
    self.ok = True                  # the current run can still be a double click
    self.down_at: float | None = None
    self.last_t: float | None = None
    self.found_at: float | None = None  # first press of the last double click found

  def reset(self) -> None:
    """Forget everything, including whether the button is down (an edge may have been lost)."""
    self.starts, self.ok, self.down_at, self.last_t = [], True, None, None

  def _close(self, t: float) -> int:
    if not self.starts:
      return 0
    if self.down_at is not None:
      return 0  # wait for the release, which also checks how long it was held
    if t - self.starts[-1] <= CLICK_GAP_S + GAP_TOLERANCE_S:
      return 0
    found = int(self.ok and len(self.starts) == 2)
    if found:
      self.found_at = self.starts[0]
    self.starts, self.ok = [], True
    return found

  def feed(self, t: float, events, valid: bool = True) -> int:
    """One carState frame: events are (is_cancel, pressed) pairs. Returns the double clicks completed (0 or 1)."""
    if self.last_t is not None and not 0 <= t - self.last_t <= FRAME_GAP_S:
      self.reset()
    self.last_t = t
    if not valid and self.starts:
      self.ok = False  # before closing: a third press may have been lost on this frame
    found = self._close(t)
    cancels = [pressed for is_cancel, pressed in events if is_cancel]
    if True in cancels and False in cancels:
      # Pressed and released in one frame: a real button changes at most once a frame, so this is GM's synthetic stock
      # long cancel, possibly while the real button is held. Its run (a press below, or the held one) is spoilt.
      self.ok = False
    for is_cancel, pressed in events:
      if not is_cancel:
        if self.starts:
          self.ok = False
      elif pressed:
        if self.down_at is None:
          self.starts.append(t)
          self.down_at = t
      elif self.down_at is not None:
        if t - self.down_at > CLICK_HOLD_S:
          self.ok = False  # held too long
        self.down_at = None
    if not valid and self.starts:
      self.ok = False  # after the events, so a press on an invalid frame does not count either
    return found


def echo_filter_required(car_params) -> bool:
  """Whether openpilot's own cancel request can come back as a cancel press in carState.

  controlsd keeps cruiseControl.cancel high whenever cruiseState.enabled and (not enabled or not pcmCruise), so with
  openpilot long it is high all the time openpilot is engaged, and the filter would drop every real press then. That is
  harmless only where the car does send a cancel button for it. It does not with Hyundai openpilot long
  (dm2d.cancel_echo_filter_required) nor with GM openpilot long other than the pedal and CC long paths (GM
  carcontroller: CANCEL goes out only with PEDAL_LONG, with CC_LONG while disengaged, or with stock long)."""
  if car_params is None or not car_params.openpilotLongitudinalControl:
    return True
  if car_params.brand == 'hyundai':
    return False
  if car_params.brand == 'gm':
    return bool(int(car_params.flags) & GM_OWN_CANCEL_FLAGS)
  return True


class CancelClicks:
  """Thread reading every carState frame; take() hands the main loop the double clicks found since the last call."""

  def __init__(self):
    self.detector = DoubleClick()
    self.echoes = AutomaticCancelFilter()
    self.filter_echoes = True
    self.lock = threading.Lock()
    self.pending: list[float] = []  # first presses (carState logMonoTime, s) of the double clicks not taken yet
    self.error = ''
    self.last_can_t: float | None = None
    self.stop = threading.Event()
    self.thread = None

  def start(self) -> None:
    self.thread = threading.Thread(target=self._run, name='navdy-cancel-clicks', daemon=True)
    self.thread.start()

  def close(self) -> None:
    self.stop.set()
    if self.thread is not None:
      self.thread.join(timeout=2)

  def take(self) -> list[float]:
    with self.lock:
      found, self.pending = self.pending, []
    return found

  def record_control(self, t: float, cancel_requested: bool) -> None:
    """One carControl frame: remember openpilot's own cancel requests, whose echoes are not presses."""
    self.echoes.record(t, bool(cancel_requested))

  def feed(self, t: float, car_state, valid: bool, now: float) -> None:
    """One carState frame. A stale frame resets the detector."""
    if now - t > MAX_FRAME_AGE_S:
      self.detector.reset()
      self.echoes.reset_input_stream()
      self.last_can_t = None
      return
    radar = car_state.radarInput  # card's CAN bookkeeping for this frame
    has_can = radar.canPacketCount > 0
    if has_can:
      can_t = radar.lastCanMonoTime / 1e9
      if self.last_can_t is not None and not 0 <= can_t - self.last_can_t <= FRAME_GAP_S:
        self.detector.reset()  # CAN stalled: a burst only shows its newest button state
      self.last_can_t = can_t
    buttons = [(str(b.type), bool(b.pressed)) for b in car_state.buttonEvents]
    if self.filter_echoes:
      buttons = self.echoes.filter_buttons(t, buttons)
    events = [(kind == 'cancel', pressed) for kind, pressed in buttons]
    valid = valid and has_can and bool(car_state.canValid) and not car_state.canTimeout
    if self.detector.feed(t, events, valid):
      with self.lock:
        self.pending.append(self.detector.found_at)

  def _run(self) -> None:
    while not self.stop.is_set():
      try:
        self._listen()
      except Exception as error:
        self.error = f'{type(error).__name__}: {error}'[:160]
        self.detector.reset()
        self.stop.wait(1)

  def _listen(self) -> None:
    from openpilot.cereal import car, messaging
    from openpilot.common.params import Params
    params = Params()
    states = messaging.sub_sock('carState', conflate=False)
    controls = messaging.sub_sock('carControl', conflate=False)
    checked = -10.0
    while not self.stop.wait(POLL_S):
      now = time.monotonic()
      if now - checked >= 5:
        checked = now
        raw = params.get('CarParamsPersistent')
        if raw:
          with car.CarParams.from_bytes(raw) as car_params:
            self.filter_echoes = echo_filter_required(car_params)
        else:
          self.filter_echoes = True
      # Requests first, as dm2d does: an echo in this batch of carState follows a request already published.
      for _ in range(512):
        event = messaging.recv_one_or_none(controls)
        if event is None:
          break
        self.record_control(event.logMonoTime / 1e9, event.carControl.cruiseControl.cancel)
      for _ in range(512):
        event = messaging.recv_one_or_none(states)
        if event is None:
          break
        self.feed(event.logMonoTime / 1e9, event.carState, bool(event.valid), time.monotonic())
      self.error = ''


class AmbientToggle:
  """The driver's on/off for this drive and the override it needs."""

  def __init__(self, store: str | None = None):
    self.off = False
    self.active = False          # the off override is what goes out
    self.release_until: float | None = None
    self._started = False
    self.switches = 0
    self.store = store           # file keeping the choice across a bridge restart; None keeps it in memory only
    self.store_error = ''
    self.drive: int | None = None  # deviceState.startedMonoTime of the drive the choice belongs to
    self._drive_seen = False       # a drive id or an ignition-off was seen since the bridge started: the stored choice
                                   # was read, or is void
    self._out_of_park = False      # last known gear was not Park
    self._unsaved = False          # the last write failed: try again
    self._held: list = []          # clicks taken while the drive id was unknown, applied once it is known
    self._current = False          # onroad without a break since self.drive's id was seen: the off may go out
    self._seen_at: float | None = None  # monotonic time of the last observe
    self._gear_unknown_since: float | None = None
    self._ended: int | None = None  # the id deviceState reported at the last ignition-off seen: that drive is over
    self._ended_at = 0.0
    self._store_clean = False       # STORE_PATH is known to be gone (nothing written since the last forget)

  def observe(self, *, onroad: bool | None, clicks=0, drive: int | None = None, now: float | None = None) -> None:
    """Every bridge loop, linked or not: a known ignition-off or a new drive starts it on; clicks switch while onroad.

    clicks: CancelClicks.take(), the times (s, monotonic like startedMonoTime) of the first presses of the double clicks
    found, or a count.
    drive: deviceState.startedMonoTime (None: not known yet). Clicks wait for it, so that one left over from the last
    drive (a bridge that missed the ignition-off, or a listener that found it late) is told apart by its time.
    now: time.monotonic() (default), for the gap between observes."""
    times = [None] * clicks if isinstance(clicks, int) else list(clicks)
    now = time.monotonic() if now is None else now
    if self._seen_at is not None and not 0 <= now - self._seen_at <= ONROAD_GAP_S:
      self._current = False  # the bridge did not look for a while: an ignition-off may hide in the gap
    self._seen_at = now
    if onroad is False:
      self._held, self._current = [], False
      ended = drive or self.drive
      if ended:
        self._ended, self._ended_at = ended, now
      self.off, self.drive, self._unsaved = False, None, False
      self._drive_seen = True  # whatever is stored was written before this ignition-off: never a later drive's
      if not self._store_clean:
        self._forget()  # also a file a previous bridge left, which this one has not read yet (Codex re-review 7)
      return
    if onroad is not True:
      self._current = False  # an unknown road state may hide an ignition-off
      return
    if drive and drive == self._ended:
      if 0 <= now - self._ended_at < ENDED_ID_HOLD_S:
        drive = None  # a deviceState from before the ignition-off: wait for the new drive's id (Codex re-review 7)
      else:
        self._ended = None  # still reported long after: hardwared kept this drive (it starts on, like a new one)
    times, self._held = self._held + times, []
    if not drive:
      self._held = times[-HELD_MAX:]  # still onroad since the id was seen: the same drive keeps its choice
      return
    if self.drive is None:
      if not self._drive_seen and self._stored_off(drive):
        self.off = True  # this bridge restarted in the middle of the drive
      self.drive = drive
      self._save()
    elif drive != self.drive:
      self.drive, self.off = drive, False  # a new drive whose ignition-off this bridge missed
      self._save()
    self._drive_seen, self._current = True, True
    # Found before this drive started: the last drive's (an ignition-off the bridge missed, or a late listener).
    times = [t for t in times if t is None or t * 1e9 >= drive]
    for _ in times:
      self.off = not self.off
      self.switches += 1
    if times or self._unsaved:
      self._save()

  def update(self, *, now: float, wall: float, onroad: bool | None, door_open: bool, gear: str,
             user_override=None) -> dict | None:
    """Override this payload should carry, or None to leave it alone. gear: the payload's gear ('unknown' if stale)."""
    if not self._started:
      self._started = True
      self.release_until = now + RELEASE_S  # a previous bridge may have left the HUD dark
    if gear == 'unknown':
      if self._gear_unknown_since is None:
        self._gear_unknown_since = now
      if now - self._gear_unknown_since >= GEAR_UNKNOWN_HOLD_S:
        self._out_of_park = False
    else:
      self._gear_unknown_since = None
      self._out_of_park = gear != 'park'
    self.active = self.off and self._current and onroad is True and not door_open and self._out_of_park
    if self.active:
      # The HUD can hold the last off command for up to RELEASE_S after it arrives.
      self.release_until = now + RELEASE_S
      return quiet_override(wall)
    if self.release_until is not None:
      if now >= self.release_until:
        self.release_until = None
      elif profile_key(user_override) is None and not (isinstance(user_override, dict) and
                                                        user_override.get('mode') in USER_OVERRIDE_MODES):
        return {'mode': 'auto'}
    return None

  def state(self) -> dict:
    return {'off': self.off, 'active': self.active, 'releasing': self.release_until is not None,
            'switches': self.switches, 'drive': self.drive, 'sameDrive': self._current,
            'storeError': self.store_error}

  def _stored_off(self, drive: int) -> bool:
    if self.store is None:
      return False
    try:
      with open(self.store) as f:
        saved = json.load(f)
      return isinstance(saved, dict) and saved.get('drive') == drive and saved.get('off') is True
    except FileNotFoundError:
      return False
    except Exception as error:
      self.store_error = f'{type(error).__name__}: {error}'[:160]
      return False

  def _save(self) -> None:
    if self.store is None or self.drive is None:
      return
    self._store_clean = False
    try:
      tmp = self.store + '.tmp'
      with open(tmp, 'w') as f:
        json.dump({'drive': self.drive, 'off': self.off}, f)
      os.replace(tmp, self.store)
      self.store_error = ''
      self._unsaved = False
    except Exception as error:
      self.store_error = f'{type(error).__name__}: {error}'[:160]
      self._unsaved = True

  def _forget(self) -> None:
    if self.store is None:
      return
    try:
      os.unlink(self.store)
      self._store_clean = True
    except FileNotFoundError:
      self._store_clean = True
    except Exception as error:
      self.store_error = f'{type(error).__name__}: {error}'[:160]
