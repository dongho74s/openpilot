"""Parked with the ignition on: in P, stopped and not engaged for PARKED_HOLD_S. The manager decides it at 2 Hz.

A comma that powers off with the ignition is never offroad, so jobs that waited for offroad (downloading and compiling
a driving model, ...) never ran on it. Those jobs may also run while parked.

The manager keeps the decision in memory for its own run conditions (offroad_or_parked) and rewrites a small state file
in shared memory every loop. Other processes read that file and stop as soon as it says no or stops being fresh, so a
failed write or a stalled manager can never leave a stale "parked". Leaving P, rolling, engaging, or carState going stale
ends parked at once; a gap in the manager's own loop starts the hold over.

Jobs may run when the car is off (not started and no ignition) or parked. With the ignition on but not started (booting,
too hot) they do not run.
"""
import json
import os
import time

from openpilot.cereal import car

GearShifter = car.CarState.GearShifter

PARKED_HOLD_S = 5.0     # passing through P (a three-point turn) must not start a compile
MAX_LOOP_GAP_S = 1.5    # the manager loop runs at 2 Hz; a longer gap means nothing was watched meanwhile
MAX_CARSTATE_LAG_NS = int(0.3e9)
STALE_S = 2.0           # a state file older than this is not trusted
STATE_NAME = "carrot_parked.json"

_allowed = False        # the manager's own latest decision (offroad_or_parked runs inside the manager)
_drive: float | None = None   # when the ignition last came on: one drive, for jobs that wait for the next one


def state_path() -> str:
  # Paths.shm_path() without importing the hardware layer into Carrot Web: /dev/shm on the comma, /tmp on a Mac
  return os.path.join("/dev/shm" if os.path.isdir("/dev/shm") else "/tmp", STATE_NAME)


def parked_now(started: bool, sm) -> bool:
  """This instant: ignition on, carState and selfdriveState current, in P at a standstill and not moving, openpilot not
  engaged and nothing actuating. Unknown counts as not parked."""
  if not started or not (sm.alive['carState'] and sm.valid['carState'] and sm.alive['selfdriveState']):
    return False
  # the carState the manager holds must be about as new as the deviceState that woke it (same clock)
  if abs(sm.logMonoTime['deviceState'] - sm.logMonoTime['carState']) > MAX_CARSTATE_LAG_NS:
    return False
  cs, ss = sm['carState'], sm['selfdriveState']
  cc_active = sm.alive['carControl'] and (sm['carControl'].enabled or sm['carControl'].latActive or sm['carControl'].longActive)
  return (cs.gearShifter == GearShifter.park and cs.standstill and abs(cs.vEgoRaw) < 0.1 and
          not (ss.enabled or ss.active or cc_active))


class ParkedGate:
  def __init__(self, hold_s: float = PARKED_HOLD_S, max_gap_s: float = MAX_LOOP_GAP_S):
    self.hold_s = hold_s
    self.max_gap_s = max_gap_s
    self.since: float | None = None
    self.last: float | None = None
    self.parked = False

  def update(self, started: bool, sm, now: float) -> bool:
    gap = self.last is not None and now - self.last > self.max_gap_s
    self.last = now
    if not parked_now(started, sm):
      self.since = None
    elif gap or self.since is None:
      self.since = now  # a stall in the manager loop: nothing was watched, so the hold starts over
    self.parked = self.since is not None and now - self.since >= self.hold_s
    return self.parked


def publish(started: bool, ignition: bool, parked: bool, known: bool = True, path: str | None = None,
            now: float | None = None) -> None:
  """Manager, every loop: remember the decision and rewrite the state file (tmpfs, no flash wear). known: deviceState
  has arrived; before that the car is not taken to be off. With the ignition on but not started (booting, too hot)
  nothing runs."""
  global _allowed, _drive
  now = time.monotonic() if now is None else now
  on = bool(started or ignition)
  if not on:
    _drive = None
  elif _drive is None:
    _drive = now
  _allowed = bool(known and (parked or not on))
  path = path or state_path()
  data = {"t": now, "started": bool(started), "ignition": bool(ignition), "parked": bool(parked), "allowed": _allowed,
          "drive": _drive}
  try:
    tmp = f"{path}.{os.getpid()}.tmp"
    with open(tmp, "w") as f:
      json.dump(data, f)
    os.replace(tmp, path)
  except OSError:
    pass  # readers see the old file go stale and stop


def offroad_or_parked(started: bool, params, CP) -> bool:
  """Manager run condition for offroad-only jobs that are also safe to run parked with the ignition on."""
  return _allowed


def read_state(path: str | None = None, now: float | None = None) -> dict | None:
  """The manager's latest decision, or None when missing, unreadable or older than STALE_S."""
  try:
    with open(path or state_path()) as f:
      data = json.load(f)
    age = (time.monotonic() if now is None else now) - float(data["t"])
    if not 0.0 <= age <= STALE_S:
      return None
    return data
  except (OSError, ValueError, KeyError, TypeError):
    return None


def job_allowed(state: dict | None = None, path: str | None = None) -> bool:
  """For a running job to check itself: the car off, or parked with the ignition on, said by a fresh state file."""
  state = read_state(path) if state is None else state
  return bool(state and state.get("allowed"))


def parked_fresh(path: str | None = None) -> bool:
  """For Carrot Web: parked with the ignition on right now, said by a fresh state file."""
  state = read_state(path)
  return bool(state and state.get("parked") and state.get("allowed"))


def ignition_on(state: dict | None) -> bool:
  """Whether the driving processes may be up (resource limits apply). Unknown counts as on."""
  return state is None or bool(state.get("ignition") or state.get("started"))
