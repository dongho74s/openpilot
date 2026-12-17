"""Parked with the ignition on: in P, stopped and not engaged for PARKED_HOLD_S. The manager decides it (2 Hz).

A comma that powers off with the ignition is never offroad, so jobs that waited for offroad (downloading and compiling
a driving model, ...) never ran on it. Those jobs may also run while parked. Leaving P, rolling, engaging, or carState or
selfdriveState going stale ends it at once; the manager then stops the jobs and they also poll IsParked themselves.
"""
from openpilot.cereal import car

GearShifter = car.CarState.GearShifter

PARKED_HOLD_S = 5.0  # passing through P (a three-point turn) must not start a compile


def parked_now(started: bool, sm) -> bool:
  """This instant: ignition on, carState and selfdriveState current, in P at a standstill, openpilot not engaged and
  nothing actuating. Unknown counts as not parked."""
  if not started or not (sm.alive['carState'] and sm.valid['carState'] and sm.alive['selfdriveState']):
    return False
  cs, ss = sm['carState'], sm['selfdriveState']
  cc_active = sm.alive['carControl'] and (sm['carControl'].enabled or sm['carControl'].latActive or sm['carControl'].longActive)
  return cs.gearShifter == GearShifter.park and cs.standstill and not (ss.enabled or ss.active or cc_active)


class ParkedGate:
  def __init__(self, hold_s: float = PARKED_HOLD_S):
    self.hold_s = hold_s
    self.since: float | None = None
    self.parked = False

  def update(self, started: bool, sm, now: float) -> bool:
    if parked_now(started, sm):
      if self.since is None:
        self.since = now
      self.parked = now - self.since >= self.hold_s
    else:
      self.since = None
      self.parked = False
    return self.parked


def offroad_or_parked(started: bool, params, CP) -> bool:
  """Manager run condition for offroad-only jobs that are also safe to run parked with the ignition on."""
  return not started or params.get_bool("IsParked")


def job_allowed(params) -> bool:
  """For a running job to check itself: offroad, or parked with the ignition on. Params it cannot read stop it."""
  try:
    return not params.get_bool("IsOnroad") or params.get_bool("IsParked")
  except Exception:
    return False
