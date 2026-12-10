"""Trailblazer brake-release RES: re-engage cruise with a button press, not an
automatic enable request.

After a stop, the driver taps the gas and the stop hold releases (for the
Trailblazer, the gas override clears at_full_stop in that same command). If
the planner still wants to go (CC.cruiseControl.resume: lead departed or
green light), send RES_ACCEL once as a short burst like a human tap, so
cruise re-engages at the set speed and the car departs. That turns the
departure from two driver actions (gas, then RES) into one (gas only).

Why a button press, not the automatic resume path: AutoCruiseControl=0
blocks automatic cruise enable requests, but a RES button press counts as
manual, so it is not blocked. And RES sent while the hold is still active is
ignored by the ECM (hold interlock) -- a 60 s standstill in route 119 showed
about eleven brief RES bursts with the car never moving -- so the burst is
armed only on the hold-release edge, never during the hold.

Guards: Trailblazer only; only while the PCM ACC is still in STANDSTILL
(a re-engaged cruise ends the burst at once, so an extra RES can never bump
the set speed); at most three sends per release; never while faulted or
disengaged. A second gas tap re-arms a new burst; holding the gas does not
repeat it. No burst when the planner wants to stay stopped (red light, lead
still there), because resume is false then.
"""

BURST_SENDS = 3  # ~0.12 s at the 40 ms button cadence, like a human tap


class BrakeReleaseRes:
  def __init__(self):
    self.left = 0  # sends left in the current burst
    self.prev_at_full_stop = False

  def update(self, *, at_full_stop, gas_pressed, resume_wanted, pcm_standstill,
             acc_faulted, enabled):
    """Track the hold-release edge. Call once per longitudinal command, after
    the gas override and the stock longitudinal gate have set at_full_stop."""
    released = self.prev_at_full_stop and not at_full_stop
    self.prev_at_full_stop = at_full_stop
    if (released and gas_pressed and resume_wanted and pcm_standstill
            and not acc_faulted and enabled):
      self.left = BURST_SENDS
    # A re-engaged cruise (PCM leaves STANDSTILL), a fault, or disengaging
    # ends the burst at once.
    if not pcm_standstill or acc_faulted or not enabled:
      self.left = 0

  @property
  def send_now(self):
    return self.left > 0

  def mark_sent(self):
    if self.left > 0:
      self.left -= 1
