"""Stopped-car notices (user request 2026-12-11): stopped behind a lead, the driver hears when it drives off; stopped at
a red light with no car ahead, the driver hears when the driving model sees it turn green.

Alerts only. selfdrived raises leadDeparting or greenLight for one frame and the alert's duration keeps it on screen
(events.py); nothing here feeds the planner or the car. Both run engaged or not, once per stop, and only while the car
stands still in a forward gear. StopDepartAlert picks them: 0 off, 1 lead only, 2 green only, 3 both (default).

Lead: the car stands still behind a stopped radar lead 0.5-25 m ahead whose reading has held steady (no jump of
LEAD_JUMP_M between frames) for LEAD_STEADY_S. Its closest such distance is the base. It fires once the lead pulls away:
faster than LEAD_GO_MPS and LEAD_GO_M beyond the base, held LEAD_GO_HOLD_S with no jump. The steady wait skips the
radar speed jitter of the moment the car stops (gm/auto_resume.py saw it read as a departure) and a radar target that
hops around (Malibu ASCM log 0000004a--4: a stopped 13-28 m target jumping several metres a sample with vLeadK 4.0).
LEAD_GO_M and LEAD_GO_MPS sit above a queue creeping forward (0000043--11: the lead rolled 2.8 m at about 1 m/s and
stopped again). Replayed over 108 stops of Traverse, Malibu and Bolt logs (2026-12-11), all 15 notices were real
departures: the car itself moved off 0.7-5.5 s later, or the log ended with the lead still pulling away.

Green: longitudinalPlan.trafficState is the planner's model reading (carrot_functions check_model_stopping, or the
signal start guard): red while the model plans to stay, green once it plans to go. While standing still with no radar
lead within NO_LEAD_M it must read red for RED_ARM_S, then green for GREEN_HOLD_S. A lead that close owns the stop
(its departure is the lead notice), and its moves would also turn the model green. TrafficLightDetectMode 0 or the
High driving mode keep trafficState off, so no green notice then."""
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName

MODE_LEAD = 1
MODE_GREEN = 2
MODE_DEFAULT = MODE_LEAD | MODE_GREEN

TRAFFIC_RED = 1
TRAFFIC_GREEN = 2

STOP_SETTLE_S = 1.0
LEAD_MIN_M = 0.5
LEAD_MAX_M = 25.0
LEAD_STOPPED_MPS = 0.5
LEAD_GO_MPS = 1.5
LEAD_GO_M = 2.5
LEAD_GO_HOLD_S = 0.3
LEAD_JUMP_M = 1.0
LEAD_STEADY_S = 1.0
LEAD_TRACK_MAX_M = 40.0
NO_LEAD_M = 30.0
RED_ARM_S = 1.5
GREEN_HOLD_S = 0.3


def stop_depart_mode(value) -> int:
  """StopDepartAlert as stored; anything unreadable or out of range is the default (both on)."""
  try:
    mode = int(value)
  except (TypeError, ValueError):
    return MODE_DEFAULT
  return mode if 0 <= mode <= MODE_DEFAULT else MODE_DEFAULT


def read_stop_depart_mode(params) -> int:
  """StopDepartAlert from Params. A params library built before the key existed raises UnknownKeyName; selfdrived
  must keep running then (with the default), so any failure reads as the default."""
  try:
    return stop_depart_mode(params.get("StopDepartAlert", return_default=True))
  except Exception:
    return MODE_DEFAULT


class StopDepartNotice:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.stopped_for = 0.0
    self.done = False  # one notice per stop, and none once the driver presses the gas
    self.lead_base: float | None = None
    self.lead_prev_d: float | None = None
    self.lead_steady_for = 0.0
    self.lead_going_for = 0.0
    self.red_for = 0.0
    self.green_armed = False
    self.green_for = 0.0

  def update(self, dt: float, *, mode: int, stopped: bool, gas: bool, radar_ok: bool, lead_status: bool,
             d_rel: float, v_lead: float, plan_ok: bool, traffic_state: int):
    """One selfdrived frame. stopped: carState.standstill in a forward gear. Returns leadDeparting, greenLight or None."""
    if not stopped:
      self.reset()
      return None
    self.stopped_for += dt
    if gas:
      self.done = True
    if self.done or mode == 0:
      return None

    lead_seen = radar_ok and lead_status
    lead_near = lead_seen and d_rel < NO_LEAD_M

    if mode & MODE_LEAD and radar_ok:
      smooth = lead_seen and self.lead_prev_d is not None and abs(d_rel - self.lead_prev_d) < LEAD_JUMP_M
      self.lead_prev_d = d_rel if lead_seen else None
      still = smooth and LEAD_MIN_M < d_rel < LEAD_MAX_M and abs(v_lead) < LEAD_STOPPED_MPS
      self.lead_steady_for = self.lead_steady_for + dt if still else 0.0
      if self.stopped_for >= STOP_SETTLE_S and self.lead_steady_for >= LEAD_STEADY_S:
        self.lead_base = d_rel if self.lead_base is None else min(self.lead_base, d_rel)
      going = (self.lead_base is not None and smooth and d_rel < LEAD_TRACK_MAX_M and v_lead > LEAD_GO_MPS
               and d_rel - self.lead_base > LEAD_GO_M)
      self.lead_going_for = self.lead_going_for + dt if going else 0.0
      if self.lead_going_for >= LEAD_GO_HOLD_S:
        self.done = True
        return EventName.leadDeparting

    if mode & MODE_GREEN:
      if lead_near or not radar_ok or not plan_ok:
        # A lead this close (or no radar to rule one out) owns the stop; a stale plan proves nothing.
        self.red_for, self.green_armed, self.green_for = 0.0, False, 0.0
        return None
      if traffic_state == TRAFFIC_RED and self.stopped_for >= STOP_SETTLE_S:
        self.red_for += dt
        self.green_armed = self.green_armed or self.red_for >= RED_ARM_S
      elif traffic_state != TRAFFIC_GREEN:
        self.red_for = 0.0
      self.green_for = self.green_for + dt if traffic_state == TRAFFIC_GREEN else 0.0
      if self.green_armed and self.green_for >= GREEN_HOLD_S:
        self.done = True
        return EventName.greenLight
    return None
