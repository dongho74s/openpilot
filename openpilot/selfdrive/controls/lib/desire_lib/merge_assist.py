"""Left change out of an entry lane onto a motorway (HighwayMergeAssist, user request 2026-12-27).

The navigation gives no maneuver for a merge, so ATC never asks for one and the car stayed in the entry lane until it
ran out. After a toll gate, or once the navigation's road class turns into a motorway, this asks for one left change as
soon as the car is in the rightmost lane, a lane is seen on the left and nothing is seen in it.

What it cannot know: most GM cars report no line type (carState.leftLaneLine stays 0), so there "dashed" only means
"not reported solid"; and a car coming up fast from behind is seen only once it is in the blind-spot zone. So it signals
MERGE_ANNOUNCE_S first, for the driver to check the mirror, and any steering or signal the other way ends it.
"""
from openpilot.common.realtime import DT_MDL

MOTORWAY_CATEGORIES = (0, 1)       # TMAP roadCategory: expressway, urban expressway
TOLLGATE = 6                       # carrotMan.xTurnInfo
TOLLGATE_NEAR_M = 100.0            # guidance that moves on from a toll gate this close to it: the gate was passed
# intersection turns and a right fork ahead: moving left would be the wrong way or for nothing
CONFLICTING_TURNS = (1, 2, 4)
CONFLICT_DIST_M = 1000.0
MERGE_WINDOW_M = 2000.0            # driven since the toll gate / the motorway began
MERGE_MIN_SPEED = 60.0 / 3.6
MERGE_CLEAR_S = 1.0                # everything clear this long before the signal starts
MERGE_ANNOUNCE_S = 3.0             # signal this long, still clear, before the change may start
MERGE_START_TIMEOUT_S = 3.0        # the change has not started this long after that: give up


class TollgatePassed:
  """True on the update in which a toll gate the navigation announced has been passed."""
  def __init__(self):
    self.ahead_m = None   # distance to the announced gate, None without one or once it is passed

  def update(self, turn_info: int, dist_m: float) -> bool:
    if turn_info == TOLLGATE and dist_m > 0:
      self.ahead_m = dist_m
      return False
    # at the gate, or the navigation went on to the next maneuver just before it
    passed = self.ahead_m is not None and (turn_info == TOLLGATE or self.ahead_m <= TOLLGATE_NEAR_M)
    self.ahead_m = None
    return passed


class MergeAssist:
  def __init__(self):
    self.tollgate = TollgatePassed()
    self.last_category = None
    self.from_gate = False     # this window began at a toll gate
    self.left_m = 0.0          # distance left in which a merge may be asked for
    self.state = "off"         # off -> announcing (signal only) -> requesting (the FSM may start the change)
    self.timer = 0.0
    self.clear_s = 0.0

  @property
  def active(self) -> bool:
    return self.state != "off"

  @property
  def requesting(self) -> bool:
    return self.state == "requesting"

  def _idle(self):
    self.state = "off"
    self.timer = self.clear_s = 0.0

  def finish(self):
    """Changed, cancelled or given up: nothing more until the next toll gate or motorway entry."""
    self._idle()
    self.left_m = 0.0

  def update(self, *, enabled: bool, v_ego: float, category, turn_info: int, turn_dist: float,
             driver_cancel: bool, clear: bool, start_delay: float = 0.0) -> None:
    """clear: the caller's lane, line, obstacle and safety conditions for a left change all hold this frame.
    start_delay: LaneChangeDelay (s), which the FSM still waits once asked."""
    gate = entered = self.tollgate.update(turn_info, turn_dist)
    if category is not None:
      entered = entered or (category in MOTORWAY_CATEGORIES and self.last_category is not None and
                            self.last_category not in MOTORWAY_CATEGORIES)
      self.last_category = category
    if entered:
      self.from_gate = gate
    # TMAP may never send the road class (2026-12-27: not once in two hours). After a toll gate the speed has to do.
    motorway = category in MOTORWAY_CATEGORIES or (category is None and self.from_gate)
    self.left_m = MERGE_WINDOW_M if entered else max(0.0, self.left_m - v_ego * DT_MDL)

    if not enabled or driver_cancel:
      self.finish()
      return
    conflict = turn_info in CONFLICTING_TURNS and 0 < turn_dist < CONFLICT_DIST_M
    if not (clear and self.left_m > 0 and motorway and v_ego >= MERGE_MIN_SPEED and not conflict):
      self._idle()   # may start over, with a full announcement, while the window lasts
      return

    if self.state == "off":
      self.clear_s += DT_MDL
      if self.clear_s >= MERGE_CLEAR_S:
        self.state, self.timer = "announcing", 0.0
      return
    self.timer += DT_MDL
    if self.state == "announcing" and self.timer >= MERGE_ANNOUNCE_S:
      self.state, self.timer = "requesting", 0.0
    elif self.state == "requesting" and self.timer >= MERGE_START_TIMEOUT_S + start_delay:
      self.finish()
