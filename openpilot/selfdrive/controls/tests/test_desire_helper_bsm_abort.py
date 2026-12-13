from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, BSM_ABORT_NO_LINES_MAX_S

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection

# left change, 2026-10-05 drive: the left line closes in, the model relabels it (the car centre crossed it)
APPROACH = [(-1.3, 1.9), (-0.9, 2.2), (-0.5, 2.7), (-0.34, 2.84)]
CROSSED = [(-2.5, 0.47), (-2.94, 0.16)]


class TestBsmAbort:
  """LaneChangeBsmAbort: a blind-spot signal coming on during laneChangeStarting turns the change back."""

  def setup_method(self):
    with patch('openpilot.selfdrive.controls.lib.desire_helper.Params'), \
         patch('openpilot.selfdrive.controls.lib.desire_helper.CommandReader') as reader:
      reader.return_value.read.return_value = None
      self.h = DesireHelper()
    self.h._update_params_periodic = lambda: None
    self.h._process_sides = lambda car, model, radar, **kwargs: None
    self.h._check_desire_state = lambda model, car, maneuver: None
    self.h.laneChangeNeedTorque = 0
    self.h.laneChangeBsd = 0
    self.h.laneLineCheck = 0
    self.h.laneChangeBsmAbort = True
    for side in (self.h.left, self.h.right):
      side.lane_available = True
      side.edge_available = False
      side.dist_to_edge_far = 2.0
      side.lane_change_available_geom = True
      side.lane_change_available = True
      side.side_object_detected = False
      side.bsd_hold_counter = 0
      side.bsd_detected_now = False
      side.lane_line_info_mod = 0
      side.lane_line_info_edge_detect = False
      side.lane_change_available_released = False
      side.lane_available_trigger = False
      side.lane_appeared = False
      side.lane_exist_count.counter = 10
    self.carrot_man = SimpleNamespace(atcType="", carrotCmdIndex=0, carrotCmd="", carrotArg="")

  def bsm(self, side, on):
    """What _process_sides makes of the signal: on now, held 2 s, and the side not available meanwhile."""
    s = self.h.left if side == "left" else self.h.right
    s.bsd_detected_now = on
    s.bsd_hold_counter = int(2.0 / DT_MDL) if on else 0
    s.lane_change_available = not on

  def update(self, blinker=True, lines=(-1.6, 1.9), prob=0.5, torque=0.0, pressed=False):
    car = SimpleNamespace(canValid=True, leftBlinker=blinker, rightBlinker=False, vEgo=90 / 3.6, aEgo=0.0,
                          trailerConnected=False, steeringTorque=torque, steeringPressed=pressed, blinkerLever=0,
                          leftBlinkerStalkCount=0, rightBlinkerStalkCount=0)
    model = SimpleNamespace(laneLines=[SimpleNamespace(y=[y]) for y in (-5.0, *lines, 5.0)]) if lines else SimpleNamespace()
    self.h.update(car, model, True, prob, self.carrot_man, SimpleNamespace())
    return self.h.lane_change_state

  def start(self, lines=(-1.6, 1.9)):
    self.update(blinker=False, lines=lines)
    assert self.update(lines=lines) == LCS.preLaneChange
    assert self.update(lines=lines) == LCS.laneChangeStarting
    self.update(lines=lines)

  def test_bsm_coming_on_before_the_crossing_turns_the_change_back(self):
    self.start()
    for lines in APPROACH[:2]:
      self.update(lines=lines)
    self.bsm("left", True)
    assert self.update(lines=APPROACH[2]) == LCS.preLaneChange   # blinker still on: waits like any blind-spot block
    assert self.h.bsm_aborted and self.h.desire == log.Desire.none
    assert self.update(lines=APPROACH[1]) == LCS.preLaneChange and not self.h.bsm_aborted
    for _ in range(int(3.0 / DT_MDL)):
      assert self.update() == LCS.preLaneChange              # held signal: no restart

  def test_with_the_lamp_out_it_ends_the_change(self):
    self.start()
    self.bsm("left", True)
    assert self.update(blinker=False) == LCS.off
    assert self.h.lane_change_direction == LCD.none and self.h.desire == log.Desire.none

  def test_after_the_crossing_it_carries_on(self):
    self.start()
    for lines in APPROACH + CROSSED:
      self.update(lines=lines)
    self.bsm("left", True)
    assert self.update(lines=CROSSED[-1]) == LCS.laneChangeStarting and not self.h.bsm_aborted

  @pytest.mark.parametrize("change", ["off", "ignore_bsd", "driver_pushes", "other_side"])
  def test_no_turn_back(self, change):
    if change == "off":
      self.h.laneChangeBsmAbort = False
    elif change == "ignore_bsd":
      self.h.laneChangeBsd = -1
    self.start()
    self.bsm("right" if change == "other_side" else "left", True)
    pushed = dict(torque=1.0, pressed=True) if change == "driver_pushes" else {}
    assert self.update(**pushed) == LCS.laneChangeStarting and not self.h.bsm_aborted

  def test_a_signal_already_on_at_the_start_counts_only_after_it_went_off(self):
    self.update(blinker=False)
    assert self.update() == LCS.preLaneChange
    self.bsm("left", True)
    assert self.update(torque=1.0, pressed=True) == LCS.laneChangeStarting   # the driver pushed it on
    for _ in range(5):
      assert self.update() == LCS.laneChangeStarting
    self.bsm("left", False)
    self.update()
    self.bsm("left", True)
    assert self.update() == LCS.preLaneChange and self.h.bsm_aborted        # a new car

  def test_without_lane_lines_only_the_start_turns_back(self):
    self.start(lines=None)
    for _ in range(int(BSM_ABORT_NO_LINES_MAX_S / DT_MDL) + 2):
      self.update(lines=None)
    self.bsm("left", True)
    assert self.update(lines=None) == LCS.laneChangeStarting and not self.h.bsm_aborted
    self.bsm("left", False)
    assert self.update(lines=APPROACH[1]) == LCS.laneChangeStarting
    self.bsm("left", True)
    assert self.update(lines=APPROACH[2]) == LCS.preLaneChange              # lines back, not crossed yet

  def test_without_lane_lines_early_signal_turns_back(self):
    self.start(lines=None)
    self.bsm("left", True)
    assert self.update(lines=None) == LCS.preLaneChange and self.h.bsm_aborted

  def test_it_tries_again_once_the_signal_is_released(self):
    self.start()
    self.bsm("left", True)
    assert self.update() == LCS.preLaneChange
    self.bsm("left", False)
    self.h.left.lane_change_available_released = True   # _process_sides: the hold ended, the side is free again
    assert self.update() == LCS.laneChangeStarting
