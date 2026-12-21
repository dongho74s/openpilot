"""Relaxed ATC start (2026-12-21): a target side that stays fully clear
for ATC_CLEAR_CONFIRM_S starts without the legacy last-lane arming /
lane-appeared edge, including left ATC (previously manual-only).
Safety holds (side object, BSD, close lead, low speed) still block.
DT_MDL is 0.05 s, so 1 s confirm = 20 frames.
"""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

PRE = log.LaneChangeState.preLaneChange
STARTING = log.LaneChangeState.laneChangeStarting


def make_car(v_kph=72.0):
  return SimpleNamespace(
    canValid=True, leftBlinker=False, rightBlinker=False,
    vEgo=v_kph / 3.6, aEgo=0.0, trailerConnected=False,
    steeringTorque=0.0, steeringPressed=False,
  )


def configure_clear_side(side):
  """Steady clear adjacent lane, but NOT last lane and no trigger edge:
  the legacy auto start would wait here forever."""
  side.lane_available = True
  side.edge_available = True
  side.dist_to_edge_far = 2.0
  side.lane_change_available_geom = True
  side.lane_change_available = True
  side.side_object_detected = False
  side.bsd_hold_counter = 0
  side.lane_line_info_mod = 0
  side.lane_line_info_edge_detect = False
  side.lane_change_available_released = False
  side.lane_available_trigger = False
  side.lane_appeared = False
  side.lane_exist_count.counter = 5  # not the last lane


class TestAtcRelax:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar, **kwargs: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper._atc_prev_x_dist_to_turn = 300
    configure_clear_side(self.helper.right)
    configure_clear_side(self.helper.left)
    self.carrot_man = SimpleNamespace(
      atcType="atc right", xDistToTurn=300,
      carrotCmdIndex=0, carrotCmd="", carrotArg="",
    )
    self.radar = SimpleNamespace()

  def update(self, car=None):
    self.helper.update(car or make_car(), SimpleNamespace(), True, 0.0,
                       self.carrot_man, self.radar)

  def run(self, n, **kwargs):
    for _ in range(n):
      self.update(**kwargs)

  def drive_to_pre(self):
    self.update()
    self.update()
    assert self.helper.lane_change_state == PRE

  def test_right_starts_after_clear_confirm(self):
    self.drive_to_pre()
    self.run(10)  # 0.5 s clear: not yet
    assert self.helper.lane_change_state == PRE
    self.run(15)  # past 1 s confirm
    assert self.helper.lane_change_state == STARTING

  def test_left_no_longer_manual_only(self):
    self.carrot_man.atcType = "atc left"
    self.drive_to_pre()
    self.run(25)
    assert self.helper.lane_change_state == STARTING

  def test_side_object_blocks_and_resets(self):
    self.drive_to_pre()
    self.run(15)
    self.helper.right.side_object_detected = True
    self.helper.right.lane_change_available = False
    self.run(25)
    assert self.helper.lane_change_state == PRE
    # Clear again: the timer restarted, needs a fresh full confirm.
    self.helper.right.side_object_detected = False
    self.helper.right.lane_change_available = True
    self.run(10)
    assert self.helper.lane_change_state == PRE
    self.run(15)
    assert self.helper.lane_change_state == STARTING

  def test_bsd_hold_blocks(self):
    self.helper.right.bsd_hold_counter = 10
    self.helper.right.lane_change_available = False
    self.drive_to_pre()
    self.run(40)
    assert self.helper.lane_change_state == PRE

  def test_close_lead_blocks(self):
    self.drive_to_pre()
    self.radar = SimpleNamespace(
      leadOne=SimpleNamespace(status=True, dRel=5.0, vLead=72.0 / 3.6))
    self.run(40)
    assert self.helper.lane_change_state != STARTING

  def test_low_speed_blocks(self):
    self.drive_to_pre()
    self.run(40, car=make_car(v_kph=20.0))
    assert self.helper.lane_change_state != STARTING
