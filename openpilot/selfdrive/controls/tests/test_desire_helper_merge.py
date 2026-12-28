"""ATC requests around a toll gate, and the motorway merge assist (HighwayMergeAssist)."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.merge_assist import (
  MERGE_ANNOUNCE_S, MERGE_CLEAR_S, MERGE_WINDOW_M, TollgatePassed,
)

OFF = log.LaneChangeState.off
STARTING = log.LaneChangeState.laneChangeStarting
LEFT = log.LaneChangeDirection.left
NONE = log.LaneChangeDirection.none


def make_car(kph=80.0, **kwargs):
  return SimpleNamespace(**{
    "canValid": True, "leftBlinker": False, "rightBlinker": False, "leftBlindspot": False, "rightBlindspot": False,
    "vEgo": kph / 3.6, "vCruise": 100.0, "aEgo": 0.0, "trailerConnected": False, "steeringTorque": 0.0, "steeringPressed": False
  , **kwargs})


class Base:
  def setup_method(self):
    h = self.helper = DesireHelper()
    h._update_params_periodic = lambda: None
    h._process_sides = lambda *args, **kwargs: None
    h._check_desire_state = lambda *args: None
    h.auto_overtake_enabled = False
    for side in (h.left, h.right):
      side.lane_available = side.edge_available = True
      side.lane_change_available_geom = side.lane_change_available = True
      side.lane_exist_count.counter = 20
      side.dist_to_edge = side.dist_to_edge_far = 8.0
    self.man = SimpleNamespace(atcType="none", xTurnInfo=-1, xDistToTurn=0, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.model = SimpleNamespace(leadsV3=[])
    self.category = 0

  def step(self, car=None, lateral=True):
    self.helper.update(car or make_car(), self.model, lateral, 1.0, self.man, SimpleNamespace(),
                       road_category=self.category)

  def seconds_to_start(self, limit_s=10.0, **kwargs):
    for i in range(round(limit_s / DT_MDL)):
      self.step(**kwargs)
      if self.helper.lane_change_state == STARTING:
        return (i + 1) * DT_MDL
    return None


class TestAtcRequestKept(Base):
  @pytest.mark.parametrize("atc_type", ["atc left", "atc right", "fork right"])
  def test_request_that_began_too_slow_starts_afterwards(self, atc_type):
    self.man.atcType, self.man.xDistToTurn = atc_type, 300
    for _ in range(100):
      self.step(make_car(20))
    assert self.helper.lane_change_state == OFF
    assert self.seconds_to_start(3.0) is not None

  def test_change_turned_back_for_safety_is_tried_again(self):
    self.man.atcType, self.man.xDistToTurn = "atc left", 300
    assert self.seconds_to_start() is not None
    self.helper.left.side_object_detected, self.helper.left.lane_change_available = True, False
    for _ in range(20):
      self.step()
      assert self.helper.lane_change_state != STARTING
    self.helper.left.side_object_detected, self.helper.left.lane_change_available = False, True
    assert self.seconds_to_start(3.0) is not None

  def test_driver_cancel_is_not_retried(self):
    self.man.atcType, self.man.xDistToTurn = "atc left", 300
    assert self.seconds_to_start() is not None
    self.step(car=make_car(steeringPressed=True, steeringTorque=-100.0))
    assert self.seconds_to_start(car=make_car()) is None


class TestSecondChange(Base):
  """The fork right after a toll gate two lanes over, 2026-12-27 19:36."""
  def first_change(self, tollgate=True):
    if tollgate:
      self.man.xTurnInfo, self.man.xDistToTurn = 6, 5
      self.step()
    self.man.atcType, self.man.xTurnInfo, self.man.xDistToTurn = "fork left", 3, 300
    assert self.seconds_to_start() is not None
    prob = 0.0
    for _ in range(100):
      self.helper.update(make_car(), self.model, True, prob, self.man, SimpleNamespace(), road_category=None)
      if self.helper.lane_change_state == log.LaneChangeState.preLaneChange:
        break
    assert self.helper.lane_change_state == log.LaneChangeState.preLaneChange

  def test_after_a_toll_gate_it_needs_no_push(self):
    self.first_change()
    assert self.seconds_to_start() == pytest.approx(1.0, abs=0.15)

  def test_elsewhere_it_waits_for_the_push(self):
    self.first_change(tollgate=False)
    assert self.seconds_to_start() is None
    assert self.seconds_to_start(car=make_car(steeringPressed=True, steeringTorque=100.0)) is not None

  @pytest.mark.parametrize("block", [
    lambda h: setattr(h.left.lane_exist_count, "counter", -20),
    lambda h: setattr(h.left, "lane_available", False),
    lambda h: (setattr(h.left, "side_object_detected", True), setattr(h.left, "lane_change_available", False)),
  ])
  def test_only_into_a_lane_that_is_seen_and_clear(self, block):
    self.first_change()
    block(self.helper)
    assert self.seconds_to_start() is None

  def test_the_stretch_ends(self):
    self.first_change()
    self.helper.atc_tollgate_left_m = 0.0
    assert self.seconds_to_start() is None

  def gap(self, seconds, after_m):
    self.man.atcType, self.man.xTurnInfo, self.man.xDistToTurn = "none", -1, 0
    for _ in range(round(seconds / DT_MDL)):
      self.step()
    self.man.atcType, self.man.xTurnInfo, self.man.xDistToTurn = "fork left", 3, after_m

  def test_guidance_that_blinks_does_not_skip_the_push(self):
    self.first_change(tollgate=False)
    self.gap(0.4, 330)
    assert self.seconds_to_start() is None

  @pytest.mark.parametrize("gap", [(5.0, 290), (0.4, 900)])
  def test_a_new_guidance_starts_afresh(self, gap):
    self.first_change(tollgate=False)
    self.gap(*gap)
    assert self.seconds_to_start() is not None


class TestTooLate(Base):
  @pytest.mark.parametrize("dist", [43, 5, 0, -6])
  def test_no_change_starts_at_the_split(self, dist):
    self.man.atcType, self.man.xTurnInfo, self.man.xDistToTurn = "fork left", 3, dist
    assert self.seconds_to_start(car=make_car(54.3)) is None
    assert self.seconds_to_start(car=make_car(54.3, steeringPressed=True, steeringTorque=100.0)) is not None

  def test_toll_gate_distance_does_not_count(self):
    # just past the gate: ATC steers for the next maneuver while xDistToTurn is still the gate's
    self.man.atcType, self.man.xTurnInfo, self.man.xDistToTurn = "fork left", 6, -2
    assert self.seconds_to_start() is not None


class TestMerge(Base):
  def setup_method(self):
    super().setup_method()
    self.helper.merge_assist_enabled = True
    self.helper.right.lane_exist_count.counter = -20   # rightmost lane
    self.helper.right.dist_to_edge = 1.5

  def pass_tollgate(self, kph=30.0):
    self.man.xTurnInfo, self.man.xDistToTurn = 6, 5
    self.step(make_car(kph))
    self.man.xDistToTurn = 0
    self.step(make_car(kph))

  def test_signals_first_then_changes_left_once(self):
    self.pass_tollgate()
    lit = None
    for i in range(200):
      self.step()
      if lit is None and self.helper.blinker_hold_direction == LEFT:
        lit = i
      if self.helper.lane_change_state == STARTING:
        break
    assert self.helper.lane_change_state == STARTING and self.helper.lane_change_direction == LEFT
    assert lit * DT_MDL == pytest.approx(MERGE_CLEAR_S, abs=0.11)
    assert (i - lit) * DT_MDL >= MERGE_ANNOUNCE_S
    self.helper.lane_change_state = OFF
    assert self.seconds_to_start(20.0) is None

  def test_ordinary_road_to_motorway(self):
    self.category = 3
    self.step()
    self.category = 0
    assert self.seconds_to_start() is not None

  def test_toll_gate_is_enough_without_a_road_class(self):
    # the navigation never sent one in two hours on 2026-12-27
    self.category = None
    self.pass_tollgate()
    assert self.seconds_to_start() is not None

  def test_nothing_without_a_road_class_or_a_toll_gate(self):
    self.category = None
    assert self.seconds_to_start(30.0) is None

  def test_never_without_an_entry(self):
    assert self.seconds_to_start(30.0) is None

  def test_window_ends(self):
    self.pass_tollgate()
    self.helper.left.lane_exist_count.counter = -20
    for _ in range(round(MERGE_WINDOW_M / (80 / 3.6) / DT_MDL) + 5):
      self.step()
    self.helper.left.lane_exist_count.counter = 20
    assert self.seconds_to_start() is None

  @pytest.mark.parametrize("block", [
    lambda t: setattr(t.helper, "merge_assist_enabled", False),
    lambda t: setattr(t, "category", 3),
    lambda t: setattr(t.helper.right.lane_exist_count, "counter", 20),
    lambda t: setattr(t.helper.left.lane_exist_count, "counter", -20),
    lambda t: setattr(t.helper.left, "lane_line_info_mod", 1),
    lambda t: setattr(t.helper.left, "bsd_hold_counter", 10),
    lambda t: setattr(t.helper.left, "side_object_detected", True),
    lambda t: setattr(t.helper.left, "lane_change_available", False),
    lambda t: t.model.leadsV3.append(SimpleNamespace(prob=0.9, x=[5.0], y=[-3.5])),
    lambda t: (setattr(t.man, "xTurnInfo", 2), setattr(t.man, "xDistToTurn", 500)),
  ])
  def test_blocked(self, block):
    self.pass_tollgate()
    block(self)
    assert self.seconds_to_start() is None

  def test_car_on_the_right_does_not_block(self):
    self.pass_tollgate()
    self.model.leadsV3.append(SimpleNamespace(prob=0.9, x=[5.0], y=[3.5]))
    assert self.seconds_to_start() is not None

  @pytest.mark.parametrize("car", [make_car(50.0), make_car(leftBlindspot=True)])
  def test_blocked_by_car_state(self, car):
    self.pass_tollgate()
    assert self.seconds_to_start(car=car) is None

  def test_blind_spot_during_the_signal_restarts_it(self):
    self.pass_tollgate()
    for _ in range(round((MERGE_CLEAR_S + 2.0) / DT_MDL)):
      self.step()
    self.step(make_car(leftBlindspot=True))
    assert self.helper.blinker_hold_direction == NONE
    assert self.seconds_to_start() >= MERGE_CLEAR_S + MERGE_ANNOUNCE_S - 0.1

  @pytest.mark.parametrize("cancel", [{"steeringPressed": True, "steeringTorque": -100.0}, {"rightBlinker": True}])
  def test_driver_cancels_the_signal(self, cancel):
    self.pass_tollgate()
    for _ in range(round((MERGE_CLEAR_S + 1.0) / DT_MDL)):
      self.step()
    assert self.helper.blinker_hold_direction == LEFT
    self.step(make_car(**cancel))
    assert self.seconds_to_start() is None

  def test_driver_counter_steer_cancels_the_change(self):
    self.pass_tollgate()
    assert self.seconds_to_start() is not None
    for _ in range(10):
      self.step()
    self.step(make_car(steeringPressed=True, steeringTorque=-100.0))
    assert self.helper.lane_change_state == OFF
    assert self.seconds_to_start() is None


def test_tollgate_passed_once():
  gate = TollgatePassed()
  assert [gate.update(6, d) for d in (300, 50, 0, -20)] == [False, False, True, False]
  assert gate.update(1, 300) is False
  # the navigation goes on to the next maneuver just before the gate
  assert [gate.update(6, 60), gate.update(1, 300), gate.update(1, 290)] == [False, True, False]
  # a reroute far from the gate is no passage
  assert [gate.update(6, 800), gate.update(1, 300)] == [False, False]
