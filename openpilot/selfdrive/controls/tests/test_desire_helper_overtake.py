"""Tests for the automatic left-lane overtake in DesireHelper.

The overtake triggers when the lead car is at least 20 km/h slower than the
cruise set speed: it announces with the existing lane-change notification
(left blinker), waits 2 seconds, then arms the normal auto-lane-change path.
A solid centre line (left lane_change_available False) blocks the overtake
before it is even announced.

The return (TestAutoOvertakeReturn) covers the trip back to the original
(right) lane after an overtake: after 7 s in the left lane, with no car
within 10 m ahead or behind in the right lane (model box) and no slower car
ahead in the right lane, it announces with the right blinker for 5 s, arms
the auto-lane-change path, and hands over to the FSM. Any doubt — solid
right line, a car seen on the right, driver input, ATC, or the 30 s return
timeout — keeps the car in the left lane.
"""
import json
import sys
from pathlib import Path
from types import ModuleType, SimpleNamespace

# The compiled params extension is not built on this VM (pre-existing: the
# stock test_desire_helper.py fails the same way). Stub it so DesireHelper
# can be imported here; the overtake logic itself does not touch Params.
if "openpilot.common.params_pyx" not in sys.modules:
  _params_pyx = ModuleType("openpilot.common.params_pyx")

  class _Stub:
    pass

  _params_pyx.Params = _Stub
  _params_pyx.ParamKeyFlag = _Stub
  _params_pyx.ParamKeyType = _Stub
  _params_pyx.UnknownKeyName = Exception
  sys.modules["openpilot.common.params_pyx"] = _params_pyx

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import (
  DesireHelper,
  preparation_blinker_hold,
  OVERTAKE_ANNOUNCE_S,
  OVERTAKE_LEFT_BOX_M,
  OVERTAKE_RETURN_ANNOUNCE_S,
  OVERTAKE_RETURN_ARMED_TIMEOUT_S,
  OVERTAKE_RETURN_BOX_M,
  OVERTAKE_RETURN_COOLDOWN_S,
  OVERTAKE_RETURN_TIMEOUT_S,
  OVERTAKE_RETURN_WAIT_S,
)
from openpilot.selfdrive.controls.lib.desire_lib.constants import LaneChangeDirection


def make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0, left_blinker=False, right_blinker=False,
                   steering_pressed=False, steering_torque=0.0, trailer_connected=False,
                   right_blindspot=False):
  return SimpleNamespace(
    vEgo=v_ego_kph / 3.6,
    vCruise=v_cruise_kph,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    steeringPressed=steering_pressed,
    steeringTorque=steering_torque,
    trailerConnected=trailer_connected,
    rightBlindspot=right_blindspot,
  )


def make_model_data(left_box_lead=False, right_box_lead=False,
                    right_ahead_slow_lead=False, right_ahead_fast_lead=False,
                    lane_lines=True):
  """Fake ModelDataV2: lane lines (0 left outer, 1 left current, 2 right
  current, 3 right outer) and model leads in the adjacent lanes.

  left/right_box_lead: a car 5 m ahead in that lane, inside the 10 m box.
  right_ahead_slow_lead: a car 30 m ahead in the right lane at 70 km/h
  (slower than ego 100 km/h). right_ahead_fast_lead: same spot at 110 km/h.
  """
  if lane_lines:
    lines = [
      SimpleNamespace(y=[-5.4]),   # left outer (model y is + to the right)
      SimpleNamespace(y=[-1.8]),   # left current
      SimpleNamespace(y=[1.8]),    # right current
      SimpleNamespace(y=[5.4]),    # right outer
    ]
  else:
    lines = []
  leads = []
  if left_box_lead:
    leads.append(SimpleNamespace(prob=0.9, x=[5.0], y=[-3.5], v=[100.0 / 3.6]))
  if right_box_lead:
    leads.append(SimpleNamespace(prob=0.9, x=[5.0], y=[3.5], v=[100.0 / 3.6]))
  if right_ahead_slow_lead:
    leads.append(SimpleNamespace(prob=0.9, x=[30.0], y=[3.5], v=[70.0 / 3.6]))
  if right_ahead_fast_lead:
    leads.append(SimpleNamespace(prob=0.9, x=[30.0], y=[3.5], v=[110.0 / 3.6]))
  return SimpleNamespace(laneLines=lines, leadsV3=leads)


def make_carrot_man(atc_type=""):
  return SimpleNamespace(atcType=atc_type)

def make_model_plan(stop_x_m=30.0, end_speed_kph=0.0, ego_kph=70.0, cruising=False):
  """Fake ModelDataV2 plan for the signal-stop guard: position.x ramps to the
  planned stop point (or keeps going when cruising), velocity.x eases from
  ego speed to the end speed, position.y stays on the lane centre."""
  n = 33
  if cruising:
    x = [float(i * 5.0) for i in range(n)]
    v = [ego_kph / 3.6] * n
  else:
    x = [stop_x_m * min(1.0, i / 10.0) for i in range(n)]
    v0 = ego_kph / 3.6
    v1 = end_speed_kph / 3.6
    v = [v0 + (v1 - v0) * (i / (n - 1)) for i in range(n)]
  y = [0.0] * n
  return SimpleNamespace(
    position=SimpleNamespace(x=x, y=y),
    velocity=SimpleNamespace(x=v),
  )


def make_radar_state(lead_speed_kph=None, lead_dist_m=70.0):
  if lead_speed_kph is None:
    lead = SimpleNamespace(status=False, vLead=0.0, dRel=0.0)
  else:
    lead = SimpleNamespace(status=True, vLead=lead_speed_kph / 3.6, dRel=lead_dist_m)
  return SimpleNamespace(leadOne=lead)


class TestAutoOvertake:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    # Left lane available (dashed line, clear) by default.
    self.helper.left.lane_change_available = True
    self.helper.left.lane_change_available_geom = True
    self.helper.lane_change_state = log.LaneChangeState.off

  def overtake(self, car, radar, lateral_active=True, signal_stop=False, model=None):
    self.helper._update_auto_overtake(car, model or make_model_data(), radar,
                                      lateral_active, signal_stop=signal_stop)

  def signal_stop(self, plan, car, radar):
    return self.helper._model_signal_stop(plan, car, radar)

  def test_triggers_when_lead_is_20kph_slower(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=80.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"
    assert self.helper.carrot_blinker_state == 1  # BLINKER_LEFT
    assert self.helper.carrot_lane_change_count > 0

  def test_no_trigger_when_lead_only_10kph_slower(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=90.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"

  def test_no_trigger_without_lead(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=None)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"

  def test_no_trigger_when_left_line_is_solid(self):
    # Solid centre line: left lane change unavailable.
    self.helper.left.lane_change_available = False
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"
    assert self.helper.carrot_lane_change_count == 0

  def test_no_trigger_when_car_in_left_box(self):
    # A car 5 m ahead in the left lane (inside the 10 m box) blocks the
    # overtake trigger; once the box is clear it triggers.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, model=make_model_data(left_box_lead=True))
    assert self.helper._overtake_state == "off"
    assert self.helper.carrot_lane_change_count == 0
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"

  def test_no_trigger_when_too_close_behind_lead(self):
    # 100 km/h vs a 70 km/h lead needs >= 58 m to start (closing TTC);
    # at 30 m the overtake must not begin right behind the lead.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0, lead_dist_m=30.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"
    # Once the gap opens past the minimum it triggers.
    radar = make_radar_state(lead_speed_kph=70.0, lead_dist_m=60.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"

  def test_cancels_when_gap_closes_during_announcement(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    self.overtake(car, make_radar_state(lead_speed_kph=70.0, lead_dist_m=70.0))
    assert self.helper._overtake_state == "announcing"
    self.overtake(car, make_radar_state(lead_speed_kph=70.0, lead_dist_m=40.0))
    assert self.helper._overtake_state == "off"

  def test_no_trigger_when_ego_too_slow(self):
    car = make_car_state(v_ego_kph=50.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"

  def test_no_trigger_when_not_lateral_active(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, lateral_active=False)
    assert self.helper._overtake_state == "off"

  def test_arms_auto_lane_change_after_2s_announcement(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"
    # Run for the announcement duration.
    frames = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 1
    for _ in range(frames):
      self.overtake(car, radar)
    assert self.helper.auto_lane_change_enable is True
    assert self.helper._overtake_state == "armed"
    # Once the FSM starts the lane change, the overtake hands over.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"

  def test_armed_times_out_if_lane_change_never_starts(self):
    from openpilot.selfdrive.controls.lib.desire_helper import OVERTAKE_ARMED_TIMEOUT_S
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    frames = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 1
    for _ in range(frames):
      self.overtake(car, radar)
    assert self.helper._overtake_state == "armed"
    # The lane change never starts: after the armed timeout the arming is
    # withdrawn instead of announcing forever. Check the moment it times
    # out (the still-slow lead may re-trigger a fresh attempt afterwards).
    timed_out = False
    for _ in range(int(OVERTAKE_ARMED_TIMEOUT_S / DT_MDL) + 5):
      self.overtake(car, radar)
      if self.helper._overtake_state == "off":
        timed_out = True
        break
    assert timed_out
    assert self.helper.auto_lane_change_enable is False

  def test_cancels_when_lead_speeds_up_during_announcement(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar_slow = make_radar_state(lead_speed_kph=70.0)
    radar_fast = make_radar_state(lead_speed_kph=95.0)
    self.overtake(car, radar_slow)
    assert self.helper._overtake_state == "announcing"
    # Lead speeds up: the overtake must cancel before any lane change.
    self.overtake(car, radar_fast)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_cancels_when_solid_line_appears_during_announcement(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"
    # Solid centre line appears: cancel, do not start the lane change.
    self.helper.left.lane_change_available = False
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_cancels_when_driver_uses_blinker(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar)
    assert self.helper._overtake_state == "announcing"
    car_driver = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0, right_blinker=True)
    self.overtake(car_driver, radar)
    assert self.helper._overtake_state == "off"

  def test_does_not_retrigger_while_lane_change_is_busy(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.overtake(car, radar)
    assert self.helper._overtake_state == "off"


class TestAutoOvertakeRoadType:
  """Per-road-type gate: the auto overtake never triggers on a nav road
  class (roadCategory) whose AutoOvertakeNo* toggle is on, and an
  announcement/arming in progress is cancelled when the car enters such
  a road. Defaults: only the national road (국도, 2) is suppressed;
  expressway (0) and urban expressway (1) overtake unless their toggles
  are turned on. Other classes (e.g. 8) are never suppressed. The gate
  is fail-open: without a road class (nav off) the overtake behaves
  exactly as before."""

  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper.left.lane_change_available = True
    self.helper.left.lane_change_available_geom = True
    self.helper.lane_change_state = log.LaneChangeState.off

  def overtake(self, car, radar, lateral_active=True, signal_stop=False, road_category=None):
    self.helper._update_auto_overtake(car, make_model_data(), radar, lateral_active,
                                      signal_stop=signal_stop,
                                      road_category=road_category)

  def test_no_trigger_on_national_road(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=2)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_triggers_when_not_national_road(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=None)
    assert self.helper._overtake_state == "announcing"

  def test_triggers_on_national_road_when_toggle_off(self):
    # The user turned the national-road toggle off: national roads
    # overtake like any other road.
    self.helper.overtake_no_national_road = False
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=2)
    assert self.helper._overtake_state == "announcing"

  def test_triggers_on_expressway_by_default(self):
    # Expressway toggle defaults off: expressways overtake.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=0)
    assert self.helper._overtake_state == "announcing"

  def test_no_trigger_on_expressway_when_toggle_on(self):
    self.helper.overtake_no_expressway = True
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=0)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_triggers_on_urban_expressway_by_default(self):
    # Urban-expressway toggle defaults off: urban expressways overtake.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=1)
    assert self.helper._overtake_state == "announcing"

  def test_no_trigger_on_urban_expressway_when_toggle_on(self):
    self.helper.overtake_no_urban_expressway = True
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=1)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_triggers_on_other_road_category_even_with_all_toggles_on(self):
    # Classes without a toggle (e.g. 8) are never suppressed.
    self.helper.overtake_no_expressway = True
    self.helper.overtake_no_urban_expressway = True
    self.helper.overtake_no_national_road = True
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=8)
    assert self.helper._overtake_state == "announcing"

  def test_cancels_announcement_when_entering_national_road(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=None)
    assert self.helper._overtake_state == "announcing"
    # The road turns into a national road mid-announcement: cancel before
    # any lane change starts.
    self.overtake(car, radar, road_category=2)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False
    assert self.helper.carrot_lane_change_count == 0

  def test_cancels_armed_when_entering_national_road(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=None)
    frames = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 1
    for _ in range(frames):
      self.overtake(car, radar, road_category=None)
    assert self.helper._overtake_state == "armed"
    assert self.helper.auto_lane_change_enable is True
    # Entering a national road withdraws the arming.
    self.overtake(car, radar, road_category=2)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False

  def test_cancels_announcement_when_entering_suppressed_expressway(self):
    self.helper.overtake_no_expressway = True
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=None)
    assert self.helper._overtake_state == "announcing"
    # Entering an expressway whose toggle is on cancels the announcement.
    self.overtake(car, radar, road_category=0)
    assert self.helper._overtake_state == "off"
    assert self.helper.auto_lane_change_enable is False
    assert self.helper.carrot_lane_change_count == 0

  def test_triggers_again_after_leaving_national_road(self):
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    self.overtake(car, radar, road_category=2)
    assert self.helper._overtake_state == "off"
    # Back on an ordinary road: the same slow lead triggers again.
    self.overtake(car, radar, road_category=None)
    assert self.helper._overtake_state == "announcing"


class TestAutoOvertakeRoadTogglesCatalogue:
  """The three per-road-type toggles are user-facing: registered in
  params_keys.h, listed in the STEER_LANECHANGE menu next to
  AutoOvertake, and declared as toggles with the agreed defaults
  (national road suppressed, expressways allowed)."""

  EXPECTED = {
    "AutoOvertakeNoExpressway": 0,
    "AutoOvertakeNoUrbanExpressway": 0,
    "AutoOvertakeNoNationalRoad": 1,
  }

  def _settings(self):
    root = Path(__file__).resolve().parents[2]
    return json.loads((root / "carrot_settings.json").read_text(encoding="utf-8"))

  def _find_group(self, node, group_id):
    if isinstance(node, dict):
      if node.get("id") == group_id:
        return node
      for value in node.values():
        found = self._find_group(value, group_id)
        if found is not None:
          return found
    elif isinstance(node, list):
      for value in node:
        found = self._find_group(value, group_id)
        if found is not None:
          return found
    return None

  def test_toggles_registered_with_matching_defaults(self):
    keys = (Path(__file__).resolve().parents[3] / "common" / "params_keys.h").read_text(encoding="utf-8")
    for name, default in self.EXPECTED.items():
      assert '{"%s", {PERSISTENT, BOOL, "%d"}}' % (name, default) in keys

  def test_toggles_declared_as_toggles_with_matching_defaults(self):
    by_name = {p["name"]: p for p in self._settings()["params"]}
    for name, default in self.EXPECTED.items():
      entry = by_name[name]
      assert entry["default"] == default
      assert entry["control"] == "toggle"
      assert (entry["min"], entry["max"], entry["unit"]) == (0, 1, 1)

  def test_toggles_listed_next_to_auto_overtake(self):
    group = self._find_group(self._settings(), "STEER_LANECHANGE")
    assert group is not None
    params = group["params"]
    assert params.index("AutoOvertakeNoExpressway") == params.index("AutoOvertake") + 1
    assert params.index("AutoOvertakeNoUrbanExpressway") == params.index("AutoOvertake") + 2
    assert params.index("AutoOvertakeNoNationalRoad") == params.index("AutoOvertake") + 3


class TestAutoOvertakeSignalStop:
  """Signal-stop guard: a stopped car at a signal (red / solid yellow light,
  stop line) is never overtaken, while a stopped car on the open road still
  is. The guard reads the model's stop plan: it blocks only when the model
  plans to stop well before the lead car, not when it plans to stop behind
  it."""

  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper.left.lane_change_available = True
    self.helper.left.lane_change_available_geom = True
    self.helper.lane_change_state = log.LaneChangeState.off

  def overtake(self, car, radar, lateral_active=True, signal_stop=False, model=None):
    self.helper._update_auto_overtake(car, model or make_model_data(), radar,
                                      lateral_active, signal_stop=signal_stop)

  def signal_stop(self, plan, car, radar):
    return self.helper._model_signal_stop(plan, car, radar)

  def test_signal_stop_when_model_plans_stop_before_lead(self):
    # Stopped lead 50 m ahead, model plans to stop at 30 m (stop line well
    # before the queue): a signal stop.
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=50.0)
    plan = make_model_plan(stop_x_m=30.0, end_speed_kph=0.0, ego_kph=70.0)
    assert self.signal_stop(plan, car, radar) is True

  def test_no_signal_stop_when_model_stops_behind_lead(self):
    # Same stopped lead, but the model plans to stop 1.5 m behind it: lead
    # following on the open road, not a signal stop.
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=50.0)
    plan = make_model_plan(stop_x_m=48.5, end_speed_kph=0.0, ego_kph=70.0)
    assert self.signal_stop(plan, car, radar) is False

  def test_no_signal_stop_when_model_not_stopping(self):
    # Model keeps cruising past the lead: no stop planned at all.
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=50.0)
    plan = make_model_plan(ego_kph=70.0, cruising=True)
    assert self.signal_stop(plan, car, radar) is False

  def test_no_signal_stop_when_ego_above_82(self):
    # Same signal-stop plan, but ego is above the model's stop band: the
    # guard is blind up here (the announcement cancel is the safety net).
    car = make_car_state(v_ego_kph=90.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=50.0)
    plan = make_model_plan(stop_x_m=30.0, end_speed_kph=0.0, ego_kph=90.0)
    assert self.signal_stop(plan, car, radar) is False

  def test_no_trigger_when_signal_stop_ahead(self):
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=50.0)
    self.overtake(car, radar, signal_stop=True)
    assert self.helper._overtake_state == "off"
    assert self.helper.carrot_lane_change_count == 0

  def test_triggers_for_stopped_lead_without_signal(self):
    # The core case the revert asked for: a stopped car with no signal stop
    # ahead is still overtaken.
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=140.0)
    self.overtake(car, radar, signal_stop=False)
    assert self.helper._overtake_state == "announcing"

  def test_cancels_announcement_when_signal_appears(self):
    # Announcing, then the model starts planning a signal stop: cancel
    # before any lane change starts.
    car = make_car_state(v_ego_kph=70.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=0.0, lead_dist_m=140.0)
    self.overtake(car, radar, signal_stop=False)
    assert self.helper._overtake_state == "announcing"
    self.overtake(car, radar, signal_stop=True)
    assert self.helper._overtake_state == "off"
    assert self.helper.carrot_lane_change_count == 0


class TestAutoOvertakeReturn:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    # Both lanes available (dashed lines, clear) by default.
    self.helper.left.lane_change_available = True
    self.helper.left.lane_change_available_geom = True
    self.helper.right.lane_change_available = True
    self.helper.right.lane_change_available_geom = True
    self.helper.lane_change_state = log.LaneChangeState.off
    self.carrot_man = make_carrot_man()

  def drive_to_overtaking(self):
    """Full flow: overtake trigger -> arm -> FSM handoff -> crossing.

    Ends in the return's "overtaking" state with the entry lane change
    finished (lane_change_state off). The overtaken lead is 70 km/h at 60 m,
    ego 100 km/h; the return waits 10 s in the left lane and then checks
    the right lane, so the lead's speed no longer matters here.
    """
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0, lead_dist_m=60.0)
    model = make_model_data()
    self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "announcing"
    frames = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 1
    for _ in range(frames):
      self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "armed"
    # FSM starts the left lane change: the overtake hands over and the
    # return monitor arms.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.left
    self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "off"
    assert self.helper._return_pending is True
    # Centre crosses into the left lane: start watching the pass.
    self.helper.crossing.since = 0.0
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "overtaking"
    # Entry lane change finished.
    self.helper.lane_change_state = log.LaneChangeState.off
    return car, radar, model

  def drive_to_announcing_right(self):
    """drive_to_overtaking, then wait out the 7 s and reach "announcing_right".

    The right lane is clear (no model leads), so the return confirms once
    the 7 s wait elapses and announces with the right blinker at once.
    """
    car, radar, model = self.drive_to_overtaking()
    for _ in range(int(OVERTAKE_RETURN_WAIT_S / DT_MDL) + 5):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
      if self.helper._return_state == "announcing_right":
        break
    assert self.helper._return_state == "announcing_right"
    assert self.helper.carrot_blinker_state == 2  # BLINKER_RIGHT
    return car, radar, model

  def arm_return(self):
    """Put the helper straight into "overtaking" for return-condition tests."""
    h = self.helper
    h._return_state = "overtaking"
    h._return_left_lane_timer = 0.0
    h._return_pending = False
    h._return_change_started = False
    h.lane_change_state = log.LaneChangeState.off
    # Pass guard satisfied: the overtaken car has already been fully passed
    # (ego pulled far enough ahead). Return-condition tests below exercise
    # the BOX/AHEAD/WAIT gates, not the pass guard.
    h._overtake_pass_gap0 = 0.0
    h._overtake_rel_adv = 999.0

  def test_not_fully_passed_blocks_return(self):
    # PASS guard: even with the wait met and the right lane clear, the return
    # stays in the left lane until ego has pulled ahead of the overtaken car
    # by the entry gap + margin (the car this fork runs on reports no rear
    # BSM and no radar side leads, so this is the only beside-car protection).
    self.arm_return()
    self.helper._return_left_lane_timer = OVERTAKE_RETURN_WAIT_S
    self.helper._overtake_pass_gap0 = 50.0
    self.helper._overtake_rel_adv = 10.0  # only 10 m ahead: not yet past a 50 m entry gap
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    model = make_model_data()
    radar_clear = make_radar_state(lead_speed_kph=None)
    self.helper._update_overtake_return(car, model, radar_clear, True, self.carrot_man)
    assert self.helper._return_state == "overtaking"
    assert self.helper.carrot_blinker_state != 2  # no right blinker yet

  def test_full_return_flow(self):
    car, radar, model = self.drive_to_announcing_right()
    # Announce for 5 s, then arm the auto-lane-change path.
    for _ in range(int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 1):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "armed_right"
    assert self.helper.auto_lane_change_enable is True
    # FSM starts the right lane change: hand over, cooldown starts.
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.right
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"
    assert self.helper._return_cooldown_timer == OVERTAKE_RETURN_COOLDOWN_S

  def test_waits_10s_before_returning(self):
    # The return must wait the full 10 s in the left lane before announcing
    # the right blinker, even with the right lane clear.
    car, radar, model = self.drive_to_overtaking()
    for _ in range(int(9.0 / DT_MDL)):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "overtaking"
    assert self.helper.carrot_blinker_state != 2
    for _ in range(int(1.5 / DT_MDL)):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "announcing_right"

  def test_return_ignores_radar_lead_ahead(self):
    # The radar lead ahead no longer gates the return: with the 7 s wait
    # met and the right lane clear, the return announces even with the same
    # slow lead ahead.
    self.arm_return()
    self.helper._return_left_lane_timer = OVERTAKE_RETURN_WAIT_S
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    model = make_model_data()
    radar_slow = make_radar_state(lead_speed_kph=70.0)
    self.helper._update_overtake_return(car, model, radar_slow, True, self.carrot_man)
    assert self.helper._return_state == "announcing_right"

  def test_right_box_car_blocks_return(self):
    # BOX: a car 5 m ahead in the right lane (inside the 10 m box) blocks
    # the return even with the 7 s wait met.
    self.arm_return()
    self.helper._return_left_lane_timer = OVERTAKE_RETURN_WAIT_S
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar_clear = make_radar_state(lead_speed_kph=None)
    model_blocked = make_model_data(right_box_lead=True)
    for _ in range(40):
      self.helper._update_overtake_return(car, model_blocked, radar_clear, True, self.carrot_man)
    assert self.helper._return_state == "overtaking"
    # Box clears: the return announces at once (the wait is already met).
    model_clear = make_model_data()
    self.helper._update_overtake_return(car, model_clear, radar_clear, True, self.carrot_man)
    assert self.helper._return_state == "announcing_right"

  def test_right_ahead_slow_car_blocks_return(self):
    # AHEAD: a slower car 30 m ahead in the right lane blocks the return —
    # returning would put us behind it and force another overtake.
    self.arm_return()
    self.helper._return_left_lane_timer = OVERTAKE_RETURN_WAIT_S
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar_clear = make_radar_state(lead_speed_kph=None)
    model_slow = make_model_data(right_ahead_slow_lead=True)
    for _ in range(40):
      self.helper._update_overtake_return(car, model_slow, radar_clear, True, self.carrot_man)
    assert self.helper._return_state == "overtaking"

  def test_right_ahead_fast_car_allows_return(self):
    # Same spot, but the car ahead is faster than ego: the return proceeds.
    self.arm_return()
    self.helper._return_left_lane_timer = OVERTAKE_RETURN_WAIT_S
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar_clear = make_radar_state(lead_speed_kph=None)
    model_fast = make_model_data(right_ahead_fast_lead=True)
    self.helper._update_overtake_return(car, model_fast, radar_clear, True, self.carrot_man)
    assert self.helper._return_state == "announcing_right"

  def test_box_uses_fallback_without_lane_lines(self):
    # Without lane lines the box falls back to one lane width to the side.
    model = make_model_data(right_box_lead=True, lane_lines=False)
    assert self.helper._adjacent_box_occupied(model, left=False, box_m=OVERTAKE_RETURN_BOX_M) is True
    model_clear = make_model_data(lane_lines=False)
    assert self.helper._adjacent_box_occupied(model_clear, left=False, box_m=OVERTAKE_RETURN_BOX_M) is False
    model_left = make_model_data(left_box_lead=True, lane_lines=False)
    assert self.helper._adjacent_box_occupied(model_left, left=True, box_m=OVERTAKE_LEFT_BOX_M) is True

  def test_no_return_when_pass_never_confirmed(self):
    # 30 s without a confirmed return (a car sits in the right 10 m box
    # the whole time): give up and stay in the left lane.
    car, radar, model = self.drive_to_overtaking()
    model_blocked = make_model_data(right_box_lead=True)
    timed_out = False
    for _ in range(int(OVERTAKE_RETURN_TIMEOUT_S / DT_MDL) + 10):
      self.helper._update_overtake_return(car, model_blocked, radar, True, self.carrot_man)
      if self.helper._return_state == "off":
        timed_out = True
        break
    assert timed_out
    assert self.helper._return_pending is False

  def test_cancels_when_right_lane_solid(self):
    car, radar, model = self.drive_to_announcing_right()
    # Solid centre line on the right: cancel, do not start the return.
    # The return's own right-blinker notification is taken down.
    self.helper.right.lane_change_available = False
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"
    assert self.helper.carrot_lane_change_count == 0

  def test_hands_over_when_fsm_starts_right_change_during_announcement(self):
    # Should a right change ever start during "announcing_right", it is the
    # return's own change, not a foreign one: hand over and start the
    # cooldown instead of cancelling.
    car, radar, model = self.drive_to_announcing_right()
    assert self.helper._return_state == "announcing_right"
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.right
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"
    assert self.helper._return_cooldown_timer == OVERTAKE_RETURN_COOLDOWN_S

  def test_cancels_when_driver_uses_blinker(self):
    car, radar, model = self.drive_to_overtaking()
    car_driver = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0, right_blinker=True)
    self.helper._update_overtake_return(car_driver, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"

  def test_cancels_when_driver_steers_against_return(self):
    car, radar, model = self.drive_to_overtaking()
    # Steering pressed with leftward torque opposes the right return.
    car_driver = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0,
                                steering_pressed=True, steering_torque=1.0)
    self.helper._update_overtake_return(car_driver, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"

  def test_cancels_when_auto_overtake_off(self):
    car, radar, model = self.drive_to_overtaking()
    self.helper.auto_overtake_enabled = False
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"
    # And a disabled toggle never triggers a fresh overtake either.
    radar_slow = make_radar_state(lead_speed_kph=70.0)
    self.helper._update_auto_overtake(car, model, radar_slow, True)
    assert self.helper._overtake_state == "off"

  def test_bsm_blocks_return(self):
    # Rear-side check: a right blind-spot signal blocks the return even
    # with the pass confirmed. Today the signal is always clear on this car;
    # the code is live so a future low-speed CAN 0x142 feed works unchanged.
    car, radar, model = self.drive_to_announcing_right()
    car_bsm = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0, right_blindspot=True)
    self.helper._update_overtake_return(car_bsm, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"

  def test_bsd_hold_blocks_return(self):
    car, radar, model = self.drive_to_announcing_right()
    self.helper.right.bsd_hold_counter = 5
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"

  def test_cooldown_blocks_reovertake(self):
    car, radar, model = self.drive_to_announcing_right()
    for _ in range(int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 1):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "armed_right"
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.right
    self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "off"
    # The right change finished; the same slow lead must not re-trigger an
    # overtake during the 30 s cooldown.
    self.helper.lane_change_state = log.LaneChangeState.off
    radar_slow = make_radar_state(lead_speed_kph=70.0)
    self.helper._update_auto_overtake(car, model, radar_slow, True)
    assert self.helper._overtake_state == "off"
    # Cooldown elapses: the overtake may trigger again.
    for _ in range(int(OVERTAKE_RETURN_COOLDOWN_S / DT_MDL) + 5):
      self.helper._update_overtake_return(car, model, radar_slow, True, self.carrot_man)
    self.helper._update_auto_overtake(car, model, radar_slow, True)
    assert self.helper._overtake_state == "announcing"

  def test_no_return_for_driver_lane_change(self):
    # A left lane change the driver started themselves never arms a return.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    model = make_model_data()
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.left
    self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "off"
    assert self.helper._return_pending is False

  def test_no_return_when_atc_owns_the_change(self):
    # An ATC navigation lane change is never followed by a return.
    car = make_car_state(v_ego_kph=100.0, v_cruise_kph=100.0)
    radar = make_radar_state(lead_speed_kph=70.0)
    model = make_model_data()
    self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "announcing"
    frames = int(OVERTAKE_ANNOUNCE_S / DT_MDL) + 1
    for _ in range(frames):
      self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "armed"
    self.helper.atc_type = "atc left"
    self.helper.lane_change_state = log.LaneChangeState.laneChangeStarting
    self.helper.lane_change_direction = LaneChangeDirection.left
    self.helper._update_auto_overtake(car, model, radar, True)
    assert self.helper._overtake_state == "off"
    assert self.helper._return_pending is False

  def test_armed_times_out_if_right_change_never_starts(self):
    car, radar, model = self.drive_to_announcing_right()
    for _ in range(int(OVERTAKE_RETURN_ANNOUNCE_S / DT_MDL) + 1):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
    assert self.helper._return_state == "armed_right"
    # The right lane change never starts: after the armed timeout the
    # arming is withdrawn instead of announcing forever.
    timed_out = False
    for _ in range(int(OVERTAKE_RETURN_ARMED_TIMEOUT_S / DT_MDL) + 5):
      self.helper._update_overtake_return(car, model, radar, True, self.carrot_man)
      if self.helper._return_state == "off":
        timed_out = True
        break
    assert timed_out
    assert self.helper.auto_lane_change_enable is False



class TestPreparationBlinkerHold:
  """Automatic lane changes flash the turn lamps from the preparation on
  (preLaneChange wait, overtake/return announcement), not only once the
  change starts moving. BLINKER_NONE/LEFT/RIGHT are 0/1/2."""

  def test_pre_lane_change_wait_flashes_that_side(self):
    pre = log.LaneChangeState.preLaneChange
    assert preparation_blinker_hold(pre, LaneChangeDirection.left, "off", "off") == 1
    assert preparation_blinker_hold(pre, LaneChangeDirection.right, "off", "off") == 2

  def test_overtake_announcement_flashes_left_before_pre_lane_change(self):
    off = log.LaneChangeState.off
    assert preparation_blinker_hold(off, LaneChangeDirection.none, "announcing", "off") == 1
    assert preparation_blinker_hold(off, LaneChangeDirection.none, "armed", "off") == 1
    assert preparation_blinker_hold(off, LaneChangeDirection.none, "off", "announcing_right") == 2
    assert preparation_blinker_hold(off, LaneChangeDirection.none, "off", "armed_right") == 2

  def test_no_flash_when_idle(self):
    off = log.LaneChangeState.off
    pre = log.LaneChangeState.preLaneChange
    assert preparation_blinker_hold(off, LaneChangeDirection.left, "off", "off") == 0
    assert preparation_blinker_hold(pre, LaneChangeDirection.none, "off", "off") == 0


class TestAnnouncementThroughUpdate:
  """The whole update(): the signal comes first, the change only after the announcement."""

  def setup_method(self):
    h = self.helper = DesireHelper()
    h._update_params_periodic = lambda: None
    h._process_sides = lambda *args, **kwargs: None
    h._check_desire_state = lambda *args: None
    for side in (h.left, h.right):
      side.lane_available = side.edge_available = True
      side.lane_change_available = side.lane_change_available_geom = True
      side.lane_exist_count.counter = 20
    self.car = make_car_state()
    self.car.canValid, self.car.aEgo = True, 0.0
    self.man = SimpleNamespace(atcType="none", carrotCmdIndex=0, carrotCmd="", carrotArg="")
    self.radar = make_radar_state(lead_speed_kph=70.0)

  def lit_and_started(self, side, model=None, seconds=12.0):
    """Seconds until that side's lamp is lit and until a change that way starts (None: not within the time)."""
    lit = None
    for i in range(round(seconds / DT_MDL)):
      self.helper.update(self.car, model or make_model_data(), True, 1.0, self.man, self.radar)
      if lit is None and self.helper.blinker_hold_direction == side:
        lit = i * DT_MDL
      if self.helper.lane_change_state == log.LaneChangeState.laneChangeStarting:
        assert self.helper.lane_change_direction == side
        return lit, i * DT_MDL
    return lit, None

  def test_overtake_signals_before_it_starts(self):
    lit, started = self.lit_and_started(LaneChangeDirection.left)
    assert lit == 0.0
    assert OVERTAKE_ANNOUNCE_S - 0.1 <= started - lit <= OVERTAKE_ANNOUNCE_S + 0.2

  def test_return_signals_before_it_starts(self):
    h = self.helper
    self.radar = make_radar_state()
    h._return_state, h._return_left_lane_timer, h._overtake_rel_adv = "overtaking", OVERTAKE_RETURN_WAIT_S, 999.0
    lit, started = self.lit_and_started(LaneChangeDirection.right)
    assert OVERTAKE_RETURN_ANNOUNCE_S - 0.1 <= started - lit <= OVERTAKE_RETURN_ANNOUNCE_S + 0.2
    assert h._return_cooldown_timer > 0 or h._return_state == "armed_right"

  def test_car_appearing_on_the_left_during_the_signal_cancels(self):
    assert self.lit_and_started(LaneChangeDirection.left, seconds=1.0) == (0.0, None)
    assert self.lit_and_started(LaneChangeDirection.left, make_model_data(left_box_lead=True), 5.0)[1] is None
    assert self.helper._overtake_state == "off"
    assert self.helper.lane_change_state == log.LaneChangeState.off

  def test_car_on_the_right_does_not_stop_an_overtake(self):
    assert self.lit_and_started(LaneChangeDirection.left, make_model_data(right_box_lead=True))[1] is not None

  def test_driver_lever_starts_without_the_announcement(self):
    self.lit_and_started(LaneChangeDirection.left, seconds=0.5)
    self.car.leftBlinker = True
    assert self.lit_and_started(LaneChangeDirection.left, seconds=0.3)[1] is not None
