"""laneChangeFastCar: blinker toward a lit blind-spot zone whose car came up fast (carState.blindspotApproach).
Raised engaged or not, never below 30 km/h, and it wins over laneChangeBlocked / laneChange when both are up."""
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS, ET, Events
from openpilot.selfdrive.selfdrived.fast_car_warning import FAST_CAR_DEFAULT_KPH, fast_car_side, signaled_fast_car
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
AlertStatus = log.SelfdriveState.AlertStatus
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState


def car_state(v_kph=80., left_blinker=False, right_blinker=False, valid=True, left=None, right=None):
  """left/right: (state name, approachKph, lastApproachKph) of a lit zone, or None for a dark one."""
  CS = car.CarState.new_message(vEgo=v_kph / 3.6, leftBlinker=left_blinker, rightBlinker=right_blinker)
  CS.blindspotApproach.valid = valid
  for name, zone in (("left", left), ("right", right)):
    if zone is not None:
      side = getattr(CS.blindspotApproach, name)
      side.lit = True
      side.state, side.approachKph, side.lastApproachKph = zone
  return CS


FAST_LEFT = ("approaching", 23., 23.)


def test_default_threshold():
  assert FAST_CAR_DEFAULT_KPH == 15


@pytest.mark.parametrize("CS, expected", [
  (car_state(left_blinker=True, left=FAST_LEFT), ("left", 23.)),
  (car_state(right_blinker=True, right=("approaching", 15., 15.)), ("right", 15.)),
  # a fast car that is now beside us (0x80) keeps its speed while the zone stays lit
  (car_state(left_blinker=True, left=("beside", 0., 22.)), ("left", 22.)),
  (car_state(left_blinker=True, left=("approaching", 14., 14.)), None),   # below the threshold
  (car_state(left_blinker=True, left=("beside", 0., 0.)), None),          # beside, never had a speed
  (car_state(left_blinker=True, left=("receding", -6., 20.)), None),      # we are passing it
  (car_state(left_blinker=True, left=("leaving", 0., 20.)), None),        # it has already gone
  (car_state(right_blinker=True, left=FAST_LEFT), None),                  # the other side
  (car_state(left=FAST_LEFT), None),                                      # no blinker
  (car_state(left_blinker=True, right_blinker=True, left=FAST_LEFT), None),  # hazards
  (car_state(left_blinker=True, left=FAST_LEFT, valid=False), None),      # stale 0x142 / other cars
  (car_state(v_kph=29., left_blinker=True, left=FAST_LEFT), None),        # below 30 km/h
  (car_state(v_kph=30.5, left_blinker=True, left=FAST_LEFT), ("left", 23.)),
])
def test_fast_car_side(CS, expected):
  assert fast_car_side(CS, FAST_CAR_DEFAULT_KPH) == expected


def test_threshold_is_the_sensitivity_and_zero_is_off():
  CS = car_state(left_blinker=True, left=("approaching", 9., 9.))
  assert fast_car_side(CS, 10) is None
  assert fast_car_side(CS, 5) == ("left", 9.)
  assert fast_car_side(CS, 0) is None
  assert fast_car_side(car_state(left_blinker=True, left=("approaching", 40., 40.)), 0) is None


def test_missing_field_is_no_warning():
  class Old:
    vEgo, leftBlinker, rightBlinker = 30., True, False
  assert signaled_fast_car(Old()) is None and fast_car_side(Old(), 15) is None


def shown(CS, names, engaged=False, metric=True, frames=5):
  sm = StateMachine()
  if engaged:
    sm.state = State.enabled
  am = AlertManager()
  alert = None
  for frame in range(frames):
    events = Events()
    for name in names:
      events.add(name)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), CS, None, metric, 0, None]))
    am.process_alerts(frame, set())
    alert = am.current_alert
  assert sm.state == (State.enabled if engaged else State.disabled)
  return alert


def test_alert_while_disengaged():
  a = shown(car_state(left_blinker=True, left=FAST_LEFT), [EventName.laneChangeFastCar])
  assert a.alert_type == "laneChangeFastCar/permanent"
  assert (a.alert_text_1, a.alert_text_2) == ("Fast Car Behind on the Left", "Closing at +23 km/h")
  assert a.alert_status == AlertStatus.critical and a.audible_alert == AudibleAlert.warningSoft


def test_alert_right_side_in_mph():
  a = shown(car_state(right_blinker=True, right=("beside", 0., 32.)), [EventName.laneChangeFastCar], metric=False)
  assert (a.alert_text_1, a.alert_text_2) == ("Fast Car Behind on the Right", "Closing at +20 mph")


@pytest.mark.parametrize("other", [EventName.laneChangeBlocked, EventName.laneChange, EventName.preLaneChangeLeft])
def test_wins_over_the_lane_change_alerts_while_engaged(other):
  CS = car_state(left_blinker=True, left=FAST_LEFT)
  assert shown(CS, [other], engaged=True).alert_type.startswith(f"{EVENT_NAME[other]}/")
  assert shown(CS, [other, EventName.laneChangeFastCar], engaged=True).alert_type == "laneChangeFastCar/permanent"


def test_callback_without_a_reading_still_has_text():
  alert = EVENTS[EventName.laneChangeFastCar][ET.PERMANENT](car.CarParams.new_message(), car.CarState.new_message(), None,
                                                            True, 0, None)
  assert alert.alert_text_1 == "Fast Car Behind" and alert.alert_text_2 == "Check Before Changing Lanes"
