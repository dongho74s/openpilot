"""laneChangeBsmAbort: a 3 s notice with the blind-spot sound when desire_helper turned a lane change back for the change
side's blind-spot signal (LaneChangeBsmAbort). Raised for the one model frame that says so; it replaces the
laneChangeBlocked prompt raised meanwhile (the blinker still on waits in preLaneChange) for its 3 s."""
from openpilot.cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events, Priority
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState


def test_alert():
  alert = EVENTS[EventName.laneChangeBsmAbort][ET.PERMANENT]
  assert alert.alert_text_1 == "차로 변경 취소" and alert.alert_text_2
  assert alert.priority == Priority.MID and alert.audible_alert == AudibleAlert.bsdWarning
  assert alert.alert_size == AlertSize.mid and alert.duration == int(3.0 / DT_CTRL)


def test_meta_field_exists():
  msg = log.ModelDataV2.new_message()
  msg.meta.laneChangeBsmAbort = True
  assert msg.meta.laneChangeBsmAbort


def test_one_frame_shows_three_seconds_over_the_blocked_prompt():
  sm = StateMachine()
  sm.state = State.enabled
  am, shown = AlertManager(), []
  for frame in range(400):
    events = Events()
    if frame == 0:
      events.add(EventName.laneChangeBsmAbort)
    events.add(EventName.laneChangeBlocked)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), car.CarState.new_message(),
                                                                     None, True, 0, None]))
    am.process_alerts(frame, set())
    shown.append(am.current_alert.alert_type or None)
  on = [i for i, a in enumerate(shown) if a == "laneChangeBsmAbort/permanent"]
  assert on[0] == 0 and 299 <= on[-1] <= 301 and len(on) == on[-1] + 1
  assert shown[-1] == "laneChangeBlocked/warning"
