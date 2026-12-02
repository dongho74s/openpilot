"""autoHoldEpbTransferred: the 4 s 'switched to the parking brake' notice (Wayon sunnypilot), an ordinary openpilot alert
so the C4 and the Navdy banner show it like any other. Silent, permanent (engaged or not), never above a prompt."""
from openpilot.cereal import car, log
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS, ET, Events, Priority
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
AlertStatus = log.SelfdriveState.AlertStatus
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState


def shown(names, engaged=False, frames=3):
  sm = StateMachine()
  if engaged:
    sm.state = State.enabled
  am = AlertManager()
  for frame in range(frames):
    events = Events()
    for name in names:
      events.add(name)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), car.CarState.new_message(),
                                                                     None, True, 0, None]))
    am.process_alerts(frame, set())
  return am.current_alert


def test_alert():
  alert = EVENTS[EventName.autoHoldEpbTransferred][ET.PERMANENT]
  assert alert.alert_text_1 == "Switched to Parking Brake" and alert.alert_text_2 == ""
  assert alert.alert_status == AlertStatus.normal and alert.alert_size == AlertSize.small
  assert alert.priority == Priority.LOWER and alert.audible_alert == AudibleAlert.none


def test_shown_engaged_or_not():
  for engaged in (False, True):
    a = shown([EventName.autoHoldEpbTransferred], engaged=engaged)
    assert a is not None and a.alert_type == "autoHoldEpbTransferred/permanent"


def test_never_above_a_prompt():
  a = shown([EventName.autoHoldEpbTransferred, EventName.resumeRequired], engaged=True)
  assert EVENT_NAME[EventName.resumeRequired] in a.alert_type
