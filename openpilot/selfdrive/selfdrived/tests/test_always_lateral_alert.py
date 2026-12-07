"""alwaysLateralOn / alwaysLateralOff: a 3 s notice when Always Lateral turns on or off (user request 2026-12-07), an
ordinary openpilot alert so the C4 and the Navdy banner show it like any other. Silent, permanent (engaged or not),
never above a prompt; raised for one frame on the change and held by its duration."""
from types import SimpleNamespace as NS

from openpilot.cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENT_NAME, EVENTS, ET, Events, Priority
from openpilot.selfdrive.selfdrived.always_lateral_notice import always_lateral_change
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
AlertStatus = log.SelfdriveState.AlertStatus
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState


def cs(always_lateral, lat_enabled):
  return NS(alwaysLateral=always_lateral, latEnabled=lat_enabled)


def test_change_detection():
  assert always_lateral_change(None, cs(True, True)) == (None, True)     # the first value is the baseline
  assert always_lateral_change(None, cs(False, True)) == (None, False)
  assert always_lateral_change(False, cs(True, True)) == (EventName.alwaysLateralOn, True)
  assert always_lateral_change(True, cs(False, False)) == (EventName.alwaysLateralOff, False)
  assert always_lateral_change(True, cs(True, True)) == (None, True)
  assert always_lateral_change(False, cs(False, False)) == (None, False)
  # it needs both: the drive's Always Lateral and the steering allowance (controlsd lateral_control_allowed)
  assert always_lateral_change(True, cs(True, False)) == (EventName.alwaysLateralOff, False)
  assert always_lateral_change(True, cs(False, True)) == (EventName.alwaysLateralOff, False)
  assert always_lateral_change(False, cs(False, True)) == (None, False)


def test_change_detection_reads_capnp_car_state():
  msg = car.CarState.new_message()
  msg.alwaysLateral, msg.latEnabled = True, True
  assert always_lateral_change(False, msg) == (EventName.alwaysLateralOn, True)


def test_alerts():
  for name, title in ((EventName.alwaysLateralOn, "상시 조향 켜짐"), (EventName.alwaysLateralOff, "상시 조향 꺼짐")):
    alert = EVENTS[name][ET.PERMANENT]
    assert alert.alert_text_1 == title and alert.alert_text_2 == ""
    assert alert.alert_status == AlertStatus.normal and alert.alert_size == AlertSize.small
    assert alert.priority == Priority.LOWER and alert.audible_alert == AudibleAlert.none
    assert alert.duration == int(3.0 / DT_CTRL)
    assert set(EVENTS[name]) == {ET.PERMANENT}


def run(frames_with_event, total_frames, engaged=False, others=()):
  """The alert shown on each frame when `name` is raised only on `frames_with_event` (as selfdrived does)."""
  sm = StateMachine()
  if engaged:
    sm.state = State.enabled
  am, shown = AlertManager(), []
  for frame in range(total_frames):
    events = Events()
    for name, when in frames_with_event:
      if frame in when:
        events.add(name)
    for name in others:
      events.add(name)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), car.CarState.new_message(),
                                                                     None, True, 0, None]))
    am.process_alerts(frame, set())
    shown.append(am.current_alert.alert_type or None)  # EmptyAlert (nothing shown) has no alert type
  return shown


def test_one_frame_shows_three_seconds_engaged_or_not():
  for engaged in (False, True):
    shown = run([(EventName.alwaysLateralOn, {0})], 400, engaged=engaged)
    on = [i for i, a in enumerate(shown) if a == "alwaysLateralOn/permanent"]
    assert on[0] == 0 and 299 <= on[-1] <= 301 and len(on) == on[-1] + 1
    assert all(a is None for a in shown[on[-1] + 1:])


def test_the_newer_notice_wins():
  # on, then off half a second later: the off notice shows from then on, and for its own 3 s
  shown = run([(EventName.alwaysLateralOn, {0}), (EventName.alwaysLateralOff, {50})], 400)
  assert shown[10] == "alwaysLateralOn/permanent"
  assert all(a == "alwaysLateralOff/permanent" for a in shown[50:349])


def test_never_above_a_prompt():
  shown = run([(EventName.alwaysLateralOff, {0})], 5, engaged=True, others=(EventName.resumeRequired,))
  assert EVENT_NAME[EventName.resumeRequired] in shown[-1]
