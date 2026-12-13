"""laneChangeBsmAbort: the notice with the blind-spot sound while desire_helper's turn-back flag
(modelV2.meta.laneChangeBsmAbort, LaneChangeBsmAbort) names a side: 3 s after the turn-back, or until a new lane change
or turn starts. It replaces the fast-car alert for that side meanwhile, and a fast car the other way wins
(fast_car_warning.blind_spot_alerts)."""
from openpilot.cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events, Priority
from openpilot.selfdrive.selfdrived.fast_car_warning import blind_spot_alerts
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState


def test_alert():
  alert = EVENTS[EventName.laneChangeBsmAbort][ET.PERMANENT]
  assert alert.alert_text_1 == "차로 변경 취소" and "원래 차로" in alert.alert_text_2
  assert alert.priority == Priority.MID and alert.audible_alert == AudibleAlert.bsdWarning
  assert alert.alert_size == AlertSize.mid and alert.duration == int(0.3 / DT_CTRL)


def meta_side(side):
  msg = log.ModelDataV2.new_message()
  msg.meta.laneChangeBsmAbort = side
  return msg.meta.laneChangeBsmAbort


def test_meta_field_names_the_side():
  assert meta_side("left") == "left" and meta_side("none") == "none"
  assert log.ModelDataV2.new_message().meta.laneChangeBsmAbort == "none"


def test_one_blind_spot_alert_at_a_time():
  left, none = meta_side("left"), meta_side("none")
  assert blind_spot_alerts(left, "left") == ("laneChangeBsmAbort",)
  assert blind_spot_alerts(left, None) == ("laneChangeBsmAbort",)
  assert blind_spot_alerts(left, "right") == ("laneChangeFastCar",)   # the driver now signals toward that car
  assert blind_spot_alerts(none, "right") == ("laneChangeFastCar",)
  assert blind_spot_alerts(none, None) == ()
  assert blind_spot_alerts(log.LaneChangeDirection.right, "right") == ("laneChangeBsmAbort",)
  assert blind_spot_alerts(log.LaneChangeDirection.none, "right") == ("laneChangeFastCar",)
  assert all(hasattr(EventName, n) for n in ("laneChangeBsmAbort", "laneChangeFastCar"))


def run(flag_frames, total=500, other=None):
  sm = StateMachine()
  sm.state = State.enabled
  am, shown = AlertManager(), []
  for frame in range(total):
    events = Events()
    if frame < flag_frames:
      events.add(EventName.laneChangeBsmAbort)
    if other is not None:
      events.add(other)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), car.CarState.new_message(),
                                                                     None, True, 0, None]))
    am.process_alerts(frame, set())
    shown.append(am.current_alert.alert_type or None)
  return [i for i, a in enumerate(shown) if a == "laneChangeBsmAbort/permanent"], shown


def test_shown_while_the_flag_is_on_over_the_blocked_prompt():
  on, shown = run(300, other=EventName.laneChangeBlocked)
  assert on[0] == 0 and on[-1] in (299, 300) and len(on) == on[-1] + 1
  assert shown[-1] == "laneChangeBlocked/warning"


def test_a_new_change_ends_it_at_once():
  on, _ = run(5)                                  # the flag dropped after 50 ms (a new change started)
  assert on[-1] < int(0.3 / DT_CTRL) + 1
