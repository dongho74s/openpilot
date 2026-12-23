"""leadDeparting / greenLight: stopped-car notices (user request 2026-12-11). selfdrived raises one for a frame when a
stopped lead drives off, or when a red light with no lead turns green in the planner's model reading; the alert holds it
3 s on every screen (C3/C3X, C4, Carrot Web, Navdy banner). Alerts only, engaged or not, once per stop."""
import json
from pathlib import Path

from openpilot.cereal import car, log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Events, Priority
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.stop_depart_notice import (LEAD_GO_HOLD_S, LEAD_GO_M, MODE_DEFAULT, StopDepartNotice,
                                                                TRAFFIC_GREEN, TRAFFIC_RED, read_stop_depart_mode,
                                                                stop_depart_mode)

EventName = log.OnroadEvent.EventName
AlertStatus = log.SelfdriveState.AlertStatus
AlertSize = log.SelfdriveState.AlertSize
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
State = log.SelfdriveState.OpenpilotState
OPENPILOT = Path(__file__).resolve().parents[3]


def frame(**kw):
  base = {"mode": MODE_DEFAULT, "stopped": True, "gas": False, "radar_ok": True, "lead_status": False, "d_rel": 0.0,
          "v_lead": 0.0, "plan_ok": True, "traffic_state": 0}
  base.update(kw)
  return base


def run(n, notice=None, **kw):
  """n frames of the same input; the events raised, with the frame each came on."""
  notice = notice or StopDepartNotice()
  out = []
  for i in range(n):
    event = notice.update(DT_CTRL, **frame(**kw))
    if event is not None:
      out.append((i, event))
  return notice, out


def stopped_behind_lead(seconds=2.0, d_rel=6.0):
  notice, out = run(int(seconds / DT_CTRL), lead_status=True, d_rel=d_rel, v_lead=0.0)
  assert out == []
  return notice


def lead_drives_off(notice, d0=6.0, v=2.0, seconds=3.0, **kw):
  """The lead pulls away at v m/s from d0; the events raised."""
  out = []
  for i in range(int(seconds / DT_CTRL)):
    d = d0 + v * i * DT_CTRL
    event = notice.update(DT_CTRL, **frame(lead_status=True, d_rel=d, v_lead=v, **kw))
    if event is not None:
      out.append((round(d, 2), event))
  return out


def test_mode_reading():
  assert [stop_depart_mode(v) for v in (0, 1, 2, 3, "2")] == [0, 1, 2, 3, 2]
  assert [stop_depart_mode(v) for v in (None, "", "x", 4, -1)] == [MODE_DEFAULT] * 5


def test_reading_never_raises():
  class Unknown:
    def get(self, key, return_default=False):
      raise Exception(f"UnknownKeyName: {key}")  # a params library built before the key existed

  class Stored:
    def get(self, key, return_default=False):
      return 1

  assert read_stop_depart_mode(Unknown()) == MODE_DEFAULT
  assert read_stop_depart_mode(Stored()) == 1


def test_lead_departure_fires_once_after_it_pulls_away():
  notice = stopped_behind_lead()
  out = lead_drives_off(notice)
  assert [e for _, e in out] == [EventName.leadDeparting]
  # more than LEAD_GO_M beyond where it stood, held LEAD_GO_HOLD_S
  assert 6.0 + LEAD_GO_M < out[0][0] <= 6.0 + LEAD_GO_M + 2.0 * LEAD_GO_HOLD_S + 0.03
  assert lead_drives_off(notice, d0=12.0) == []  # once per stop


def test_lead_rearms_only_after_the_car_moves():
  notice = stopped_behind_lead()
  assert lead_drives_off(notice) != []
  run(10, notice, stopped=False)
  stopped_behind_lead_again = run(int(2.0 / DT_CTRL), notice, lead_status=True, d_rel=5.0)[1]
  assert stopped_behind_lead_again == []
  assert [e for _, e in lead_drives_off(notice, d0=5.0)] == [EventName.leadDeparting]


def test_lead_needs_the_car_settled_first():
  # Radar speed jitters as the car comes to a stop (gm/auto_resume.py): a lead already moving when it stopped
  # never armed, so it does not fire.
  notice, out = run(int(0.5 / DT_CTRL), lead_status=True, d_rel=6.0, v_lead=0.0)
  assert lead_drives_off(notice, seconds=3.0) == []


def test_speed_jitter_alone_does_not_fire():
  notice = stopped_behind_lead()
  out = []
  for i in range(300):
    event = notice.update(DT_CTRL, **frame(lead_status=True, d_rel=6.0 + (0.3 if i % 20 < 10 else 0.0),
                                           v_lead=2.0 if i % 20 < 10 else -2.0))
    if event is not None:
      out.append(event)
  assert out == []


def test_lead_limits():
  for d_rel in (0.3, 26.0):  # too close to be a real lead reading, or too far to be the car we stand behind
    notice, _ = run(int(2.0 / DT_CTRL), lead_status=True, d_rel=d_rel)
    assert lead_drives_off(notice, d0=d_rel) == []
  notice = stopped_behind_lead()
  assert lead_drives_off(notice, v=1.2, seconds=5.0) == []  # rolling slowly, not driving off
  notice = stopped_behind_lead()
  assert lead_drives_off(notice, radar_ok=False) == []
  notice = stopped_behind_lead()
  assert lead_drives_off(notice, mode=2) == []
  notice = stopped_behind_lead()
  assert lead_drives_off(notice, mode=0) == []


def test_queue_creep_does_not_fire():
  # Malibu log 0000043--11: the lead rolled 3.8 -> 6.6 m at about 1 m/s and stopped again; the car stayed 22 s more.
  notice = stopped_behind_lead(d_rel=3.8)
  out = lead_drives_off(notice, d0=3.8, v=1.1, seconds=2.5)
  out += run(500, notice, lead_status=True, d_rel=6.6, v_lead=0.0)[1]
  assert out == []


def test_a_jumping_radar_target_never_arms():
  # Malibu log 0000004a--4: a stopped target 13-28 m ahead jumping metres a sample, with vLeadK 4.0 for a moment
  notice = StopDepartNotice()
  out = []
  for i in range(600):
    d = (22.0, 24.8, 21.1, 19.1, 16.4, 13.1)[(i // 5) % 6]  # all inside 25 m: only the jumps keep it from arming
    out.append(notice.update(DT_CTRL, **frame(lead_status=True, d_rel=d, v_lead=0.1)))
  for i in range(300):  # 13 -> 25 m: past any base the target set, so only never arming keeps it silent
    out.append(notice.update(DT_CTRL, **frame(lead_status=True, d_rel=13.1 + 4.0 * i * DT_CTRL, v_lead=4.0)))
  assert [e for e in out if e is not None] == []


def test_gas_or_moving_off_cancels():
  notice = stopped_behind_lead()
  run(1, notice, gas=True, lead_status=True, d_rel=6.0)
  assert lead_drives_off(notice) == []
  notice = stopped_behind_lead()
  assert lead_drives_off(notice, stopped=False) == []  # the car went too (or reverse/park: not "stopped")


def red_then(notice=None, red_s=2.0, **kw):
  notice, out = run(int((1.0 + red_s) / DT_CTRL), notice, traffic_state=TRAFFIC_RED, **kw)
  assert out == []
  return notice


def test_green_after_red_fires_once():
  notice = red_then()
  notice, out = run(100, notice, traffic_state=TRAFFIC_GREEN)
  assert out == [(int(0.3 / DT_CTRL) - 1, EventName.greenLight)]
  assert run(300, notice, traffic_state=TRAFFIC_GREEN)[1] == []
  red_then(notice)
  assert run(100, notice, traffic_state=TRAFFIC_GREEN)[1] == []  # still the same stop


def test_green_needs_a_red_first():
  assert run(500, traffic_state=TRAFFIC_GREEN)[1] == []
  notice = red_then(red_s=0.4)  # red too briefly (1.0 s settle + 0.4 s < 1.5 s of red)
  assert run(100, notice, traffic_state=TRAFFIC_GREEN)[1] == []


def test_green_survives_a_flicker_to_off_once_armed():
  notice = red_then()
  run(20, notice, traffic_state=0)
  assert [e for _, e in run(100, notice, traffic_state=TRAFFIC_GREEN)[1]] == [EventName.greenLight]


def test_green_blocked_by_a_close_lead_stale_plan_or_mode():
  for kw in ({"lead_status": True, "d_rel": 20.0}, {"radar_ok": False}, {"plan_ok": False}, {"mode": 1}, {"mode": 0}):
    notice = red_then(**kw)
    assert run(100, notice, traffic_state=TRAFFIC_GREEN, **kw)[1] == [], kw
  # a lead farther than 30 m is not the car we stand behind
  notice = red_then(lead_status=True, d_rel=35.0)
  assert [e for _, e in run(100, notice, traffic_state=TRAFFIC_GREEN, lead_status=True, d_rel=35.0)[1]] == \
    [EventName.greenLight]


def test_a_lead_arriving_during_the_red_owns_the_stop():
  notice = red_then()
  run(10, notice, traffic_state=TRAFFIC_RED, lead_status=True, d_rel=8.0)  # a car cut in ahead
  assert run(100, notice, traffic_state=TRAFFIC_GREEN)[1] == []


def test_alerts():
  for name, title, sound in ((EventName.leadDeparting, "앞차가 출발했어요", AudibleAlert.leadDeparted),
                             (EventName.greenLight, "초록불로 바뀌었어요", AudibleAlert.greenLight)):
    alert = EVENTS[name][ET.PERMANENT]
    assert alert.alert_text_1 == title and alert.alert_text_2 == ""
    assert alert.alert_status == AlertStatus.normal and alert.alert_size == AlertSize.small
    assert alert.priority == Priority.MID and alert.audible_alert == sound
    assert alert.duration == int(3.0 / DT_CTRL)
    assert set(EVENTS[name]) == {ET.PERMANENT}


def shown_alerts(frames_with_event, total_frames, engaged=False, others=()):
  sm = StateMachine()
  if engaged:
    sm.state = State.enabled
  am, shown = AlertManager(), []
  for i in range(total_frames):
    events = Events()
    for name, when in frames_with_event:
      if i in when:
        events.add(name)
    for name in others:
      events.add(name)
    sm.update(events)
    am.add_many(i, events.create_alerts(sm.current_alert_types, [car.CarParams.new_message(), car.CarState.new_message(),
                                                                 None, True, 0, None]))
    am.process_alerts(i, set())
    shown.append(am.current_alert.alert_type or None)
  return shown


def test_shown_three_seconds_engaged_or_not_and_over_the_resume_prompt():
  for engaged in (False, True):
    shown = shown_alerts([(EventName.leadDeparting, {0})], 400, engaged=engaged)
    on = [i for i, a in enumerate(shown) if a == "leadDeparting/permanent"]
    assert on[0] == 0 and 299 <= on[-1] <= 301 and len(on) == on[-1] + 1
  # GM standstill: "Press Resume" (LOW) stays up while stopped; the notice shows over it, then it comes back
  shown = shown_alerts([(EventName.greenLight, {0})], 400, engaged=True, others=(EventName.resumeRequired,))
  assert shown[1] == "greenLight/permanent" and shown[-1] == "resumeRequired/warning"


def test_setting_is_declared_everywhere():
  keys = (OPENPILOT / "common/params_keys.h").read_text(encoding="utf-8")
  assert '{"StopDepartAlert", {PERSISTENT, INT, "3"}},' in keys
  settings = json.loads((OPENPILOT / "selfdrive/carrot_settings.json").read_text(encoding="utf-8"))
  entry = next(p for p in settings["params"] if p["name"] == "StopDepartAlert")
  assert (entry["min"], entry["max"], entry["default"]) == (0, 3, 3)
