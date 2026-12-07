"""GM: the EPS retry alert (steerRetryHold) stays up from an EPS refusal until the EPS takes a lateral request, through
the refusal frames, controlsd's hold (EpsTemporaryFaultHold) and every refusal after it, so it no longer flickers while
the EPS keeps refusing. It clears at once when nothing asks for lateral. Display only: controlsd's hold is unchanged."""
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.car_specific import EPS_ACCEPTED_FRAMES, CarSpecificEvents
from openpilot.selfdrive.controls.lib.eps_fault_hold import EpsTemporaryFaultHold
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import ET, Events
from openpilot.selfdrive.selfdrived.state import StateMachine

EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState
PSCM_STATUS_FRAMES = 10  # PSCMStatus is 10 Hz; carState runs at 100 Hz and keeps its last value


def car_params(brand="gm", min_steer_speed=0.):
  fingerprint = "CHEVROLET_TRAVERSE" if brand == "gm" else "HYUNDAI_IONIQ_5"
  return car.CarParams.new_message(brand=brand, carFingerprint=fingerprint, networkLocation="fwdCamera", pcmCruise=False,
                                   openpilotLongitudinalControl=True, minSteerSpeed=min_steer_speed)


def car_state(fault=False, always_lateral=True, gear="drive", sensors_not_ready=False, v_ego=5., lat_enabled=True):
  CS = car.CarState.new_message(vEgo=v_ego, gearShifter=gear, steerFaultTemporary=fault, alwaysLateral=always_lateral,
                                lateralSensorsNotReady=sensors_not_ready, standstill=v_ego < 0.01, latEnabled=lat_enabled)
  CS.cruiseState.available = True
  return CS


def car_control(lat_active=False, enabled=False):
  return car.CarControl.new_message(latActive=lat_active, enabled=enabled)


def closed_loop(refusals, frames, brand="gm", engaged=False, always_lateral=True):
  """controlsd's hold and lateral request against an EPS that refuses the first `refusals` requests and takes the next.
  As on 000002bd: the EPS answers in its next PSCMStatus frame, 2 (refused, one frame) or 1 (taken, while requested), and
  0 with no request. selfdrived reads the carControl controlsd made from the previous carState.
  Returns (fault, latActive selfdrived saw, events) per frame and the frame the EPS first reported it took a request."""
  hold = EpsTemporaryFaultHold(brand == "gm")
  car_events = CarSpecificEvents(car_params(brand))
  prev = car.CarState.new_message()
  status, lat_active, requested, refused, taken_frame, out = 0, False, False, 0, None, []
  for frame in range(frames):
    if frame % PSCM_STATUS_FRAMES == 0:
      if requested and refused < refusals:
        status, refused = 2, refused + 1
      elif requested:
        status = 1
        taken_frame = frame if taken_frame is None else taken_frame
      else:
        status = 0
      requested = False
    fault = status == 2
    events = car_events.update(car_state(fault, always_lateral), prev, car_control(lat_active, engaged))
    out.append((fault, lat_active, events))
    lat_active = not hold.update(fault)  # controlsd: AlwaysLateral or engaged, above the minimum steering speed
    requested |= lat_active
  return out, taken_frame


def shown(names_per_frame, engaged=False):
  """Current alert type of each frame through the state machine and AlertManager, as selfdrived runs them: one Events
  cleared every frame (it keeps the temporary steering fault warning delay) and the state machine's soft disable time."""
  sm = StateMachine()
  if engaged:
    sm.state = State.enabled
  am = AlertManager()
  events = Events()
  out = []
  for frame, names in enumerate(names_per_frame):
    events.clear()
    for name in names:
      events.add(name)
    sm.update(events)
    am.add_many(frame, events.create_alerts(sm.current_alert_types, [car_params(), car_state(), None, None,
                                                                     sm.soft_disable_timer, None]))
    am.process_alerts(frame, set())
    out.append(am.current_alert.alert_type if am.current_alert is not None else "")
  return out


@pytest.mark.parametrize("engaged", [False, True])
@pytest.mark.parametrize("refusals", [1, 5])
def test_stays_up_while_the_eps_keeps_refusing_and_clears_once_it_takes_a_request(refusals, engaged):
  frames, taken = closed_loop(refusals, 400 + refusals * 320, engaged=engaged, always_lateral=not engaged)
  faults = [i for i, (fault, _, _) in enumerate(frames) if fault]
  assert len(faults) == refusals * PSCM_STATUS_FRAMES and taken is not None
  held = [i for i, (_, _, events) in enumerate(frames) if EventName.steerRetryHold in events.names]
  # one unbroken run from the first refusal to the request the EPS took
  assert held == list(range(faults[0], held[-1] + 1))
  request = next(i for i in range(faults[-1], len(frames)) if frames[i][1])  # the request after the last refusal
  assert request <= taken <= held[-1] < request + EPS_ACCEPTED_FRAMES
  # on screen as well, with no gap, and gone once the alert's own short tail ran out
  alert = shown([events.names for _, _, events in frames], engaged=engaged)
  assert all(a.startswith("steerRetryHold") for a in alert[faults[0]:held[-1] + 1])
  assert not any(a.startswith("steerRetryHold") for a in alert[held[-1] + 30:])


def test_accepted_after_three_status_frames_without_a_refusal():
  assert EPS_ACCEPTED_FRAMES == 3 * PSCM_STATUS_FRAMES


def test_a_request_cut_short_without_an_answer_keeps_it_up():
  car_events = CarSpecificEvents(car_params())
  prev = car.CarState.new_message()
  car_events.update(car_state(fault=True), prev, car_control())
  for lat_active in [True] * (EPS_ACCEPTED_FRAMES - 1) + [False] * 500 + [True] * (EPS_ACCEPTED_FRAMES - 1):
    assert EventName.steerRetryHold in car_events.update(car_state(), prev, car_control(lat_active)).names
  assert EventName.steerRetryHold not in car_events.update(car_state(), prev, car_control(True)).names


@pytest.mark.parametrize("after", [
  dict(always_lateral=False),     # AlwaysLateral turned off, nothing engaged
  dict(gear="park"),
  dict(gear="reverse"),
  dict(gear="neutral"),
])
def test_clears_at_once_when_nothing_asks_for_lateral(after):
  car_events = CarSpecificEvents(car_params())
  prev = car.CarState.new_message()
  assert EventName.steerRetryHold in car_events.update(car_state(fault=True), prev, car_control()).names
  assert EventName.steerRetryHold in car_events.update(car_state(), prev, car_control()).names
  assert EventName.steerRetryHold not in car_events.update(car_state(**after), prev, car_control()).names
  # and stays off back in drive until the EPS refuses again
  assert EventName.steerRetryHold not in car_events.update(car_state(), prev, car_control()).names


def test_engaged_without_always_lateral_keeps_it_until_disengaged():
  car_events = CarSpecificEvents(car_params())
  prev = car.CarState.new_message()
  car_events.update(car_state(fault=True, always_lateral=False), prev, car_control(enabled=True))
  for _ in range(500):
    assert EventName.steerRetryHold in car_events.update(car_state(always_lateral=False), prev,
                                                         car_control(enabled=True)).names
  assert EventName.steerRetryHold not in car_events.update(car_state(always_lateral=False), prev, car_control()).names


def test_a_fault_with_nothing_asking_for_lateral_shows_nothing():
  car_events = CarSpecificEvents(car_params())
  prev = car.CarState.new_message()
  for fault in [True] * 10 + [False] * 300:
    assert EventName.steerRetryHold not in car_events.update(car_state(fault, always_lateral=False), prev,
                                                             car_control()).names


def test_other_brands_never_show_it():
  frames, _ = closed_loop(3, 1500, brand="hyundai")
  assert not any(EventName.steerRetryHold in events.names for _, _, events in frames)


# Traverse: the EBCM has not verified its sensors since ignition (carState.lateralSensorsNotReady) and the EPS refuses
# every request meanwhile (33 of 33, then 92 of 92 taken), so controlsd sends none and steerSensorsWaiting says why
TRAVERSE_MIN_STEER_SPEED = 10. / 3.6


def sensor_loop(ready_frame, frames, engaged=False, gate=True):
  """As closed_loop, with the sensors not ready before ready_frame: the EPS refuses any request then. gate: controlsd
  holds lateral off while not ready (controlsd.py lateral_unavailable)."""
  hold = EpsTemporaryFaultHold(True)
  car_events = CarSpecificEvents(car_params(min_steer_speed=TRAVERSE_MIN_STEER_SPEED))
  prev = car.CarState.new_message()
  status, lat_active, requested, out = 0, False, False, []
  for frame in range(frames):
    not_ready = frame < ready_frame
    if frame % PSCM_STATUS_FRAMES == 0:
      status = (2 if not_ready else 1) if requested else 0
      requested = False
    fault = status == 2
    CS = car_state(fault, always_lateral=not engaged, sensors_not_ready=not_ready, v_ego=8.)
    events = car_events.update(CS, prev, car_control(lat_active, engaged))
    out.append((fault, lat_active, events))
    lat_active = not hold.update(fault) and not (gate and not_ready)
    requested |= lat_active
  return out


@pytest.mark.parametrize("engaged", [False, True])
def test_sensor_wait_replaces_the_eps_refusal_alert(engaged):
  ready = 3000  # 30 s after lateral would have started
  frames = sensor_loop(ready, ready + 500, engaged=engaged)
  assert not any(fault for fault, _, _ in frames)  # nothing requested, so nothing refused
  waiting = [i for i, (_, _, events) in enumerate(frames) if EventName.steerSensorsWaiting in events.names]
  assert waiting == list(range(ready))
  assert not any(EventName.steerRetryHold in events.names for _, _, events in frames)
  assert frames[ready + 1][1]  # lateral at once, no 3 s hold
  alert = shown([events.names for _, _, events in frames], engaged=engaged)
  assert all(a.startswith("steerSensorsWaiting") for a in alert[:ready])
  assert not any(a.startswith("steerSensorsWaiting") for a in alert[ready + 30:])


def test_without_the_gate_the_eps_refuses_until_the_sensors_are_ready():
  # the behaviour the gate removes (000002bd): a refusal every 3 s and the refusal alert after the sensors are ready
  frames = sensor_loop(3000, 3500, gate=False)
  assert sum(1 for i, (fault, _, _) in enumerate(frames) if fault and (i == 0 or not frames[i - 1][0])) >= 8
  assert any(EventName.steerRetryHold in events.names for _, _, events in frames[3000:])


def sensors_events(min_speed=TRAVERSE_MIN_STEER_SPEED, brand="gm"):
  car_events = CarSpecificEvents(car_params(brand, min_steer_speed=min_speed))
  prev = car.CarState.new_message()
  return lambda enabled=False, **kw: car_events.update(car_state(**kw), prev, car_control(enabled=enabled)).names


def test_sensor_wait_starts_where_lateral_would_and_stays_through_stops():
  update = sensors_events()
  # stopped or below the minimum steering speed: lateral would not start yet, nothing to say
  for v_ego in [0., 1., TRAVERSE_MIN_STEER_SPEED]:
    assert EventName.steerSensorsWaiting not in update(sensors_not_ready=True, v_ego=v_ego)
  assert EventName.steerSensorsWaiting in update(sensors_not_ready=True, v_ego=TRAVERSE_MIN_STEER_SPEED + 0.1)
  # slowing down and stopping before the sensors are ready keeps it up
  for v_ego in [5., 1., 0.]:
    assert EventName.steerSensorsWaiting in update(sensors_not_ready=True, v_ego=v_ego)
  assert EventName.steerSensorsWaiting not in update(v_ego=0.)
  assert EventName.steerSensorsWaiting not in update(sensors_not_ready=True, v_ego=0.)  # flag again at ignition off


@pytest.mark.parametrize("after", [
  dict(always_lateral=False),
  dict(lat_enabled=False),        # lateral turned off with the LKAS button
  dict(gear="park"),
  dict(gear="reverse"),
  dict(gear="neutral"),
])
def test_sensor_wait_clears_at_once_when_nothing_asks_for_lateral(after):
  update = sensors_events()
  assert EventName.steerSensorsWaiting in update(sensors_not_ready=True, v_ego=8.)
  assert EventName.steerSensorsWaiting not in update(sensors_not_ready=True, v_ego=8., **after)


def test_no_sensor_wait_while_the_lkas_button_keeps_lateral_off():
  # controlsd would not steer anyway (lateral_control_allowed needs latEnabled), so there is nothing to wait for
  update = sensors_events()
  assert not any(EventName.steerSensorsWaiting in update(sensors_not_ready=True, lat_enabled=False, v_ego=8.)
                 for _ in range(100))


def test_sensor_wait_while_engaged_without_always_lateral():
  update = sensors_events()
  assert EventName.steerSensorsWaiting not in update(sensors_not_ready=True, always_lateral=False, v_ego=8.)
  assert EventName.steerSensorsWaiting in update(enabled=True, sensors_not_ready=True, always_lateral=False, v_ego=8.)
  assert EventName.steerSensorsWaiting not in update(sensors_not_ready=True, always_lateral=False, v_ego=8.)


def test_a_latched_refusal_alert_waits_behind_the_sensor_alert():
  update = sensors_events()
  assert EventName.steerRetryHold in update(fault=True, v_ego=8.)
  names = update(sensors_not_ready=True, v_ego=8.)
  assert EventName.steerSensorsWaiting in names and EventName.steerRetryHold not in names
  # sensors ready but no request taken yet: the refusal alert is back until the EPS takes one
  names = update(v_ego=8.)
  assert EventName.steerSensorsWaiting not in names and EventName.steerRetryHold in names


def test_sensor_wait_alert_text():
  alert = Events()
  alert.add(EventName.steerSensorsWaiting)
  alerts = alert.create_alerts([ET.PERMANENT], [car_params(), car_state(), None, None, 0, None])
  assert [(a.alert_text_1, a.alert_text_2) for a in alerts] == [("조향 보조 대기", "차량 센서 확인 중")]


def test_other_brands_never_show_the_sensor_wait():
  update = sensors_events(brand="hyundai")
  assert not any(EventName.steerSensorsWaiting in update(sensors_not_ready=True, v_ego=8.) for _ in range(100))


def test_no_request_while_the_sensors_are_not_ready_is_not_counted_as_taken():
  # joystick: latActive stays set while the GM controller holds the command inactive, so nothing was taken
  car_events = CarSpecificEvents(car_params(min_steer_speed=TRAVERSE_MIN_STEER_SPEED))
  prev = car.CarState.new_message()
  assert EventName.steerRetryHold in car_events.update(car_state(fault=True, v_ego=8.), prev, car_control(True)).names
  for _ in range(EPS_ACCEPTED_FRAMES * 3):
    car_events.update(car_state(sensors_not_ready=True, v_ego=8.), prev, car_control(True))
  assert car_events.eps_retry_waiting
  for _ in range(EPS_ACCEPTED_FRAMES - 1):
    assert EventName.steerRetryHold in car_events.update(car_state(v_ego=8.), prev, car_control(True)).names
  assert EventName.steerRetryHold not in car_events.update(car_state(v_ego=8.), prev, car_control(True)).names
