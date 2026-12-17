"""Exercise startup event selection and state transitions without device drivers."""
import ast
from pathlib import Path
from types import MethodType, SimpleNamespace
from dataclasses import dataclass
from collections import defaultdict

import pytest

from openpilot.cereal import log

ROOT = Path(__file__).resolve().parents[1]
EventName = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState


def load_policy():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'update_events')
  start = next(i for i, n in enumerate(method.body) if isinstance(n, ast.Assign) and
               any(isinstance(t, ast.Name) and t.id == 'big_model_settling' for t in n.targets))
  # Through the generic commIssue catch-all, so its invalid-only debounce is
  # exercised too; num_events/CS/cloudlog are the slice's outside inputs.
  end = next(i for i, n in enumerate(method.body) if isinstance(n, ast.If) and
             'no_system_errors' in ast.unparse(n.test)) + 1
  pose = next(n for n in method.body if isinstance(n, ast.If) and ast.unparse(n.test) == 'not self.CP.notCar')
  wrapper = ast.parse('def check(self): pass')
  wrapper.body[0].body = method.body[start:end] + [pose]
  ns = {'EventName': EventName, 'log': log, 'cal_status': log.LiveCalibrationData.Status.calibrated,
        'TESTING_CLOSET': False, 'SIMULATION': False, 'REPLAY': False, 'num_events': 0,
        'ET': SimpleNamespace(NO_ENTRY='NO_ENTRY', SOFT_DISABLE='SOFT_DISABLE', IMMEDIATE_DISABLE='IMMEDIATE_DISABLE'),
        'CS': SimpleNamespace(canTimeout=False, canValid=True),
        'cloudlog': SimpleNamespace(event=lambda *args, **kwargs: None),
        'communication_snapshot': lambda sm, services: {}}
  exec(compile(ast.fix_missing_locations(wrapper), '<startup event policy>', 'exec'), ns)
  return ns['check']


def load_debounce():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and
                n.name == '_invalid_only_comm_issue_debounced')
  ns = {'DT_CTRL': 0.01}
  exec(compile(ast.Module(body=[method], type_ignores=[]), '<comm issue debounce>', 'exec'), ns)
  return ns['_invalid_only_comm_issue_debounced']


def event_types():
  tree = ast.parse((ROOT / 'events.py').read_text(encoding='utf8'))
  assignment = next(n for n in tree.body if isinstance(n, (ast.Assign, ast.AnnAssign)) and
                    any(isinstance(t, ast.Name) and t.id == 'EVENTS'
                        for t in (n.targets if isinstance(n, ast.Assign) else [n.target])))
  return {getattr(EventName, key.attr): {t.attr for t in value.keys}
          for key, value in zip(assignment.value.keys, assignment.value.values, strict=True)}


class Events(set):
  types = event_types()

  @property
  def events(self):
    return list(self)

  @property
  def names(self):
    return list(self)

  def contains(self, kind):
    return any(kind in self.types[e] for e in self)


def state_machine():
  tree = ast.parse((ROOT / 'state.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'StateMachine')
  active = (State.enabled, State.softDisabling, State.overriding)
  ns = {'Events': Events, 'State': State, 'DT_CTRL': 0.01, 'SOFT_DISABLE_TIME': 3,
        'ACTIVE_STATES': active, 'ENABLED_STATES': (State.preEnabled, *active),
        'ET': SimpleNamespace(**{key: key for kinds in Events.types.values() for key in kinds})}
  exec(compile(ast.Module(body=[cls], type_ignores=[]), '<state machine>', 'exec'), ns)
  return ns['StateMachine']()


class Messages(dict):
  def __init__(self, *, valid, healthy, alive=True, freq_ok=True):
    super().__init__(radarState=SimpleNamespace(radarErrors=SimpleNamespace(
      canError=False, radarUnavailableTemporary=False, radarFault=False, wrongConfig=False)),
      livePose=SimpleNamespace(inputsOK=True, sensorsOK=True, posenetOK=True),
      liveParameters=SimpleNamespace(valid=True))
    self.valid = {'radarState': valid, 'pandaStates': True}
    self.alive = {'radarState': alive}
    self.freq_ok = {'radarState': freq_ok}
    self.seen = {'livePose': True, 'liveParameters': True}
    self.healthy = healthy
    self.frame = 0

  def all_checks(self, services=None):
    return self.healthy

  def all_alive(self, services=None):
    return all(self.alive.values())

  def all_freq_ok(self, services=None):
    return all(self.freq_ok.values())

  def all_valid(self, services=None):
    # healthy=False with a valid radarState means some other service is invalid.
    return self.healthy and all(self.valid.values())


def drive(*, valid=False, healthy=False, settling=True, enabled=False, model_switching=False, alive=True, freq_ok=True):
  state = SimpleNamespace(sm=Messages(valid=valid, healthy=healthy, alive=alive, freq_ok=freq_ok), events=Events(),
                          enabled=enabled, model_startup_complete=False,
                          CP=SimpleNamespace(notCar=False), _big_model_settling=lambda: settling,
                          params=SimpleNamespace(get_bool=lambda key: model_switching and key == "InternalModelSwitching"),
                          internal_model_switching=False, logged_comm_issue=None, comm_issue_invalid_since=None)
  state._invalid_only_comm_issue_debounced = MethodType(load_debounce(), state)
  return state


def test_a_live_model_switch_refuses_engagement_with_its_own_event_only():
  check = load_policy()
  for switching in (False, True):
    d = drive(valid=True, healthy=True, settling=False, model_switching=switching)
    check(d)
    assert (EventName.internalModelSwitching in d.events.names) == switching
    assert EventName.selfdriveInitializing not in d.events.names   # that one also stops card's control messages


def test_cold_model_startup_blocks_enable_until_downstream_readiness():
  check = load_policy()
  state = drive()
  state.sm['livePose'].inputsOK = False
  machine = state_machine()
  for seconds in (6, 29.6, 30.0):
    state.events.clear()
    check(state)
    assert state.events == {EventName.selfdriveInitializing}, seconds
    state.events.add(EventName.buttonEnable)
    assert machine.update(state.events) == (False, False)
  # Radar recovers before pose, which must still block engagement.
  state.sm.valid['radarState'] = True
  state.events.clear()
  check(state)
  assert EventName.selfdriveInitializing in state.events
  state.events.add(EventName.buttonEnable)
  assert machine.update(state.events) == (False, False)
  state.sm.healthy = state.sm['livePose'].inputsOK = True
  state.events.clear()
  check(state)
  assert not state.events
  state.events.add(EventName.buttonEnable)
  assert machine.update(state.events) == (True, True)
  # A later dropout after readiness must not return to the startup exemption,
  # even if the five-second settling interval has not elapsed yet. It is
  # invalid-only (alive/frequency fine), so commIssue is debounced 0.5s
  # rather than returning as selfdriveInitializing or firing immediately.
  state.sm.healthy = state.sm.valid['radarState'] = False
  state.events.clear()
  check(state)
  assert not state.events
  state.sm.frame = 50
  state.events.clear()
  check(state)
  assert state.events == {EventName.commIssue}


@pytest.mark.parametrize('fault,event', [('canError', EventName.canError),
  ('radarUnavailableTemporary', EventName.radarTempUnavailable),
  ('radarFault', EventName.radarFault), ('wrongConfig', EventName.radarFault)])
@pytest.mark.parametrize('settling,enabled', [(True, False), (True, True), (False, False), (False, True)])
def test_real_radar_faults_keep_no_entry_and_disable(fault, event, settling, enabled):
  state = drive(settling=settling, enabled=enabled)
  setattr(state.sm['radarState'].radarErrors, fault, True)
  load_policy()(state)
  assert event in state.events
  assert EventName.selfdriveInitializing not in state.events
  assert state.events.contains('NO_ENTRY')
  assert state.events.contains('IMMEDIATE_DISABLE' if fault == 'canError' else 'SOFT_DISABLE')
  machine = state_machine()
  machine.state = State.enabled
  machine.update(state.events)
  assert machine.state == (State.disabled if fault == 'canError' else State.softDisabling)


@pytest.mark.parametrize('settling,enabled', [(False, False), (False, True), (True, True)])
def test_unexplained_invalid_radar_is_communication_error_outside_disabled_startup(settling, enabled):
  check = load_policy()
  state = drive(settling=settling, enabled=enabled)
  # Invalid-only (alive/frequency fine): held back for the 0.5s debounce.
  check(state)
  assert not state.events
  state.sm.frame = 50
  state.events.clear()
  check(state)
  assert state.events == {EventName.commIssue}
  machine = state_machine()
  machine.state = State.enabled
  machine.update(state.events)
  assert machine.state == State.softDisabling
  for _ in range(300):
    machine.update(state.events)
  assert machine.state == State.disabled


@pytest.mark.parametrize('field', ['sensorsOK', 'posenetOK'])
def test_pose_sensor_or_sanity_failure_is_not_relabelled_as_startup(field):
  state = drive(valid=True, healthy=True)
  state.sm['livePose'].inputsOK = False
  setattr(state.sm['livePose'], field, False)
  load_policy()(state)
  assert EventName.locationdTemporaryError in state.events
  assert EventName.selfdriveInitializing not in state.events
  if field == 'posenetOK':
    assert EventName.posenetInvalid in state.events


def test_brief_inputs_dropout_is_debounced_but_sustained_failure_disables():
  check = load_policy()
  state = drive(valid=True, healthy=True, settling=False, enabled=True)
  state.sm['livePose'].inputsOK = False
  # Brief dropout (dropped camera frame): no soft-disable yet.
  for frame in (0, 25, 49):
    state.sm.frame = frame
    state.events.clear()
    check(state)
    assert EventName.locationdTemporaryError not in state.events
  # Still bad at 0.5s: now it disables.
  state.sm.frame = 50
  state.events.clear()
  check(state)
  assert EventName.locationdTemporaryError in state.events
  # Recovery resets the debounce, so the next brief dropout is forgiven again.
  state.sm['livePose'].inputsOK = True
  state.sm.frame = 51
  state.events.clear()
  check(state)
  state.sm['livePose'].inputsOK = False
  state.sm.frame = 52
  state.events.clear()
  check(state)
  assert EventName.locationdTemporaryError not in state.events


def test_brief_invalid_only_dropout_is_debounced_but_sustained_failure_disables():
  # The 2026-12-16 flap: downstream services (liveCalibration etc.) go
  # invalid for a few frames while everything stays alive and on frequency;
  # radarState itself stays valid, so this is the generic catch-all path.
  check = load_policy()
  state = drive(valid=True, healthy=False, settling=False, enabled=True)
  for frame in (0, 25, 49):
    state.sm.frame = frame
    state.events.clear()
    check(state)
    assert EventName.commIssue not in state.events
  # Still invalid at 0.5s: now it soft-disables.
  state.sm.frame = 50
  state.events.clear()
  check(state)
  assert state.events == {EventName.commIssue}
  machine = state_machine()
  machine.state = State.enabled
  machine.update(state.events)
  assert machine.state == State.softDisabling
  # Recovery resets the debounce, so the next brief dropout is forgiven again.
  state.sm.healthy = True
  state.sm.frame = 51
  state.events.clear()
  check(state)
  assert not state.events
  state.sm.healthy = False
  state.sm.frame = 52
  state.events.clear()
  check(state)
  assert EventName.commIssue not in state.events


@pytest.mark.parametrize('valid', [True, False])
def test_not_alive_is_immediate_comm_issue_without_debounce(valid):
  check = load_policy()
  # A dead process must not wait out the invalid-only debounce, whether the
  # radarState branch or the generic catch-all reports it.
  state = drive(valid=valid, healthy=False, settling=False, enabled=True, alive=False)
  check(state)
  assert state.events == {EventName.commIssue}
  # Nor may an alive failure that starts mid-debounce be held back.
  state = drive(valid=valid, healthy=False, settling=False, enabled=True)
  check(state)
  assert EventName.commIssue not in state.events
  state.sm.alive['radarState'] = False
  state.sm.frame = 10
  state.events.clear()
  check(state)
  assert state.events == {EventName.commIssue}


@pytest.mark.parametrize('valid,event', [(True, EventName.commIssueAvgFreq), (False, EventName.commIssue)])
def test_frequency_failure_is_immediate_without_debounce(valid, event):
  state = drive(valid=valid, healthy=False, settling=False, enabled=True, freq_ok=False)
  load_policy()(state)
  assert state.events == {event}


def test_other_disable_events_are_not_delayed_by_the_debounce():
  # Only commIssue waits; a simultaneous usbError (NO_ENTRY + SOFT_DISABLE)
  # still fires on the first frame of an invalid-only episode.
  state = drive(valid=True, healthy=False, settling=False, enabled=True)
  state.sm.valid['pandaStates'] = False
  load_policy()(state)
  assert state.events == {EventName.usbError}


def test_settling_ends_five_seconds_after_loading_finishes():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  method = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == '_big_model_settling')
  clock = SimpleNamespace(now=100.0)
  ns = {'time': SimpleNamespace(monotonic=lambda: clock.now)}
  exec(compile(ast.Module(body=[method], type_ignores=[]), '<settling>', 'exec'), ns)
  params = {'UsbGpuLoading': True, 'UsbGpuActive': True}
  state = SimpleNamespace(params=SimpleNamespace(get_bool=params.__getitem__), big_model_loading=False,
                          big_model_active=False, big_model_ready_t=0.0)
  check = ns['_big_model_settling']
  assert check(state)
  params['UsbGpuLoading'] = False
  assert check(state)
  clock.now += 4.99
  assert check(state)
  clock.now += 0.01
  assert not check(state)


def test_missing_first_pose_is_startup_not_a_sensor_fault():
  state = drive()
  state.sm.seen['livePose'] = False
  state.sm['livePose'].inputsOK = state.sm['livePose'].sensorsOK = state.sm['livePose'].posenetOK = False
  load_policy()(state)
  assert state.events == {EventName.selfdriveInitializing}


def test_engaged_communication_failure_is_not_exempt_during_gpu_settling():
  state = drive(valid=True, enabled=True)
  load_policy()(state)
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  condition = next(n.test for n in ast.walk(tree) if isinstance(n, ast.If) and
                   'no_system_errors' in ast.unparse(n.test))
  ns = {'self': state, 'no_system_errors': True, 'model_starting': False, 'big_model_settling': True}
  assert eval(compile(ast.Expression(condition), '<communication check>', 'eval'), ns)


def alert_harness():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  update = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'update_alerts')
  manager = ast.parse((ROOT / 'alertmanager.py').read_text(encoding='utf8'))
  ns = {'dataclass': dataclass, 'defaultdict': defaultdict, 'Alert': object,
        'EmptyAlert': SimpleNamespace(alert_type=''), 'LONGITUDINAL_PERSONALITY_MAP': {0: 'standard'},
        'ET': SimpleNamespace(WARNING='warning', NO_ENTRY='noEntry'), 'EventName': EventName}
  classes = [n for n in manager.body if isinstance(n, ast.ClassDef)]
  exec(compile(ast.Module(body=classes + [update], type_ignores=[]), '<startup alerts>', 'exec'), ns)
  return ns['update_alerts'], ns['AlertManager']()


def entry_alert(name, priority=3):
  return SimpleNamespace(alert_type=name, event_type='noEntry', priority=priority, duration=100)


def test_early_engage_shows_initializing_while_gear_still_blocks_enable():
  update, manager = alert_harness()
  gear = entry_alert('wrongGear/noEntry')
  initializing = entry_alert('selfdriveInitializing/noEntry')
  manager.add_many(0, [gear])  # clear a previously displayed gear message too
  events = Events({EventName.wrongGear, EventName.selfdriveInitializing, EventName.buttonEnable})
  events.create_alerts = lambda *args: [gear, initializing]
  state = SimpleNamespace(enabled=False, events=events, AM=manager, sm=SimpleNamespace(frame=1),
                          CP=None, personality=0, is_metric=True,
                          state_machine=SimpleNamespace(current_alert_types=['noEntry'], soft_disable_timer=0))
  update(state, None)
  assert manager.current_alert.alert_type == 'selfdriveInitializing/noEntry'
  assert EventName.wrongGear in events
  assert state_machine().update(events) == (False, False)
  # Startup explanation must not cover a real higher-priority fault.
  events.create_alerts = lambda *args: [gear, initializing, entry_alert('canError/noEntry', 5)]
  state.sm.frame += 1
  update(state, None)
  assert manager.current_alert.alert_type == 'canError/noEntry'


def test_gear_alert_returns_after_initialization_and_disable_alerts_are_retained():
  update, manager = alert_harness()
  gear = entry_alert('wrongGear/noEntry')
  events = Events({EventName.wrongGear, EventName.buttonEnable})
  events.create_alerts = lambda *args: [gear]
  state = SimpleNamespace(enabled=False, events=events, AM=manager, sm=SimpleNamespace(frame=1),
                          CP=None, personality=0, is_metric=True,
                          state_machine=SimpleNamespace(current_alert_types=['noEntry'], soft_disable_timer=0))
  update(state, None)
  assert manager.current_alert.alert_type == 'wrongGear/noEntry'
  assert state_machine().update(events) == (False, False)
  # Only the no-entry presentation is filtered; the USER_DISABLE alert survives.
  events.add(EventName.selfdriveInitializing)
  disable = entry_alert('wrongGear/userDisable')
  disable.event_type = 'userDisable'
  events.create_alerts = lambda *args: [disable]
  state.sm.frame += 1
  update(state, None)
  assert manager.current_alert.alert_type == 'wrongGear/userDisable'
  machine = state_machine()
  machine.state = State.enabled
  assert machine.update(events) == (False, False)
