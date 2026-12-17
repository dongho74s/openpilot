import json
import os
import signal
import sys
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import ambient_toggle, bridge
from openpilot.selfdrive.navdy.ambient_dark import DarkAmbient
from openpilot.selfdrive.navdy.ambient_toggle import AmbientToggle
from openpilot.selfdrive.navdy.tests.test_display import car, model, selfdrive


class Messages:
  def __init__(self):
    self.seen = dict.fromkeys(bridge.SERVICES, True)
    self.alive = dict.fromkeys(bridge.SERVICES, True)
    self.valid = dict.fromkeys(bridge.SERVICES, True)
    self.recv_time = dict.fromkeys(bridge.SERVICES, 100.0)
    self.logMonoTime = dict.fromkeys(bridge.SERVICES, 100_000_000_000)
    self.data = dict.fromkeys(bridge.SERVICES, None)
    self.data.update(deviceState=NS(started=True), carState=car(), selfdriveState=selfdrive(), modelV2=model(),
                     pandaStates=[], carControl=NS(latActive=True, longActive=True), carOutput=NS(actuatorsOutput=NS(accel=-0.5)))

  def __getitem__(self, service):
    return self.data[service]

  def delay(self, service, seconds):
    self.recv_time[service] = 100.0 - seconds
    self.logMonoTime[service] = round((100.0 - seconds) * 1e9)
    self.alive[service] = False


@pytest.fixture
def sm(monkeypatch):
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: 100.0)
  return Messages()


@pytest.fixture(autouse=True)
def no_hardware_door_thread(monkeypatch):
  monkeypatch.setattr(bridge, 'DoorMonitor', lambda camera=None: NS(camera_error='', start=lambda: None, close=lambda: None,
                                                     door_open=False, gm=True, error=''))


class StubClicks:
  """Stands in for the carState listener thread; `script` lists what take() returns, then 0."""
  script: list = []

  def __init__(self):
    self.error = ''
    self.started = self.closed = False

  def start(self):
    self.started = True

  def close(self):
    self.closed = True

  def take(self):
    return StubClicks.script.pop(0) if StubClicks.script else 0


@pytest.fixture(autouse=True)
def no_cancel_click_thread(monkeypatch):
  StubClicks.script = []
  monkeypatch.setattr(bridge, 'CancelClicks', StubClicks)


@pytest.fixture(autouse=True)
def dark_ambient_off(monkeypatch):
  # The device's real NavdyAmbientDarkOff must not leak into run() payload tests.
  monkeypatch.setattr(bridge, 'DarkAmbient', lambda: DarkAmbient(read=lambda: False))


def test_offroad_without_car_messages_keeps_ambient_heartbeat(sm):
  sm.data['deviceState'].started = False
  for service in ('carState', 'selfdriveState'):
    sm.delay(service, 10)
  payload = bridge.live_payload(sm, 1, door_open=True)
  assert payload['ambientState'] == 'offroad_door'
  assert payload['displayPower'] == 'offroad'
  assert not payload['active'] and payload['vEgoKph'] == 0
  assert payload['doorOpen']
  assert bridge.live_payload(sm, 2, door_open=False)['ambientState'] == 'offroad'


@pytest.mark.parametrize('condition,expected', [('offroad', True), ('onroad', True), ('ignition', True),
                                              ('stale_device', False), ('stale_panda', False), ('invalid_panda', False),
                                              ('empty_panda', False), ('unknown_panda', False)])
def test_usb_recovery_allows_onroad_but_requires_fresh_known_state(sm, condition, expected):
  sm.update = lambda _: None
  sm.data['deviceState'].started = condition == 'onroad'
  sm.data['pandaStates'] = [NS(pandaType='tres', ignitionLine=False, ignitionCan=False)]
  if condition == 'ignition':
    sm.data['pandaStates'][0].ignitionLine = True
  elif condition == 'empty_panda':
    sm.data['pandaStates'] = []
  elif condition == 'unknown_panda':
    sm.data['pandaStates'][0].pandaType = 'unknown'
  elif condition == 'stale_device':
    sm.delay('deviceState', 2)
  elif condition == 'stale_panda':
    sm.delay('pandaStates', 2)
  elif condition == 'invalid_panda':
    sm.valid['pandaStates'] = False
  assert bridge.usb_recovery_allowed(sm) is expected


@pytest.mark.parametrize('service', ['deviceState', 'pandaStates'])
def test_unknown_power_cannot_request_sleep(sm, service):
  sm.data['deviceState'].started = False
  sm.delay(service, 2)
  payload = bridge.live_payload(sm, 1)
  assert payload['displayPower'] == 'unknown'
  assert payload['ambientState'] == 'disconnected'


def test_ignition_before_onroad_wakes_without_fabricating_active_telemetry(sm):
  sm.data['deviceState'].started = False
  sm.data['pandaStates'] = [NS(ignitionLine=True, ignitionCan=False)]
  payload = bridge.live_payload(sm, 1)
  assert payload['displayPower'] == 'onroad' and payload['onroad']
  assert not payload['active'] and payload['vEgoKph'] == 0


def test_wayon_override_colors_reach_the_hud_gamma_corrected(sm):
  command = {'mode': 'manual', 'id': 'phone', 'zone1': {'enabled': True, 'rgb': [255, 98, 92], 'brightness': 100},
             'zone2': {'enabled': True, 'rgb': [255, 255, 255], 'brightness': 99}}
  payload = bridge.live_payload(sm, 1, ambient_override=command)
  assert payload['ambientOverride']['zone1']['rgb'] == [255, 31, 27]
  assert payload['ambientOverride']['zone2']['rgb'] == [255, 255, 255]
  assert command['zone1']['rgb'] == [255, 98, 92]


def test_ambient_override_is_carried_without_changing_display_state(sm):
  command = {'mode': 'profile', 'id': 'test'}
  payload = bridge.live_payload(sm, 1, ambient_override=command)
  assert payload['ambientOverride'] == command
  assert payload['active']


class RecordingDark:
  def __init__(self, result):
    self.result = result
    self.calls = []

  def update(self, **kwargs):
    self.calls.append(kwargs)
    return self.result


def test_dark_ambient_override_replaces_profile_with_car_light_inputs(sm):
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True, cameraValid=True, cameraLights=2))
  dark = RecordingDark({'mode': 'manual', 'id': 'carrot-dark-1'})
  payload = bridge.live_payload(sm, 1, ambient_override={'mode': 'profile'}, dark_ambient=dark)
  assert payload['ambientOverride'] == {'mode': 'manual', 'id': 'carrot-dark-1'}
  call = dark.calls[0]
  assert (call['dark'], call['onroad'], call['door_open'], call['camera']) == (True, True, False, 2)
  assert call['user_override'] == {'mode': 'profile'}
  assert payload['active'] and payload['ambientState'] == 'onroad'


def test_dark_ambient_without_command_keeps_user_override(sm):
  command = {'mode': 'manual', 'id': 'phone'}
  payload = bridge.live_payload(sm, 1, ambient_override=command, dark_ambient=RecordingDark(None))
  assert payload['ambientOverride'] == command
  assert 'ambientOverride' not in bridge.live_payload(sm, 2, dark_ambient=RecordingDark(None))


@pytest.mark.parametrize('state', [car(), car(ambientLight=NS(valid=False, dark=True)),
                                   car(ambientLight=NS(valid=True, dark=True), canValid=False)])
def test_dark_ambient_gets_unknown_without_a_valid_reading(sm, state):
  sm.data['carState'] = state
  dark = RecordingDark(None)
  bridge.live_payload(sm, 1, dark_ambient=dark)
  assert dark.calls[0]['dark'] is None


@pytest.mark.parametrize('light,camera', [
  (NS(valid=True, dark=True), None),
  (NS(valid=True, dark=True, cameraValid=False, cameraLights=1), None),
  (NS(valid=True, dark=True, cameraValid=True, cameraLights=0), 0),
  (NS(valid=True, dark=True, cameraValid=True, cameraLights=1), 1),
  (NS(valid=True, dark=True, cameraValid=True, cameraLights=7), None),
])
def test_dark_ambient_gets_the_camera_light_view(sm, light, camera):
  sm.data['carState'] = car(ambientLight=light)
  dark = RecordingDark(None)
  bridge.live_payload(sm, 1, dark_ambient=dark)
  assert dark.calls[0]['camera'] == camera


def test_dark_ambient_camera_unknown_with_invalid_can(sm):
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True, cameraValid=True, cameraLights=0), canValid=False)
  dark = RecordingDark(None)
  bridge.live_payload(sm, 1, dark_ambient=dark)
  assert dark.calls[0]['camera'] is None


@pytest.mark.parametrize('gear,parked', [('park', True), ('drive', False), ('reverse', False)])
def test_dark_ambient_gets_park_from_the_gear(sm, gear, parked):
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True), gearShifter=gear)
  dark = RecordingDark(None)
  bridge.live_payload(sm, 1, dark_ambient=dark)
  assert dark.calls[0]['parked'] is parked


def test_dark_ambient_offroad_and_car_door(sm):
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True), doorOpen=True)
  dark = RecordingDark(None)
  bridge.live_payload(sm, 1, dark_ambient=dark)
  assert dark.calls[0]['door_open'] is True
  sm.data['deviceState'].started = False
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True))
  bridge.live_payload(sm, 2, dark_ambient=dark)
  assert (dark.calls[1]['onroad'], dark.calls[1]['dark'], dark.calls[1]['camera']) == (False, None, None)


@pytest.mark.parametrize('service', ['carState', 'selfdriveState'])
def test_single_delayed_frame_does_not_clear_entire_display(sm, service):
  expected = bridge.live_payload(sm, 1)
  sm.delay(service, 0.15)
  assert bridge.live_payload(sm, 1) == expected


def test_zero_crossing_preserves_gear_but_not_stale_or_invalid_data(sm):
  sm.data['carState'].vEgo = -3.39526e-22
  sm.data['carState'].standstill = True
  result = bridge.live_payload(sm, 1)
  assert result['gear'] == 'drive'
  assert result['active'] and result['ambientState'] == 'onroad'
  sm.data['carState'].gearShifter = 'reverse'
  result = bridge.live_payload(sm, 2)
  assert result['gear'] == 'reverse' and result['ambientState'] == 'reverse'
  assert not result['active']
  sm.delay('carState', 0.6)
  result = bridge.live_payload(sm, 3)
  assert result['gear'] == 'unknown' and not result['active']
  sm.recv_time['carState'] = 100.0
  sm.logMonoTime['carState'] = 100_000_000_000
  sm.data['carState'].canValid = False
  result = bridge.live_payload(sm, 4)
  assert result['gear'] == 'unknown' and not result['active']


@pytest.mark.parametrize('age', [0.2, 0.4, 0.499])
def test_display_grace_is_bounded_by_receipt_age(sm, age):
  sm.delay('selfdriveState', age)
  assert bridge.live_payload(sm, 1)['active']


@pytest.mark.parametrize('service', ['carState', 'selfdriveState'])
@pytest.mark.parametrize('age', [0.5, 0.6, 1.0, 5.0])
def test_expired_critical_service_clears_display(sm, service, age):
  sm.delay(service, age)
  result = bridge.live_payload(sm, 1)
  assert not result['active']
  assert result['vEgoKph'] == 0
  assert result['setSpeedKph'] == 0
  assert result['navVehicles'] == []
  assert 'navPathLeft' not in result


@pytest.mark.parametrize('service', ['deviceState', 'carState', 'selfdriveState'])
def test_explicit_invalid_or_unseen_input_is_not_held(sm, service):
  sm.valid[service] = False
  assert not bridge.live_payload(sm, 1)['active']
  sm.valid[service] = True
  sm.seen[service] = False
  assert not bridge.live_payload(sm, 1)['active']


@pytest.mark.parametrize('update', ['disengage', 'offroad', 'reverse', 'canInvalid', 'canTimeout'])
def test_explicit_state_changes_take_effect_immediately(sm, update):
  assert bridge.live_payload(sm, 1)['active']
  if update == 'disengage':
    sm.data['selfdriveState'] = selfdrive(enabled=False, active=False)
  elif update == 'offroad':
    sm.data['deviceState'].started = False
  elif update == 'reverse':
    sm.data['carState'].gearShifter = 'reverse'
  elif update == 'canInvalid':
    sm.data['carState'].canValid = False
  else:
    sm.data['carState'].canTimeout = True
  assert not bridge.live_payload(sm, 2)['active']


def test_new_alert_is_not_debounced(sm):
  bridge.live_payload(sm, 1)
  sm.data['selfdriveState'] = selfdrive(active=False, enabled=False, alertText1='Take control',
                                      alertText2='Immediately', alertStatus='critical', alertSize='full')
  result = bridge.live_payload(sm, 2)
  assert not result['active']
  assert result['alertText1'] == 'Take control'
  assert result['alertText2'] == 'Immediately'
  assert result['alertStatus'] == 'critical'


@pytest.mark.parametrize('age,active', [(0.5, True), (1.0, True), (1.499, True), (1.5, False)])
def test_two_hz_device_state_has_its_own_deadline(sm, age, active):
  sm.delay('deviceState', age)
  assert bridge.live_payload(sm, 1)['active'] is active


@pytest.mark.parametrize('service', ['carState', 'selfdriveState'])
def test_delayed_queued_message_cannot_refresh_display(sm, service):
  sm.logMonoTime[service] = 99_000_000_000
  assert not bridge.live_payload(sm, 1)['active']


def test_stale_receipt_is_not_refreshed_by_publication_timestamp(sm):
  sm.recv_time['selfdriveState'] = 99.0
  assert not bridge.live_payload(sm, 1)['active']


@pytest.mark.parametrize('timestamp', [0, 101_000_000_000])
def test_missing_or_future_publication_time_is_not_fresh(sm, timestamp):
  sm.logMonoTime['selfdriveState'] = timestamp
  assert not bridge.live_payload(sm, 1)['active']


def test_stale_geometry_is_explicitly_cleared_at_hud(sm):
  assert bridge.live_payload(sm, 1)['navPathLeft']
  sm.delay('modelV2', 0.6)
  result = bridge.live_payload(sm, 2)
  assert result['active']
  assert result['navPathLeft'] == []
  assert result['navPathRight'] == []
  assert result['navVehicles'] == []


def test_recovery_requires_new_fresh_data(sm):
  sm.delay('selfdriveState', 0.6)
  assert not bridge.live_payload(sm, 1)['active']
  sm.alive['selfdriveState'] = True
  assert not bridge.live_payload(sm, 2)['active']
  sm.recv_time['selfdriveState'] = 100.0
  sm.logMonoTime['selfdriveState'] = 100_000_000_000
  assert bridge.live_payload(sm, 3)['active']


@pytest.mark.parametrize('received', [101.0, float('nan'), float('inf')])
def test_bad_receipt_time_is_rejected_and_diagnostics_are_json_safe(sm, received):
  sm.recv_time['selfdriveState'] = received
  sources = bridge.display_sources(sm)
  assert sources['selfdriveState']['reason'] == 'invalid_timestamp'
  json.dumps(sources, allow_nan=False)
  assert not bridge.live_payload(sm, 1, sources=sources)['active']


def run_fake_bridge(monkeypatch, tmp_path, *, connect_delay=0, invalidate=False, engaged=True, disconnect=False,
                    started_mono=None, on_connect=None, next_drive=None, link_down=False, panda_off_after=None):
  from openpilot import cereal

  monkeypatch.setattr(bridge, 'read_override', lambda: None)
  clock = NS(now=100.0)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  sm = Messages()
  sm.data['selfdriveState'] = selfdrive(active=engaged, enabled=engaged)
  if started_mono is not None:
    sm.data['deviceState'] = NS(started=True, startedMonoTime=started_mono)

  def update(timeout):
    if next_drive is not None and clock.now - 100 >= next_drive[0]:
      sm.data['deviceState'] = NS(started=True, startedMonoTime=next_drive[1])
    if panda_off_after is not None and clock.now - 100 >= panda_off_after:
      sm.data['pandaStates'] = [NS(ignitionLine=False, ignitionCan=False)]  # deviceState still says started
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now * 1e9))
    sm.valid['selfdriveState'] = not (invalidate and 0.19 < clock.now - 100 < 0.39)

  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda services: sm), raising=False)
  sent = []
  statuses = []
  connections = []

  class Transport:
    def connect(self):
      connections.append(clock.now)
      clock.now += connect_delay
      if link_down:
        raise ConnectionError('Navdy not found')
      if on_connect is not None:
        on_connect(sm)

    def exchange(self, payload):
      sent.append(payload)
      if disconnect and len(sent) == 1:
        raise ConnectionError('Navdy Bluetooth disconnected')
      return {'navigationFeedback': None}

    def close(self):
      pass

  monkeypatch.setattr(bridge, 'AdbTransport', Transport)
  atomic_json = bridge.atomic_json

  def capture(path, value):
    if path.name == 'status.json' and value.get('connected'):
      statuses.append(value)
    atomic_json(path, value)

  monkeypatch.setattr(bridge, 'atomic_json', capture)
  bridge.run(feedback=tmp_path / 'feedback.json', status=tmp_path / 'status.json',
             bluetooth_config=tmp_path / 'unconfigured-bluetooth.json',
             duration=2.6 if disconnect else 0.6)
  assert json.loads((tmp_path / 'status.json').read_text())['reason'] == 'bridge_stopped'
  assert not (tmp_path / 'feedback.json').exists()
  return sent, statuses, connections


def test_link_failure_remains_visible_after_success_and_shutdown(monkeypatch, tmp_path):
  _, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, disconnect=True)
  assert statuses
  for status in statuses:
    failure = status['diagnostics']['lastFailure']
    assert failure['phase'] == 'exchange'
    assert failure['reason'] == 'Navdy Bluetooth disconnected'
    assert status['connected'] and status['reason'] == ''
  stopped = json.loads((tmp_path / 'status.json').read_text())
  assert stopped['diagnostics']['lastFailure']['reason'] == 'Navdy Bluetooth disconnected'


def test_model_route_cache_precedes_feedback_and_rotates_after_clear(monkeypatch, tmp_path):
  from openpilot import cereal
  from openpilot.selfdrive.navdy.tests.test_model_navigation import packet

  clock = NS(now=100.0)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: int(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  monkeypatch.setattr(bridge, 'read_override', lambda: None)
  sm = Messages()
  def update(_):
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now * 1e9))
  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)

  first = packet()
  heartbeat = packet(sequence=2)
  heartbeat.pop('routeChunk')
  clear = dict(packet(sequence=3), active=False)
  replacement = packet([(38., 128.), (38.001, 128.001)], sequence=4)
  responses = [first, heartbeat, clear, replacement]
  exchanges = []
  class Transport:
    def connect(self):
      pass
    def exchange(self, payload):
      exchanges.append(payload)
      assert len(exchanges) <= len(responses)
      return {'modelNavigation': responses[len(exchanges) - 1]}
    def close(self):
      pass
  monkeypatch.setattr(bridge, 'AdbTransport', Transport)

  feedback = tmp_path / 'feedback.json'
  sidecar = tmp_path / 'feedback-model-route.json'
  events, caches = [], []
  original = bridge.atomic_json
  def capture(path, value):
    if path == feedback:
      token = value['modelRouteCacheToken']
      # Check the committed sidecar before the matching feedback is published.
      if token is None:
        assert not sidecar.exists()
      else:
        cached = json.loads(sidecar.read_text())
        assert cached['bridgeCacheToken'] == token
        caches.append(cached)
      events.append(('feedback', token))
    original(path, value)
    if path == sidecar:
      events.append(('sidecar', value['bridgeCacheToken']))
  monkeypatch.setattr(bridge, 'atomic_json', capture)
  bridge.run(feedback=feedback, status=tmp_path / 'status.json',
             bluetooth_config=tmp_path / 'unconfigured-bluetooth.json', duration=0.7)

  assert len(exchanges) == 4
  first_token, next_token = caches[0]['bridgeCacheToken'], caches[-1]['bridgeCacheToken']
  assert first_token != next_token
  assert events == [('sidecar', first_token), ('feedback', first_token), ('feedback', first_token),
                    ('feedback', None), ('sidecar', next_token), ('feedback', next_token)]
  assert caches[0] == caches[1]
  assert caches[0]['sha256'] == first['routeChunk']['sha256']
  assert caches[-1]['sha256'] == replacement['routeChunk']['sha256'] != caches[0]['sha256']
  assert caches[-1]['polyline6'] == replacement['routeChunk']['data']
  assert not sidecar.exists() and not feedback.exists()


def test_messages_are_refreshed_after_slow_connect(monkeypatch, tmp_path):
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, connect_delay=2)
  assert len(sent) == 1
  assert sent[0]['active']
  assert statuses[0]['display']['sources']['selfdriveState']['ageSeconds'] == 0


def test_dropouts_are_diagnosed_separately_from_usb_connection(monkeypatch, tmp_path):
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, invalidate=True)
  assert [p['active'] for p in sent] == [True, False, True]
  assert all(s['connected'] for s in statuses)
  assert statuses[0]['lastDisplayDropout'] is None
  assert statuses[1]['display']['sources']['selfdriveState']['reason'] == 'invalid'
  assert statuses[-1]['lastDisplayDropout']['sources'] == {'selfdriveState': 'invalid'}


def test_disengaged_telemetry_dropouts_are_also_recorded(monkeypatch, tmp_path):
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, invalidate=True, engaged=False)
  assert not any(p['active'] for p in sent)
  assert [p['vEgoKph'] for p in sent] == [75.6, 0, 75.6]
  assert statuses[-1]['lastDisplayDropout']['sources'] == {'selfdriveState': 'invalid'}


def test_reconnect_uses_new_messages(monkeypatch, tmp_path):
  sent, statuses, connections = run_fake_bridge(monkeypatch, tmp_path, disconnect=True)
  assert len(connections) == 2
  assert sent[-1]['active']
  assert statuses[-1]['display']['sources']['selfdriveState']['ageSeconds'] == 0


@pytest.mark.parametrize('hosts,wireless', [([], True), (['192.0.2.1', '192.0.2.2'], True),
                                         (['192.0.2.1'], False)])
def test_usb_disconnect_falls_back_and_reattach_takes_priority(monkeypatch, tmp_path, hosts, wireless):
  from openpilot import cereal
  clock = NS(now=100.0)
  sm = Messages()
  sent, statuses = [], []
  current = NS(writer=None, bluetooth_closed=False)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: int(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))

  def update(_):
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now*1e9))
  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: ('54:ED:A3:00:48:23' if wireless else None, False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: hosts)
  monkeypatch.setattr(bridge, 'SshTransport', lambda _: pytest.fail('Wireless handover tried a stale Jetson relay'))

  def usb_missing():
    return 100.1 < clock.now < 103.2 or 103.5 < clock.now < 106.6

  class Usb:
    def connect(self):
      if usb_missing():
        raise ConnectionError('Cable removed')
    def exchange(self, payload):
      if usb_missing():
        raise ConnectionError('Cable removed')
      if clock.now >= 103.2:
        assert current.bluetooth_closed
      assert current.writer in (None, self)
      current.writer = self
      sent.append(('usb', clock.now, payload['seq']))
      return {'navigationFeedback': None}
    def close(self):
      if current.writer is self:current.writer = None

  class Bluetooth:
    def __init__(self, peer):self.peer = peer
    def connect(self):
      current.bluetooth_closed = False
      clock.now += .3
    def exchange(self, payload, *, captured_ns=None):
      assert current.writer in (None, self)
      if wireless:
        assert captured_ns == int(clock.now * 1e9)
      current.writer = self
      sent.append(('bluetooth' if wireless else 'jetson', clock.now, payload['seq']))
      return {'navigationFeedback': None}
    def exchange_batch(self, payload, *, captured_ns):
      return [(self.exchange(payload, captured_ns=captured_ns), clock.now, 0.)]
    def close(self):
      current.bluetooth_closed = True
      if current.writer is self:current.writer = None

  class Probe:
    def __init__(self, factory):self.factory = factory; self.passed = False
    def poll(self, now):
      if usb_missing() or self.passed:return None
      self.passed = True
      candidate = self.factory()
      candidate.connect()
      return candidate
    def close(self):pass

  monkeypatch.setattr(bridge, 'AdbTransport', Usb)
  monkeypatch.setattr(bridge, 'BluetoothTransport', Bluetooth)
  if not wireless:
    monkeypatch.setattr(bridge, 'SshTransport', Bluetooth)
  monkeypatch.setattr(bridge, 'UsbProbe', Probe)
  original = bridge.atomic_json
  def capture(path, value):
    if path.name == 'status.json':statuses.append(value)
    original(path, value)
  monkeypatch.setattr(bridge, 'atomic_json', capture)
  bridge.run(feedback=tmp_path/'feedback.json', status=tmp_path/'status.json', duration=7)
  transports = [name for name, _, _ in sent]
  assert transports[0] == transports[-1] == 'usb'
  fallback = 'bluetooth' if wireless else 'jetson'
  assert fallback in transports
  transitions = [name for i, name in enumerate(transports) if i == 0 or name != transports[i-1]]
  assert transitions == ['usb', fallback, 'usb', fallback, 'usb']
  assert all(s['display']['sources']['selfdriveState']['ageSeconds'] == 0 for s in statuses if s.get('connected'))
  assert any(s.get('lastHandover', {}).get('to') == 'usb' for s in statuses if s.get('lastHandover'))
  assert current.writer is None and not (tmp_path/'feedback.json').exists()


@pytest.mark.parametrize('peer', [None, '54:ED:A3:00:48:23'])
def test_jetson_remains_available_without_working_bluetooth(monkeypatch, tmp_path, peer):
  from openpilot import cereal
  clock = NS(now=100.0)
  sm = Messages()
  sm.update = lambda _: None
  attempted = []
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: (peer, False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: ['192.0.2.1'])

  class MissingUsb:
    def connect(self):
      raise ConnectionError('No USB')
    def close(self):
      pass

  class MissingBluetooth(MissingUsb):
    def __init__(self, target):
      assert target == peer
    def connect(self):
      attempted.append('bluetooth')
      raise ConnectionError('Wireless unavailable')

  class Jetson:
    def __init__(self, host):
      assert host == '192.0.2.1'
      attempted.append('jetson')
    def connect(self):
      pass
    def exchange(self, payload):
      return {'navigationFeedback': None}
    def close(self):
      pass

  monkeypatch.setattr(bridge, 'AdbTransport', MissingUsb)
  monkeypatch.setattr(bridge, 'BluetoothTransport', MissingBluetooth)
  monkeypatch.setattr(bridge, 'SshTransport', Jetson)
  bridge.run(feedback=tmp_path/'feedback.json', status=tmp_path/'status.json', duration=3)
  assert attempted == (['bluetooth', 'jetson'] if peer else ['jetson'])


def test_dark_ambient_camera_record_follows_the_car_while_the_navdy_link_is_down(monkeypatch, tmp_path):
  from openpilot import cereal
  clock = NS(ns=100_000_000_000)  # integer nanoseconds: message and clock times stay equal
  sm = Messages()

  def update(_):
    for service in bridge.SERVICES:
      sm.recv_time[service] = clock.ns / 1e9
      sm.logMonoTime[service] = clock.ns
    if clock.ns >= 101_500_000_000:
      sm.data['deviceState'] = NS(started=False)  # ignition off; the link never comes up

  sm.update = update
  sm.data['carState'] = car(ambientLight=NS(valid=True, dark=True, cameraValid=True, cameraLights=1))
  ambient = DarkAmbient(read=lambda: True)
  seen = []
  observe = ambient.observe

  def recording_observe(**kwargs):
    observe(**kwargs)
    seen.append((kwargs['onroad'], kwargs['camera'], ambient.camera_seen))

  ambient.observe = recording_observe
  ambient.update = lambda **kwargs: pytest.fail('no payload goes out without a link')
  monkeypatch.setattr(bridge, 'DarkAmbient', lambda: ambient)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.ns / 1e9)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: clock.ns)
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'ns', clock.ns + round(seconds * 1e9)))
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: (None, False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: [])

  class MissingUsb:
    def connect(self):
      raise ConnectionError('No USB')
    def close(self):
      pass

  monkeypatch.setattr(bridge, 'AdbTransport', MissingUsb)
  bridge.run(feedback=tmp_path/'feedback.json', status=tmp_path/'status.json', duration=3)
  assert (True, 1, True) in seen
  assert seen[-1] == (False, None, False)


def test_jetson_connection_bootstraps_only_inactive_state():
  transport = bridge.SshTransport.__new__(bridge.SshTransport)
  sent = []
  transport.exchange = lambda payload: sent.append(payload)
  transport.connect()
  assert len(sent) == 1
  assert sent[0]['schema'] == 'navdy.openpilot.v1'
  assert not sent[0]['active'] and not sent[0]['onroad']
  assert 'displayPower' not in sent[0]
  assert sent[0]['vEgoKph'] == 0 and sent[0]['navVehicles'] == []


@pytest.mark.parametrize('reconnect_fails', [False, True])
def test_healthy_bluetooth_retries_itself_before_unavailable_jetson(monkeypatch, tmp_path, reconnect_fails):
  from openpilot import cereal
  clock = NS(now=100.0)
  sm = Messages()
  attempts = []
  state = NS(failed=False)
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: int(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  sm.update = lambda _: None
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: ('54:ED:A3:00:48:23', False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: ['192.0.2.1'])
  monkeypatch.setattr(bridge, 'UsbProbe', lambda _: NS(poll=lambda now: None, close=lambda: None))

  class MissingUsb:
    def connect(self):
      raise ConnectionError('No USB')
    def close(self):
      pass

  class Wireless:
    def __init__(self, peer):
      self.peer = peer
    def connect(self):
      attempts.append('bluetooth')
      if reconnect_fails and len(attempts) == 2:
        raise ConnectionError('Radio unavailable during retry')
    def exchange(self, payload, *, captured_ns):
      if clock.now >= 102.5 and not state.failed:
        state.failed = True
        raise TimeoutError('Temporary radio interruption after healthy session')
      return {'navigationFeedback': None}
    def exchange_batch(self, payload, *, captured_ns):
      return [(self.exchange(payload, captured_ns=captured_ns), clock.now, 0.)]
    def close(self):
      pass

  class MissingJetson(MissingUsb):
    def __init__(self, host):
      attempts.append('jetson')

  monkeypatch.setattr(bridge, 'AdbTransport', MissingUsb)
  monkeypatch.setattr(bridge, 'BluetoothTransport', Wireless)
  monkeypatch.setattr(bridge, 'SshTransport', MissingJetson)
  bridge.run(feedback=tmp_path/'feedback.json', status=tmp_path/'status.json', duration=10)
  assert state.failed
  assert attempts == (['bluetooth', 'bluetooth', 'jetson'] if reconnect_fails else ['bluetooth', 'bluetooth'])


@pytest.mark.parametrize('scenario', ['only', 'retry', 'missing_peer', 'enable_live', 'disable_live',
                                      'corrupt_live', 'disable_peer_live'])
def test_bluetooth_only_keeps_usb_for_diagnostics(monkeypatch, tmp_path, scenario):
  from openpilot import cereal
  clock = NS(now=100.0, changed=False, failed=False)
  sm = Messages()
  connections, sent, statuses, probes = [], [], [], []
  config = tmp_path / 'bluetooth.json'
  value = {'enabled': scenario != 'missing_peer', 'peer': '54:ED:A3:00:48:23',
           'bluetooth_only': scenario != 'enable_live'}
  config.write_text(json.dumps(value))
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: int(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))

  def update(_):
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now * 1e9))
    if clock.now >= 104.9 and not clock.changed:
      clock.changed = True
      if scenario == 'enable_live':
        value['bluetooth_only'] = True
      elif scenario == 'disable_live':
        value['bluetooth_only'] = False
      elif scenario == 'disable_peer_live':
        value['enabled'] = False
      config.write_text('invalid json' if scenario == 'corrupt_live' else json.dumps(value))

  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: pytest.fail('Bluetooth-only must not use Jetson'))

  class Usb:
    def connect(self):
      connections.append('usb')
    def exchange(self, payload):
      sent.append('usb')
      return {}
    def close(self):
      pass

  class Wireless:
    def __init__(self, peer):
      self.peer = peer
    def connect(self):
      connections.append('bluetooth')
    def exchange(self, payload, *, captured_ns):
      if scenario == 'retry' and not clock.failed:
        clock.failed = True
        raise ConnectionError('Intentional wireless failure')
      assert payload['active']
      sent.append('bluetooth')
      return {}
    def exchange_batch(self, payload, *, captured_ns):
      return [(self.exchange(payload, captured_ns=captured_ns), clock.now, 0.)]
    def close(self):
      pass

  class Probe:
    def __init__(self, factory):
      pass
    def poll(self, now):
      probes.append(now)
      return None
    def close(self):
      pass

  original = bridge.atomic_json
  def capture(path, value):
    if path.name == 'status.json':
      statuses.append(value)
    original(path, value)

  monkeypatch.setattr(bridge, 'AdbTransport', Usb)
  monkeypatch.setattr(bridge, 'BluetoothTransport', Wireless)
  monkeypatch.setattr(bridge, 'UsbProbe', Probe)
  monkeypatch.setattr(bridge, 'atomic_json', capture)
  bridge.run(feedback=tmp_path / 'feedback.json', status=tmp_path / 'status.json',
             bluetooth_config=config, duration=7.5)
  assert not probes
  if scenario == 'enable_live':
    assert connections == ['usb', 'bluetooth'] and sent[-1] == 'bluetooth'
  elif scenario == 'disable_live':
    assert connections == ['bluetooth', 'usb'] and sent[-1] == 'usb'
  elif scenario == 'missing_peer':
    assert not connections and not sent
  else:
    assert connections == ['bluetooth'] * (2 if scenario == 'retry' else 1)
    assert set(sent) == {'bluetooth'}
  if scenario in ('missing_peer', 'corrupt_live', 'disable_peer_live'):
    assert not statuses[-2]['connected']
    assert statuses[-2]['transportPolicy'] == 'bluetooth_only'
  assert statuses[-1]['reason'] == 'bridge_stopped'


def test_pipeline_empty_polls_do_not_republish_or_rejuvenate_navigation(monkeypatch, tmp_path):
  from openpilot import cereal
  clock = NS(now=100.)
  sm = Messages()
  sm.update = lambda _: None
  writes, ages, accepts = [], [], []
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: round(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: ('54:ED:A3:00:48:23', True))
  monkeypatch.setattr(bridge, 'age_model_feedback', lambda value, elapsed: ages.append(elapsed))
  tracker = bridge.ModelNavigationTracker()
  original_accept = tracker.accept
  def accept(value, received, now):
    accepts.append((value, received, now))
    original_accept(value, received, now)
  tracker.accept = accept
  monkeypatch.setattr(bridge, 'ModelNavigationTracker', lambda: tracker)

  class Wireless:
    def __init__(self, peer):
      self.peer, self.calls = peer, 0
    def connect(self):pass
    def close(self):pass
    def exchange_batch(self, payload, *, captured_ns):
      self.calls += 1
      if self.calls == 3:
        return [({'navigationFeedback': {'sequence': 1}}, clock.now - .02, 420.),
                ({'navigationFeedback': {'sequence': 2}}, clock.now - .01, 210.)]
      return []

  original_write = bridge.atomic_json
  def write(path, value):
    if path.name == 'feedback.json':
      writes.append(value)
    original_write(path, value)
  monkeypatch.setattr(bridge, 'BluetoothTransport', Wireless)
  monkeypatch.setattr(bridge, 'atomic_json', write)
  bridge.run(feedback=tmp_path/'feedback.json', status=tmp_path/'status.json', duration=1.1)
  assert ages == [420., 210.] and len(accepts) == 2
  assert len(writes) == 1
  assert writes[0]['feedback']['navigationFeedback']['sequence'] == 2
  assert writes[0]['receivedAt'] == pytest.approx(100.39)


def toggled_off():
  toggle = AmbientToggle()
  toggle.observe(onroad=True, clicks=1, drive=42_000_000_000)
  return toggle


@pytest.mark.parametrize('dark,user', [(None, None), ({'mode': 'manual', 'id': 'carrot-dark-1'}, None),
                                       (None, {'mode': 'manual', 'id': 'phone', 'zone1': {'enabled': True}})])
def test_toggle_off_wins_over_dark_off_and_the_users_command(sm, dark, user):
  payload = bridge.live_payload(sm, 1, ambient_override=user, dark_ambient=RecordingDark(dark), ambient_toggle=toggled_off())
  assert payload['ambientOverride']['id'].startswith('carrot-quiet-')
  assert payload['ambientOverride']['blockOverspeed'] is True


def test_toggle_release_never_replaces_dark_off_or_the_users_command(sm):
  dark = {'mode': 'manual', 'id': 'carrot-dark-1'}
  assert bridge.live_payload(sm, 1, dark_ambient=RecordingDark(dark), ambient_toggle=AmbientToggle())['ambientOverride'] == dark
  user = {'mode': 'manual', 'id': 'phone'}
  assert bridge.live_payload(sm, 1, ambient_override=user, ambient_toggle=AmbientToggle())['ambientOverride'] == user
  assert bridge.live_payload(sm, 1, ambient_toggle=AmbientToggle())['ambientOverride'] == {'mode': 'auto'}


@pytest.mark.parametrize('change', ['park', 'door', 'offroad'])
def test_toggle_off_lets_park_doors_and_ignition_off_through(sm, change):
  if change == 'park':
    sm.data['carState'] = car(gearShifter='park')
  elif change == 'door':
    sm.data['carState'] = car(doorOpen=True)
  else:
    sm.data['deviceState'].started = False
  payload = bridge.live_payload(sm, 1, ambient_toggle=toggled_off())
  assert payload['ambientOverride'] == {'mode': 'auto'}


def refresh(sm, service, now=100.0):
  sm.recv_time[service], sm.logMonoTime[service] = now, round(now * 1e9)


def observe_snapshot(toggle, sm):
  sources = bridge.display_sources(sm)
  toggle.observe(onroad=bridge.switch_road_state(sm, sources), drive=bridge.fresh_drive_id(sm, sources))


@pytest.mark.parametrize('missed', ['unknown_road', 'blocked_loop'])
@pytest.mark.parametrize('no_id', ['not_started_yet', 'device_stale'])
@pytest.mark.parametrize('car_stale', [False, True])
def test_the_last_drives_off_waits_for_the_new_drive_id(sm, monkeypatch, missed, no_id, car_stale):
  # Codex re-review 4: the bridge may have missed the ignition-off (an unknown road state in between, or a loop that
  # did not run for a while), and the panda says onroad before deviceState has the new id.
  toggle = toggled_off()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  assert bridge.live_payload(sm, 0, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True  # last gear D
  now = 100.0
  if missed == 'unknown_road':
    sm.delay('deviceState', 2)
    sm.delay('pandaStates', 2)
    assert bridge.fresh_road_state(sm) is None
    observe_snapshot(toggle, sm)
    refresh(sm, 'pandaStates')
  else:
    now = 100.0 + ambient_toggle.ONROAD_GAP_S + 1.0
    monkeypatch.setattr(bridge.time, 'monotonic', lambda: now)
    for service in bridge.SERVICES:
      refresh(sm, service, now)
  sm.data['pandaStates'] = [NS(ignitionLine=True, ignitionCan=False)]
  if no_id == 'not_started_yet':
    sm.data['deviceState'] = NS(started=False, startedMonoTime=0)
    refresh(sm, 'deviceState', now)
  else:
    sm.delay('deviceState', 2 + now - 100.0)
  if car_stale:
    sm.delay('carState', 2 + now - 100.0)  # gear unknown, still inside the hold
  observe_snapshot(toggle, sm)
  payload = bridge.live_payload(sm, 1, ambient_toggle=toggle)
  assert payload['onroad'] and payload['ambientOverride'] == {'mode': 'auto'}
  sm.data['deviceState'] = NS(started=True, startedMonoTime=43_000_000_000)
  refresh(sm, 'deviceState', now)
  observe_snapshot(toggle, sm)
  assert not toggle.off and bridge.live_payload(sm, 2, ambient_toggle=toggle)['ambientOverride'] == {'mode': 'auto'}


def test_a_stale_device_state_in_the_same_drive_keeps_it_off(sm):
  # Codex re-review 5: only deviceState stops in the middle of the drive; the panda still says onroad.
  toggle = toggled_off()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  sm.data['pandaStates'] = [NS(ignitionLine=True, ignitionCan=False)]
  observe_snapshot(toggle, sm)
  assert bridge.live_payload(sm, 0, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True
  sm.delay('deviceState', 2)
  assert bridge.fresh_drive_id(sm) is None and bridge.fresh_road_state(sm) is True
  for sequence in (1, 2, 3):
    observe_snapshot(toggle, sm)
    assert bridge.live_payload(sm, sequence, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True
  refresh(sm, 'deviceState')
  observe_snapshot(toggle, sm)
  assert bridge.live_payload(sm, 4, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True


def test_a_panda_ignition_off_ends_the_drive_while_device_state_still_says_started(sm, monkeypatch):
  # Codex re-review 6: the panda reports the ignition off while the last deviceState (not 1.5 s old yet) still says
  # started, comes back on before that sample expires, and the next drive's id is late. The road state stays True
  # all along, yet the last drive's off must not come back in D.
  clock = [100.0]
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock[0])
  toggle = toggled_off()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  sm.data['pandaStates'] = [NS(ignitionLine=True, ignitionCan=False)]
  observe_snapshot(toggle, sm)
  assert bridge.live_payload(sm, 0, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True

  def step(now, ignition, gear):
    clock[0] = now
    sm.data['pandaStates'] = [NS(ignitionLine=ignition, ignitionCan=False)]
    sm.data['carState'] = car(gearShifter=gear)
    for service in ('pandaStates', 'carState'):
      refresh(sm, service, now)
    observe_snapshot(toggle, sm)
    return bridge.live_payload(sm, round(now * 10), ambient_toggle=toggle)

  for now in (100.2, 100.4, 100.6, 100.8, 101.0, 101.2):
    assert bridge.fresh_road_state(sm) is True  # the deviceState from 100.0 still says started
    assert step(now, False, 'park')['ambientOverride'] == {'mode': 'auto'}
    assert bridge.switch_road_state(sm) is False and not toggle.off
  assert step(101.4, True, 'park')['ambientOverride'] == {'mode': 'auto'}
  assert bridge.fresh_drive_id(sm) == 42_000_000_000  # the old sample, 1.4 s old
  payload = step(101.6, True, 'park')
  assert bridge.fresh_drive_id(sm) is None and payload['ambientOverride'] == {'mode': 'auto'}
  payload = step(101.8, True, 'drive')
  assert payload['onroad'] and payload['ambientOverride'] == {'mode': 'auto'}
  sm.data['deviceState'] = NS(started=True, startedMonoTime=43_000_000_000)
  refresh(sm, 'deviceState', 102.4)
  assert step(102.4, True, 'drive')['ambientOverride'] == {'mode': 'auto'} and not toggle.off


@pytest.mark.parametrize('pandas,device,want', [
  ([NS(ignitionLine=False, ignitionCan=False)], NS(started=True), False),
  ([NS(ignitionLine=False, ignitionCan=False), NS(ignitionLine=False, ignitionCan=True)], NS(started=True), True),
  ([], NS(started=True), True),
  ([NS(ignitionLine=True, ignitionCan=False)], NS(started=False), False),  # hardwared is between drives (re-review 8)
  ([NS(ignitionLine=False, ignitionCan=False)], None, False),
])
def test_switch_road_state_takes_a_fresh_panda_ignition_off_as_an_ignition_off(sm, pandas, device, want):
  sm.data['pandaStates'] = pandas
  if device is None:
    sm.delay('deviceState', 2)
  else:
    sm.data['deviceState'] = device
  assert bridge.switch_road_state(sm) is want


def test_an_invalid_device_state_never_shields_a_panda_ignition_off(sm):
  sm.data['pandaStates'] = [NS(ignitionLine=False, ignitionCan=False)]
  sm.data['deviceState'] = NS(started=True, startedMonoTime=sm.logMonoTime['pandaStates'] + 1)
  assert bridge.switch_road_state(sm) is True  # a valid drive started after the sample: not its ignition-off
  sm.valid['deviceState'] = False
  assert bridge.switch_road_state(sm) is False


def test_switch_road_state_ignores_a_stale_panda(sm):
  sm.data['pandaStates'] = [NS(ignitionLine=False, ignitionCan=False)]
  sm.delay('pandaStates', 2)
  assert bridge.switch_road_state(sm) is True  # only the fresh deviceState counts, as in fresh_road_state


@pytest.mark.parametrize('types', [('unknown',), ('tres',), ('unknown', 'tres'), ('tres', 'unknown'), ('cuatro', 'redPanda')])
@pytest.mark.parametrize('ignitions', [0, 1, 2, 3])
def test_switch_road_state_is_hardwareds_own_ignition_test(sm, types, ignitions):
  # hardwared: ignition = any(ps.ignitionLine or ps.ignitionCan for ps in pandaStates if ps.pandaType != unknown).
  from openpilot.cereal import log
  pandas = log.Event.new_message().init('pandaStates', len(types))
  for i, kind in enumerate(types):
    pandas[i].pandaType = kind
    pandas[i].ignitionLine = bool(ignitions >> i & 1) and i % 2 == 0
    pandas[i].ignitionCan = bool(ignitions >> i & 1) and i % 2 == 1
  sm.data['pandaStates'] = pandas
  sm.data['deviceState'] = NS(started=True)
  hardwared = any(ps.ignitionLine or ps.ignitionCan for ps in pandas if ps.pandaType != log.PandaState.PandaType.unknown)
  assert bridge.switch_road_state(sm) is hardwared


def test_ended_id_hold_outlasts_a_device_state_from_before_the_ignition_off():
  # hardwared publishes deviceState at 2 Hz (and at once on an ignition edge); the bridge takes it for DEVICE_MAX_AGE.
  assert ambient_toggle.ENDED_ID_HOLD_S > bridge.DEVICE_MAX_AGE + 0.5


def ignition_step(sm, toggle, clock, now, ignition, gear, clicks=()):
  clock[0] = now
  sm.data['pandaStates'] = [NS(ignitionLine=ignition, ignitionCan=False)]
  sm.data['carState'] = car(gearShifter=gear)
  for service in ('pandaStates', 'carState'):
    refresh(sm, service, now)
  sources = bridge.display_sources(sm)
  toggle.observe(onroad=bridge.switch_road_state(sm, sources), clicks=list(clicks), drive=bridge.fresh_drive_id(sm, sources))
  return bridge.live_payload(sm, round(now * 10), ambient_toggle=toggle)


def test_a_restarted_bridge_first_seeing_the_ignition_off_never_brings_the_last_off_back(sm, monkeypatch, tmp_path):
  # Codex re-review 7: the last drive's off is stored, navdy_bridge restarts, and its first looks already have the
  # panda's ignition-off while the last deviceState (not 1.5 s old yet) still says started. The panda is back on before
  # that sample expires, and the car is in D before the new id.
  clock = [100.0]
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock[0])
  store = tmp_path / 'toggle.json'
  AmbientToggle(store=str(store)).observe(onroad=True, clicks=1, drive=42_000_000_000)
  assert json.loads(store.read_text()) == {'drive': 42_000_000_000, 'off': True}
  toggle = AmbientToggle(store=str(store))
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  for now in (100.2, 100.4):
    assert ignition_step(sm, toggle, clock, now, False, 'park')['ambientOverride'] == {'mode': 'auto'}
  assert not store.exists()
  assert ignition_step(sm, toggle, clock, 101.2, True, 'park')['ambientOverride'] == {'mode': 'auto'}
  payload = ignition_step(sm, toggle, clock, 101.4, True, 'drive')
  assert bridge.fresh_drive_id(sm) == 42_000_000_000 and payload['ambientOverride'] == {'mode': 'auto'}
  assert ignition_step(sm, toggle, clock, 101.8, True, 'drive')['ambientOverride'] == {'mode': 'auto'}
  sm.data['deviceState'] = NS(started=True, startedMonoTime=43_000_000_000)
  refresh(sm, 'deviceState', 102.4)
  assert ignition_step(sm, toggle, clock, 102.4, True, 'drive')['ambientOverride'] == {'mode': 'auto'}
  assert not toggle.off and json.loads(store.read_text()) == {'drive': 43_000_000_000, 'off': False}


def test_a_new_drives_double_click_before_its_id_is_kept(sm, monkeypatch):
  # Codex re-review 7: after the ignition-off the panda is back on while the last deviceState still has the last
  # drive's id; a double click of the new drive (found at 101.26 s) completes before the new id (started 100.4 s).
  clock = [100.0]
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock[0])
  toggle = AmbientToggle()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  assert ignition_step(sm, toggle, clock, 100.0, True, 'drive')['ambientOverride'] == {'mode': 'auto'}
  ignition_step(sm, toggle, clock, 100.2, False, 'park')
  ignition_step(sm, toggle, clock, 100.4, True, 'park')
  payload = ignition_step(sm, toggle, clock, 101.4, True, 'drive', clicks=[101.26])
  assert bridge.fresh_drive_id(sm) == 42_000_000_000 and payload['ambientOverride'] == {'mode': 'auto'}
  sm.data['deviceState'] = NS(started=True, startedMonoTime=100_400_000_000)
  refresh(sm, 'deviceState', 101.8)
  payload = ignition_step(sm, toggle, clock, 101.8, True, 'drive')
  assert toggle.off and payload['ambientOverride']['blockOverspeed'] is True
  assert ignition_step(sm, toggle, clock, 102.0, True, 'drive')['ambientOverride']['blockOverspeed'] is True


@pytest.mark.parametrize('panda', ['still_on', 'invalid_off'])
def test_a_device_state_between_drives_ends_the_drive_whatever_the_panda_says(sm, monkeypatch, panda):
  # Codex re-review 8: hardwared ended the drive (deviceState says not started) on a panda sample the bridge never
  # used: one it missed (the next one is on again) or one it drops as invalid. The new id is late; D comes first.
  clock = [100.0]
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock[0])
  toggle = AmbientToggle()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  assert ignition_step(sm, toggle, clock, 100.0, True, 'drive', clicks=[99.0])['ambientOverride']['blockOverspeed'] is True
  sm.data['deviceState'] = NS(started=False, startedMonoTime=0)
  refresh(sm, 'deviceState', 100.2)
  if panda == 'still_on':
    ignition_step(sm, toggle, clock, 100.2, True, 'park')
  else:
    clock[0] = 100.2
    sm.data['pandaStates'] = [NS(pandaType='tres', ignitionLine=False, ignitionCan=False)]
    refresh(sm, 'pandaStates', 100.2)
    sm.valid['pandaStates'] = False
    observe_snapshot(toggle, sm)
    sm.valid['pandaStates'] = True
  assert not toggle.off
  payload = ignition_step(sm, toggle, clock, 100.6, True, 'drive')
  assert payload['onroad'] and payload['ambientOverride'] == {'mode': 'auto'}
  sm.data['deviceState'] = NS(started=True, startedMonoTime=100_500_000_000)
  refresh(sm, 'deviceState', 100.8)
  assert ignition_step(sm, toggle, clock, 100.8, True, 'drive')['ambientOverride'] == {'mode': 'auto'}


def test_a_panda_ignition_off_from_before_the_new_drive_never_ends_it(sm, monkeypatch):
  # Codex re-review 8: the new drive's deviceState (started at 100.35 s) arrives while the last panda sample is still
  # the ignition-off published at 100.2 s. That sample is older than the drive: the drive is on, its double click counts.
  clock = [100.0]
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock[0])
  toggle = AmbientToggle()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  ignition_step(sm, toggle, clock, 100.0, True, 'drive')
  ignition_step(sm, toggle, clock, 100.2, False, 'park')
  clock[0] = 100.4
  sm.data['deviceState'] = NS(started=True, startedMonoTime=100_350_000_000)
  refresh(sm, 'deviceState', 100.4)
  assert bridge.switch_road_state(sm) is True and bridge.fresh_drive_id(sm) == 100_350_000_000
  observe_snapshot(toggle, sm)
  assert toggle.drive == 100_350_000_000
  sm.data['deviceState'].startedMonoTime = sm.logMonoTime['pandaStates']  # a drive started with that very sample
  assert bridge.switch_road_state(sm) is False
  sm.data['deviceState'].startedMonoTime = 100_350_000_000
  clock[0] = 101.4
  refresh(sm, 'deviceState', 101.4)
  sm.data['carState'] = car(gearShifter='drive')
  refresh(sm, 'carState', 101.4)
  sources = bridge.display_sources(sm)
  toggle.observe(onroad=bridge.switch_road_state(sm, sources), clicks=[100.45], drive=bridge.fresh_drive_id(sm, sources))
  assert toggle.off and bridge.live_payload(sm, 1, ambient_toggle=toggle)['ambientOverride']['blockOverspeed'] is True


def test_a_double_click_in_the_loop_reaches_the_hud(monkeypatch, tmp_path):
  StubClicks.script = [1]
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000)
  assert sent and all(payload['ambientOverride']['id'].startswith('carrot-quiet-') for payload in sent)
  assert statuses[-1]['ambient']['toggle']['off'] is True
  assert statuses[-1]['ambient']['clicksError'] == ''


def test_the_loop_keeps_the_drives_choice_across_a_bridge_restart(monkeypatch, tmp_path):
  StubClicks.script = [1]
  _, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000)
  assert statuses[-1]['ambient']['toggle']['drive'] == 42_000_000_000
  with open(ambient_toggle.STORE_PATH) as f:
    assert json.load(f) == {'drive': 42_000_000_000, 'off': True}
  # The same drive after a restart starts off without a click; another drive starts on.
  (tmp_path / 'again').mkdir()
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path / 'again', started_mono=42_000_000_000)
  toggle = statuses[-1]['ambient']['toggle']
  assert toggle['off'] is True and toggle['switches'] == 0
  assert all(payload['ambientOverride']['id'].startswith('carrot-quiet-') for payload in sent)
  (tmp_path / 'next').mkdir()
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path / 'next', started_mono=43_000_000_000)
  assert statuses[-1]['ambient']['toggle']['off'] is False
  assert not any(payload.get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-') for payload in sent)


def test_a_new_drive_seen_in_the_loop_starts_on(monkeypatch, tmp_path):
  # Switched off in drive 42; the bridge then sees drive 43 without an ignition-off in between (no reconnect).
  StubClicks.script = [1]
  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000,
                                      next_drive=(0.3, 43_000_000_000))
  assert any(payload.get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-') for payload in sent)
  toggle = statuses[-1]['ambient']['toggle']
  assert toggle['drive'] == 43_000_000_000 and toggle['off'] is False
  assert not sent[-1].get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-')


def test_a_drive_that_starts_while_connecting_never_gets_the_last_drives_off(monkeypatch, tmp_path):
  # This drive was switched off (a restarted bridge finds it in the store); the car went off and on again while the
  # link was being opened, so the first payload already belongs to the next drive.
  with open(ambient_toggle.STORE_PATH, 'w') as f:
    json.dump({'drive': 42_000_000_000, 'off': True}, f)

  def next_drive(sm):
    sm.data['deviceState'] = NS(started=True, startedMonoTime=43_000_000_000)

  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000, on_connect=next_drive)
  assert sent and statuses[-1]['ambient']['toggle']['drive'] == 43_000_000_000
  assert not any(payload.get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-') for payload in sent)


def test_the_loop_takes_a_panda_ignition_off_as_the_end_of_the_drive(monkeypatch, tmp_path):
  # Codex re-review 6, the loop's own observe (the link is down, so no payload phase runs): the panda reports the
  # ignition off while deviceState still says started; the drive's off is dropped and forgotten.
  with open(ambient_toggle.STORE_PATH, 'w') as f:
    json.dump({'drive': 42_000_000_000, 'off': True}, f)
  sent, _, connections = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000, link_down=True,
                                         panda_off_after=0.2)
  assert connections and not sent
  assert not os.path.exists(ambient_toggle.STORE_PATH)


def test_the_payload_phase_takes_a_panda_ignition_off_seen_while_connecting(monkeypatch, tmp_path):
  # Codex re-review 6, the payload phase's observe: the connect itself is the first to see the panda's ignition-off
  # (deviceState still says started), so the first payload must already be on.
  with open(ambient_toggle.STORE_PATH, 'w') as f:
    json.dump({'drive': 42_000_000_000, 'off': True}, f)

  def ignition_off(sm):
    sm.data['pandaStates'] = [NS(ignitionLine=False, ignitionCan=False)]

  sent, statuses, _ = run_fake_bridge(monkeypatch, tmp_path, started_mono=42_000_000_000, on_connect=ignition_off)
  assert sent and sent[0]['ambientOverride'] == {'mode': 'auto'}
  assert not any(payload.get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-') for payload in sent)
  assert statuses[-1]['ambient']['toggle']['off'] is False


def test_the_first_usb_payload_after_a_handover_belongs_to_the_new_drive(monkeypatch, tmp_path):
  # Codex re-review 3: the handover's own sm.update is the first to see the next drive. The last drive was switched
  # off (restored from the store); the first USB payload must already be the new drive's (on).
  from openpilot import cereal
  with open(ambient_toggle.STORE_PATH, 'w') as f:
    json.dump({'drive': 42_000_000_000, 'off': True}, f)
  clock = NS(now=100.0, handed_over=False)
  sm = Messages()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)
  sent = []
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'monotonic_ns', lambda: int(clock.now * 1e9))
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  monkeypatch.setattr(bridge, 'read_override', lambda: None)

  def update(_):
    if clock.handed_over:
      sm.data['deviceState'] = NS(started=True, startedMonoTime=43_000_000_000)
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now * 1e9))

  sm.update = update
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: ('54:ED:A3:00:48:23', False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: [])

  class Usb:
    def connect(self):
      if not clock.handed_over:
        raise ConnectionError('No USB')
    def exchange(self, payload):
      sent.append(('usb', payload))
      return {'navigationFeedback': None}
    def close(self):
      pass

  class Bluetooth:
    def __init__(self, peer):
      self.peer = peer
    def connect(self):
      pass
    def exchange_batch(self, payload, *, captured_ns):
      sent.append(('bluetooth', payload))
      return [({'navigationFeedback': None}, clock.now, 0.)]
    def close(self):
      pass

  class Probe:
    def __init__(self, factory):
      self.factory = factory
    def poll(self, now):
      if now < 100.3 or clock.handed_over:
        return None
      clock.handed_over = True  # the handover's sm.update sees the next drive
      candidate = self.factory()
      candidate.connect()
      return candidate
    def close(self):
      pass

  monkeypatch.setattr(bridge, 'AdbTransport', Usb)
  monkeypatch.setattr(bridge, 'BluetoothTransport', Bluetooth)
  monkeypatch.setattr(bridge, 'UsbProbe', Probe)
  bridge.run(feedback=tmp_path / 'feedback.json', status=tmp_path / 'status.json', duration=0.8)
  quiet = lambda payload: payload.get('ambientOverride', {}).get('id', '').startswith('carrot-quiet-')
  wireless = [payload for name, payload in sent if name == 'bluetooth']
  usb = [payload for name, payload in sent if name == 'usb']
  assert wireless and usb and quiet(wireless[0])
  assert not any(quiet(payload) for payload in usb)


def test_a_double_click_while_the_link_is_down_is_kept_for_the_drive(monkeypatch, tmp_path):
  # No Navdy link at all: the loop's own observe switches it (with the drive id) and stores it for this drive.
  from openpilot import cereal
  StubClicks.script = [1]
  clock = NS(now=100.0)
  sm = Messages()
  sm.data['deviceState'] = NS(started=True, startedMonoTime=42_000_000_000)

  def update(_):
    sm.recv_time = dict.fromkeys(bridge.SERVICES, clock.now)
    sm.logMonoTime = dict.fromkeys(bridge.SERVICES, int(clock.now * 1e9))

  sm.update = update
  monkeypatch.setattr(bridge.time, 'monotonic', lambda: clock.now)
  monkeypatch.setattr(bridge.time, 'sleep', lambda seconds: setattr(clock, 'now', clock.now + seconds))
  monkeypatch.setattr(cereal, 'messaging', NS(SubMaster=lambda _: sm), raising=False)
  monkeypatch.setattr(bridge, 'configured_connection', lambda _: (None, False))
  monkeypatch.setattr(bridge, 'jetson_candidates', lambda: [])

  class MissingUsb:
    def connect(self):
      raise ConnectionError('No USB')
    def close(self):
      pass

  monkeypatch.setattr(bridge, 'AdbTransport', MissingUsb)
  bridge.run(feedback=tmp_path / 'feedback.json', status=tmp_path / 'status.json', duration=1)
  with open(ambient_toggle.STORE_PATH) as f:
    assert json.load(f) == {'drive': 42_000_000_000, 'off': True}


def test_sigterm_is_a_system_stop(monkeypatch):
  """systemd's SIGTERM (a reboot) asks for the hurried ambient close, and the manager's SIGINT after it cannot cut
  that short; the manager's own stop stays SIGINT with its 5 s."""
  def fake_run(**_kwargs):
    os.kill(os.getpid(), signal.SIGTERM)
    time.sleep(2)   # the handler raises here
  monkeypatch.setattr(bridge, 'run', fake_run)
  monkeypatch.setattr(sys, 'argv', ['bridge'])
  term, interrupt = signal.getsignal(signal.SIGTERM), signal.getsignal(signal.SIGINT)
  bridge.SYSTEM_STOP.clear()
  try:
    with pytest.raises(SystemExit):
      bridge.main()
    assert bridge.SYSTEM_STOP.is_set()
    assert signal.getsignal(signal.SIGTERM) == signal.SIG_IGN and signal.getsignal(signal.SIGINT) == signal.SIG_IGN
  finally:
    signal.signal(signal.SIGTERM, term)
    signal.signal(signal.SIGINT, interrupt)
    bridge.SYSTEM_STOP.clear()
