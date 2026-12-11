import asyncio
import importlib.util
from pathlib import Path
import time

from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.bluetooth.model import DEFAULT_MAPPING, atomic_json, config, read_json

MAC = '66:C0:0C:7B:6E:71'


def test_stationary_origin_mapping_and_no_http_command_endpoint(tmp_path, monkeypatch):
  spec = importlib.util.spec_from_file_location('bluetooth_feature_test', Path(__file__).parents[2] / 'server/features/bluetooth.py')
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  monkeypatch.setattr(feature, 'RUNTIME', tmp_path)
  monkeypatch.setattr(feature, 'CONFIG_PATH', tmp_path / 'config.json')
  monkeypatch.setattr(feature, 'config', lambda: config(tmp_path / 'config.json'))
  second = '00:11:22:33:44:55'

  class Client:
    async def snapshot(self):
      return {'devices': [{'address': MAC, 'paired': True}, {'address': second, 'paired': True}]}

    async def close(self):
      pass

  monkeypatch.setattr(feature, 'Bluez', Client)
  async def enabled():
    return True
  monkeypatch.setattr(feature, 'radio_enabled', enabled)

  async def run():
    app = web.Application()
    feature.register(app)
    async with TestClient(TestServer(app)) as client:
      result = await client.get('/api/bluetooth')
      assert result.status == 200
      assert (await result.json())['radioEnabled']
      payload = {'devices': {MAC: {'profile': 'yiser-j6', 'enabled': True, 'mapping': DEFAULT_MAPPING}}}
      assert (await client.post('/api/bluetooth/config', json=payload)).status == 409
      atomic_json(tmp_path / 'status.json', {'time': time.monotonic(), 'stationary': True})
      assert (await client.post('/api/bluetooth/config', json=payload, headers={'Origin': 'https://evil.example'})).status == 403
      assert (await client.post('/api/bluetooth/config', data='{}')).status == 415
      assert (await client.post('/api/bluetooth/config', json=payload)).status == 200
      second_device = {'profile': 'generic', 'enabled': False, 'mapping': {'key:115@double': 'carrotCruise'}}
      assert (await client.post('/api/bluetooth/device-config', json={'address': second, 'device': second_device})).status == 200
      assert feature.config()['devices'][MAC]['mapping'] == DEFAULT_MAPPING
      assert feature.config()['devices'][second]['mapping'] == second_device['mapping']
      # Saving one device cannot replace the other device's mapping.
      payload['devices'][MAC]['mapping'] = {'1@long': 'carrotCruise'}
      assert (await client.post('/api/bluetooth/device-config', json={'address': MAC, 'device': payload['devices'][MAC]})).status == 200
      assert feature.config()['devices'][second]['mapping'] == second_device['mapping']
      atomic_json(tmp_path / 'cruise.json', {'events': [{'address': MAC}, {'address': second}]})
      assert (await client.post('/api/bluetooth/learn', json={'address': MAC, 'enabled': True})).status == 200
      assert read_json(tmp_path / 'cruise.json')['events'] == [{'address': MAC}, {'address': second}]
      assert MAC in read_json(tmp_path / 'cancelled.json')
      assert (await client.post('/api/bluetooth/fire', json={'action': 'accelCruise'})).status == 404
      payload['devices'][MAC]['mapping'] = {'up': 'unrestrictedCommand'}
      assert (await client.post('/api/bluetooth/config', json=payload)).status == 400
      atomic_json(tmp_path / 'status.json', {'time': time.monotonic() - 3, 'stationary': True})
      assert (await client.post('/api/bluetooth/config', json=payload)).status == 409
  asyncio.run(run())

def test_auto_reconnect_connects_paired_disconnected_device(tmp_path, monkeypatch):
  spec = importlib.util.spec_from_file_location('bluetooth_feature_reconnect_test', Path(__file__).parents[2] / 'server/features/bluetooth.py')
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  monkeypatch.setattr(feature, 'RUNTIME', tmp_path)
  monkeypatch.setattr(feature, 'CONFIG_PATH', tmp_path / 'config.json')
  monkeypatch.setattr(feature, 'config', lambda: config(tmp_path / 'config.json'))

  class Client:
    def __init__(self):
      self.actions = []
      self.devices = [{'address': MAC, 'paired': True, 'connected': False}]
      self.adapters = [{'powered': True}]

    async def snapshot(self):
      return {'devices': list(self.devices), 'adapters': list(self.adapters)}

    async def device_action(self, mac, operation):
      self.actions.append((mac, operation))

    async def close(self):
      pass

  def run_loop(client, seconds=0.12):
    async def run():
      task = asyncio.create_task(feature.auto_reconnect({feature.CLIENT: client}, interval_s=0.02))
      await asyncio.sleep(seconds)
      task.cancel()
      await asyncio.gather(task, return_exceptions=True)
    asyncio.run(run())

  client = Client()
  atomic_json(tmp_path / 'config.json', {'devices': {MAC: {'profile': 'yiser-j6', 'enabled': True, 'mapping': DEFAULT_MAPPING}}})
  run_loop(client)
  assert (MAC, 'connect') in client.actions

  # Already connected: no reconnect attempt.
  client.actions.clear()
  client.devices = [{'address': MAC, 'paired': True, 'connected': True}]
  run_loop(client)
  assert client.actions == []

  # Disabled in config: no reconnect attempt.
  client.actions.clear()
  client.devices = [{'address': MAC, 'paired': True, 'connected': False}]
  atomic_json(tmp_path / 'config.json', {'devices': {MAC: {'profile': 'yiser-j6', 'enabled': False, 'mapping': DEFAULT_MAPPING}}})
  run_loop(client)
  assert client.actions == []

  # Manually disconnected moments ago: suppressed for a while.
  client.actions.clear()
  atomic_json(tmp_path / 'config.json', {'devices': {MAC: {'profile': 'yiser-j6', 'enabled': True, 'mapping': DEFAULT_MAPPING}}})
  atomic_json(tmp_path / 'cancelled.json', {MAC: time.monotonic()})
  run_loop(client)
  assert client.actions == []

  # Adapter not powered: no reconnect attempt.
  client.actions.clear()
  (tmp_path / 'cancelled.json').unlink(missing_ok=True)
  client.adapters = [{'powered': False}]
  run_loop(client)
  assert client.actions == []

def test_the_find_me_window_needs_a_boolean_and_status_names_the_phone_link(tmp_path, monkeypatch):
  spec = importlib.util.spec_from_file_location('bluetooth_feature_visible', Path(__file__).parents[2] / 'server/features/bluetooth.py')
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  monkeypatch.setattr(feature, 'RUNTIME', tmp_path)
  monkeypatch.setattr(feature, 'NAVDY_STATUS', tmp_path / 'navdy-status.json')
  link = {'state': 'connected', 'reason': '', 'connected': True, 'peer': '02:00:00:00:00:01', 'frames': 9}
  atomic_json(tmp_path / 'navdy-status.json', {'updatedAt': time.monotonic(), 'phoneLink': link})
  calls = []

  class Client:
    async def snapshot(self):
      return {'devices': [], 'adapters': [], 'visible': 0}

    async def set_visible(self, enabled):
      calls.append(enabled)

    async def close(self):
      pass

  monkeypatch.setattr(feature, 'Bluez', Client)
  async def enabled():
    return True
  monkeypatch.setattr(feature, 'radio_enabled', enabled)

  async def run():
    app = web.Application()
    feature.register(app)
    async with TestClient(TestServer(app)) as client:
      body = await (await client.get('/api/bluetooth')).json()
      assert body['navdy']['phoneLink'] == {'state': 'connected', 'reason': '', 'connected': True, 'peer': '02:00:00:00:00:01'}
      atomic_json(tmp_path / 'navdy-status.json', {'updatedAt': time.monotonic() - 60, 'phoneLink': link})
      body = await (await client.get('/api/bluetooth')).json()
      assert body['navdy']['phoneLink'] is None, 'a file left by a stopped bridge says nothing about the link now'
      assert (await client.post('/api/bluetooth/visible', json={'enabled': True})).status == 409, 'stationary only'
      assert (await client.post('/api/bluetooth/visible', json={'enabled': False})).status == 200, 'closing is always allowed'
      atomic_json(tmp_path / 'status.json', {'time': time.monotonic(), 'stationary': True})
      assert (await client.post('/api/bluetooth/visible', json={'enabled': 'yes'})).status == 400
      assert (await client.post('/api/bluetooth/visible', json={'enabled': True})).status == 200
      assert (await client.post('/api/bluetooth/visible', json={'enabled': False})).status == 200
      assert calls == [False, True, False]
  asyncio.run(run())


def test_the_phone_is_for_navigation_when_the_input_is_bluetooth(tmp_path, monkeypatch):
  """2026-12-11: phone direct is the Bluetooth navigation input (CarrotNaviSource 2); an old Navdy connection mode 3
  the bridge has not moved yet still counts."""
  from openpilot.selfdrive.navdy import policy
  spec = importlib.util.spec_from_file_location('bluetooth_feature_input', Path(__file__).parents[2] / 'server/features/bluetooth.py')
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  monkeypatch.setattr(feature, 'NAVDY_STATUS', tmp_path / 'navdy-status.json')
  monkeypatch.setattr(policy, 'read_started_source', lambda path=None: None)   # not the running carrot_serv's file
  for mode, source, expected in ((0, 2, True), (2, 2, True), (3, 1, True), (3, 0, True), (0, 1, False), (2, 0, False)):
    monkeypatch.setattr(policy, 'read_transport_mode', lambda params=None, mode=mode: mode)
    monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None, source=source: source)
    assert feature.navdy()['phoneDirect'] is expected, (mode, source)
  def broken(params=None):
    raise ValueError('NavdyConnectionMode must be 0, 1, 2 or 3')
  monkeypatch.setattr(policy, 'read_transport_mode', broken)
  assert feature.navdy()['phoneDirect'] is None and feature.navdy()['mode'] is None
  monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None: 2)
  assert feature.navdy()['phoneDirect'] is True, 'a damaged HUD mode does not touch the Bluetooth input'
  # Network saved while carrot_serv still reads the phone: the bridge's kept link, as it links
  monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None: 0)
  monkeypatch.setattr(policy, 'read_started_source', lambda path=None: 2)
  monkeypatch.setattr(policy, 'KEPT_LINK_PATH', tmp_path / 'kept')
  (tmp_path / 'kept').write_text('phone_direct')
  assert feature.navdy()['phoneDirect'] is True
  import builtins
  real_import = builtins.__import__
  def no_policy(name, *args, **kwargs):
    if name.startswith('openpilot.selfdrive.navdy'):
      raise ImportError(name)
    return real_import(name, *args, **kwargs)
  monkeypatch.setattr(builtins, '__import__', no_policy)
  assert feature.navdy() == {'mode': None, 'phoneDirect': None, 'restartPending': False, 'phoneLink': None}



def test_a_phone_linked_before_the_restart_is_told_as_waiting_for_it(tmp_path, monkeypatch):
  """Codex review 2026-12-11: Bluetooth saved after starting on network linked the phone and showed "linked" while
  carrot_serv kept network guidance until the restart."""
  from openpilot.selfdrive.navdy import policy
  spec = importlib.util.spec_from_file_location('bluetooth_feature_pending', Path(__file__).parents[2] / 'server/features/bluetooth.py')
  feature = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(feature)
  monkeypatch.setattr(feature, 'NAVDY_STATUS', tmp_path / 'navdy-status.json')
  monkeypatch.setattr(policy, 'read_transport_mode', lambda params=None: 0)
  monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None: 2)
  for started, pending in ((0, True), (2, False), (1, False), (None, False)):
    monkeypatch.setattr(policy, 'read_started_source', lambda path=None, started=started: started)
    assert feature.navdy()['restartPending'] is pending, started
  monkeypatch.setattr(policy, 'read_navigation_source', lambda params=None: 1)
  monkeypatch.setattr(policy, 'read_started_source', lambda path=None: 0)
  assert feature.navdy()['restartPending'] is False, 'not the phone: nothing to wait for'
