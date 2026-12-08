"""AmbientDirect's BLE side against a fake BlueZ: the HUD's v154 delivery rules (one write at a time, FF to module
frames, reconnect on a negative reply or an unanswered OFF) and the name/address choice of the module."""
import json
import queue
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import ambient_direct
from openpilot.selfdrive.navdy.ambient_direct import (ADAPTER, DEVICE, GATT_CHAR, GATT_SERVICE, NOTIFY_UUID, SERVICES,
                                                      WRITE_UUID, AmbientDirect, answers, auto_brightness, response)
from openpilot.selfdrive.navdy.ambient_scene import ACK, OFF, ORANGE, START, brightness_packet, color_packet, packet

ADDRESS = '02:00:5E:10:00:AA'   # locally administered, not a real module
DEV = '/org/bluez/hci0/dev_02_00_5E_10_00_AA'
WRITE = DEV + '/service0010/char0011'
NOTIFY = DEV + '/service0010/char0013'
DRIVE = {'displayPower': 'onroad', 'onroad': True, 'gear': 'drive', 'doorOpen': False, 'vEgoKph': 40.0}
STATUS = packet(0x7c, [0x01, 0x00])   # a module status frame (2E 7C ...)


class FakeBus:
  """BlueZ with one Pocket Link module; `reply(packet)` gives the module's notifications for each write."""
  def __init__(self, world):
    self.world = world
    self.queue = None
    world.buses.append(self)

  def objects(self):
    objects = {'/org/bluez/hci0': {ADAPTER: {'Powered': self.world.powered}}}
    if self.world.visible:
      objects[DEV] = {DEVICE: {'Address': ADDRESS, 'Name': self.world.name, 'RSSI': -60}}
      objects[DEV + '/service0010'] = {GATT_SERVICE: {'UUID': SERVICES[0]}}
      objects[WRITE] = {GATT_CHAR: {'UUID': WRITE_UUID, 'Service': DEV + '/service0010', 'Flags': list(self.world.flags)}}
      objects[NOTIFY] = {GATT_CHAR: {'UUID': NOTIFY_UUID, 'Service': DEV + '/service0010', 'Flags': ['notify']}}
    return objects

  def call(self, path, interface, method, signature=None, body=(), timeout=None):
    self.world.calls.append(method)
    if method == 'StartDiscovery':
      self.world.visible = True
    elif method == 'Connect':
      self.world.connected = True
    elif method == 'Disconnect':
      self.world.connected = False
    elif method == 'WriteValue':
      value, options = body
      self.world.writes.append((bytes(value), options['type'][1]))
      for note in self.world.reply(bytes(value)):
        self.queue.put((NOTIFY, GATT_CHAR, {'Value': note}))
    return ()

  def get(self, path, interface, name):
    return {'Connected': self.world.connected, 'ServicesResolved': self.world.connected, 'Address': ADDRESS}[name]

  def subscribe(self, device):
    assert device == DEV
    self.queue = queue.Queue()
    return NS(queue=self.queue, close=lambda: None)

  @staticmethod
  def signal(message):
    return message

  def close(self):
    self.world.closed += 1


def world(**changes):
  values = {'powered': True, 'visible': True, 'name': 'Pocket Link CTH2-12',
            'flags': ('read', 'write-without-response', 'write'), 'connected': False, 'calls': [], 'writes': [],
            'buses': [], 'closed': 0, 'logs': [], 'reply': lambda value: [] if value == ACK else [ACK]}
  values.update(changes)
  return NS(**values)


def wait_for(condition, timeout=4.0):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if condition():
      return True
    time.sleep(0.01)
  return False


@pytest.fixture
def make(tmp_path, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (0.05,))
  monkeypatch.setattr(ambient_direct, 'OFF_REPLY_S', 0.2)
  made = []

  def build(w, **kwargs):
    direct = AmbientDirect(config=tmp_path / 'ambient.json', profile_path=tmp_path / 'profile.json',
                           bus_factory=lambda: FakeBus(w), log=lambda kind, **fields: w.logs.append((kind, fields)),
                           **kwargs)
    made.append(direct)
    return direct
  yield build
  for direct in made:
    direct.stop_event.set()


def written(w):
  return [value for value, _ in w.writes]


def test_reply_parsing_follows_the_hud():
  assert response(ACK) == ACK and response(STATUS) == STATUS and response(ACK + STATUS) == STATUS
  assert response(STATUS[:-1] + bytes([STATUS[-1] ^ 1])) is None, 'bad checksum'
  assert response(b'\x2e\x7c\x05\x00') is None, 'length does not match'
  assert answers(ACK, OFF) and answers(packet(0x8d, [0x00, 0x00]), OFF) and not answers(packet(0x8d, [0x01]), OFF)


def test_auto_brightness_from_the_car_then_the_sun():
  noon, midnight = 1_796_785_200, 1_796_752_800   # 2026-12-09 12:00 and 03:00 KST
  assert auto_brightness(True, noon) == 2 and auto_brightness(False, midnight) == 50
  assert auto_brightness(None, noon) == 50 and auto_brightness(None, midnight) == 2
  assert auto_brightness(None, 0) == 50, 'no clock: daylight'


def test_connects_lights_up_and_leaves_it_dark(make, tmp_path):
  w = world()
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.calls[:2] == ['Connect', 'StartNotify'] and all(kind == 'command' for _, kind in w.writes)
  assert json.loads((tmp_path / 'ambient.json').read_text()) == {'address': ADDRESS}, 'remembered once it answered'
  deadline = time.monotonic() + 3
  while time.monotonic() < deadline and brightness_packet(True, 50, 60) not in written(w):
    direct.update(DRIVE, dark=False, camera_limit=0)
    time.sleep(0.05)
  assert color_packet(ORANGE, ORANGE) in written(w) and brightness_packet(True, 50, 60) in written(w)
  assert direct.status()['state'] == 'connected' and direct.status()['scene']['zones'] == [50, 60]
  direct.close()
  assert written(w)[-1] == OFF and 'Disconnect' in w.calls and w.closed == len(w.buses)
  assert ('ambient_link_connected', {}) in w.logs and ('ambient_link_dropped', {'reason': 'stopped'}) in w.logs


def test_scans_for_an_unknown_module_and_writes_with_response_when_it_must(make):
  w = world(visible=False, flags=('read', 'write'))
  direct = make(w)
  direct.start()
  assert wait_for(lambda: written(w)[:2] == [START, OFF])
  assert w.calls[:3] == ['SetDiscoveryFilter', 'StartDiscovery', 'StopDiscovery']
  assert {kind for _, kind in w.writes} == {'request'}
  direct.close()


def test_answers_module_frames_and_reconnects_on_a_nack(make):
  nacked = []

  def reply(value):
    if value == START:
      return [ACK, STATUS]
    if value == OFF and not nacked:
      nacked.append(value)
      return [b'\xfc']
    return [] if value == ACK else [ACK]
  w = world(reply=reply)
  direct = make(w)
  direct.start()
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': 'ambient_nack'}) in w.logs)
  assert written(w)[:3] == [START, ACK, OFF], 'FF for the status frame before the next command'
  assert wait_for(lambda: written(w).count(START) == 2), 'a new connection starts over'
  direct.close()


def test_an_unanswered_off_is_a_reconnect(make):
  w = world(reply=lambda value: [] if value == OFF else [ACK])
  direct = make(w)
  direct.start()
  assert wait_for(lambda: ('ambient_link_dropped', {'reason': 'ambient_off_unanswered'}) in w.logs)
  assert direct.status()['unanswered'] >= 1
  direct.close()


def test_what_it_will_not_connect_to(make, tmp_path, monkeypatch):
  monkeypatch.setattr(ambient_direct, 'SCAN_S', 0.6)
  monkeypatch.setattr(ambient_direct, 'RETRY_S', (5.0,))   # keep the reason on screen
  off = world(powered=False)
  adapter_off = make(off)
  adapter_off.start()
  assert wait_for(lambda: adapter_off.status()['reason'] == 'ambient_adapter_off' and off.closed == 1)
  assert off.calls == [] and not off.writes, 'no scan with the radio off (and a fresh bus next time)'
  slave = world(name='RZ-Slave Pocket')
  direct = make(slave)
  direct.start()
  assert wait_for(lambda: direct.status()['reason'] == 'ambient_not_found', timeout=3)
  assert not slave.writes, 'a sub-module never answers for the main one'
  other = world()
  (tmp_path / 'ambient.json').write_text(json.dumps({'address': '02:00:5E:10:00:BB'}))
  remembered = make(other)
  remembered.start()
  assert wait_for(lambda: remembered.status()['reason'] == 'ambient_not_found', timeout=3)
  assert not other.writes, 'the remembered module only, not whichever one answers to the name'


def test_a_wayon_profile_survives_a_restart(make, tmp_path):
  w = world()
  direct = make(w)
  profile = {'enabled': True, 'driving': {'zone1': {'rgb': [0, 0, 255], 'brightness': 10, 'automaticBrightness': False},
                                          'zone2': {'rgb': [0, 255, 0], 'brightness': 30}}}
  direct.update({**DRIVE, 'ambientOverride': {'mode': 'profile', 'profile': profile}}, dark=None, camera_limit=0)
  assert json.loads((tmp_path / 'profile.json').read_text()) == profile
  assert make(world()).scene.profile == profile


def test_close_without_a_module_returns_quickly(make):
  w = world(visible=False)
  direct = make(w)
  direct.start()
  time.sleep(0.1)
  started = time.monotonic()
  direct.close()
  assert time.monotonic() - started < 1.5 and not w.writes
  assert direct.thread is None and direct.status()['state'] == 'stopped' and 'StopDiscovery' in w.calls
