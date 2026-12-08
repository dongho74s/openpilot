"""PhoneLink over a local socket pair standing in for the RFCOMM socket, with BlueZ's command output faked."""
import errno
import json
import os
from pathlib import Path
import socket
import subprocess
import threading
import time
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import phone_link
from openpilot.selfdrive.navdy.phone_hud import PhoneHud
from openpilot.selfdrive.navdy.phone_link import PhoneLink, PhoneTransport, configured_phone, paired_phone, service_channel
from openpilot.selfdrive.navdy.phone_protocol import FrameReader, parse_event

FIXTURE = json.loads((Path(__file__).parent / 'fixtures' / 'phone_bridge_frames.json').read_text())
FRAMES = {name: bytes.fromhex(value) for name, value in FIXTURE['phoneFrames'].items()}
PHONE = '02:00:5E:10:70:90'
NAVDY = '54:ED:A3:00:48:23'

SDP = f'''Browsing {PHONE} ...
Service Name: Headset Gateway
Service RecHandle: 0x10003
Service Class ID List:
  "Headset Audio Gateway" (0x1112)
Protocol Descriptor List:
  "L2CAP" (0x0100)
  "RFCOMM" (0x0003)
    Channel: 2

Service Name: Navdy
Service RecHandle: 0x10012
Service Class ID List:
  UUID 128: 1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e
Protocol Descriptor List:
  "L2CAP" (0x0100)
  "RFCOMM" (0x0003)
    Channel: 17
'''


def bluez(listing, infos, sdp=SDP):
  def run(args, **_kwargs):
    if args[:2] == ['bluetoothctl', 'devices']:
      return NS(stdout=listing)
    if args[:2] == ['bluetoothctl', 'info']:
      return NS(stdout=infos[args[2]])
    if args[0] == 'sdptool':
      if isinstance(sdp, Exception):
        raise sdp
      return NS(stdout=sdp)
    raise AssertionError(args)
  return run


def info(name, paired='yes', navdy_uuid=True):
  uuid = '\tUUID: Vendor specific           (1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e)\n' if navdy_uuid else ''
  return f'Device X\n\tName: {name}\n\tPaired: {paired}\n\tBonded: {paired}\n{uuid}\tUUID: Audio Source (0000110a-0000-1000-8000-00805f9b34fb)\n'


LISTING = f'Device {PHONE} Galaxy Z Fold7\nDevice {NAVDY} Navdy-4823\n'


def test_finds_the_one_paired_phone_with_the_navdy_service():
  infos = {PHONE: info('Galaxy Z Fold7'), NAVDY: info('Navdy-4823')}
  assert paired_phone(bluez(LISTING, infos)) == PHONE, 'the Navdy display itself never counts as the phone'
  assert paired_phone(bluez(LISTING, {**infos, PHONE: info('Galaxy Z Fold7', navdy_uuid=False)})) is None
  assert paired_phone(bluez(LISTING, {**infos, PHONE: info('Galaxy Z Fold7', paired='no')})) is None
  other = 'AA:BB:CC:DD:EE:FF'
  two = LISTING + f'Device {other} Old phone\n'
  assert paired_phone(bluez(two, {**infos, other: info('Old phone')})) is None, 'two candidates: ask for phone.json'


def test_service_channel_from_sdptool():
  assert service_channel(SDP) == 17
  with pytest.raises(ConnectionError, match='not advertised'):
    service_channel(SDP.replace('1992b7d7', '0000abcd'))
  with pytest.raises(ValueError, match='Ambiguous'):
    service_channel(SDP.replace('    Channel: 17', '    Channel: 17\n    Channel: 18'))


def test_configured_phone(tmp_path):
  path = tmp_path / 'phone.json'
  assert configured_phone(path) is None
  path.write_text(json.dumps({'peer': PHONE.lower()}))
  assert configured_phone(path) == PHONE
  path.write_text(json.dumps({'peer': 'phone'}))
  with pytest.raises(ValueError):
    configured_phone(path)


class PairSocket:
  """One end of a socket pair that accepts the RFCOMM calls PhoneLink makes."""
  def __init__(self, sock, state):
    self.sock, self.state = sock, state

  def setsockopt(self, level, option, value):
    self.state.security = (level, option, value)

  def getsockopt(self, level, option, size):
    return bytes([self.state.security_level, 0])

  def settimeout(self, value):
    self.sock.settimeout(value)

  def connect(self, address):
    self.state.address = address

  def setblocking(self, flag):
    self.sock.setblocking(flag)

  def fileno(self):
    return self.sock.fileno()

  def recv(self, size):
    return self.sock.recv(size)

  def send(self, data):
    return self.sock.send(data)

  def close(self):
    self.sock.close()


def wait_for(condition, timeout=3.0):
  deadline = time.monotonic() + timeout
  while time.monotonic() < deadline:
    if condition():
      return True
    time.sleep(0.01)
  return False


@pytest.fixture
def link_pair(tmp_path, monkeypatch):
  monkeypatch.setattr(phone_link, 'RETRY_DELAYS', (0.05, 0.05, 0.05, 0.05))
  state = NS(security=None, security_level=2, address=None, phones=[], logs=[])
  hud = PhoneHud()

  def factory(*args):
    assert args == (phone_link.AF_BLUETOOTH, socket.SOCK_STREAM, phone_link.BTPROTO_RFCOMM) == (31, 1, 3)
    comma, phone = socket.socketpair()
    state.phones.append(phone)
    return PairSocket(comma, state)

  infos = {PHONE: info('Galaxy Z Fold7'), NAVDY: info('Navdy-4823')}
  link = PhoneLink(hud, config=tmp_path / 'phone.json', command=bluez(LISTING, infos), socket_factory=factory,
                   log=lambda kind, **fields: state.logs.append((kind, fields)))
  yield link, hud, state
  link.close()
  for phone in state.phones:
    phone.close()


def test_link_feeds_the_hud_and_sends_challenges(link_pair):
  link, hud, state = link_pair
  link.start()
  assert wait_for(link.connected)
  assert state.address == (PHONE, 17)
  assert state.security == (phone_link.SOL_BLUETOOTH, phone_link.BT_SECURITY, bytes([phone_link.BT_SECURITY_MEDIUM, 0]))
  assert state.logs[0] == ('phone_link_connected', {'channel': 17})
  phone = state.phones[-1]
  stream = FRAMES['device_info'] + FRAMES['date_time'] + FRAMES['guidance'] + FRAMES['camera_fixed']
  for i in range(0, len(stream), 50):
    phone.sendall(stream[i:i + 50])
  assert wait_for(lambda: hud.ack({})['navigationFeedback'] is not None and hud.ack({})['cameraSpeedKph'] == 60)
  assert PhoneTransport(link).exchange({})['cameraDistance'] == '450 m'
  phone.settimeout(2)
  [body, *_] = FrameReader().feed(phone.recv(4096))
  challenge = parse_event(body).notification()
  assert challenge.source_id == 'WAYON_MODEL_NAVIGATION_CHALLENGE_V2'
  assert link.status()['frames'] == 4 and link.status()['state'] == 'connected'


def test_link_drops_on_a_broken_stream_and_comes_back(link_pair):
  link, hud, state = link_pair
  link.start()
  assert wait_for(link.connected)
  state.phones[-1].sendall(b'\x0c\x00\x00\x00\x00')   # not a Navdy frame
  assert wait_for(lambda: any(kind == 'phone_link_dropped' for kind, _ in state.logs))
  assert ('phone_link_dropped', {'reason': 'protocol_error'}) in state.logs
  with pytest.raises(ConnectionError, match='phone_link_down'):
    PhoneTransport(NS(connected=lambda: False)).exchange({})
  assert wait_for(lambda: len(state.phones) == 2 and link.connected()), 'it reconnects on its own'
  state.phones[-1].close()
  assert wait_for(lambda: ('phone_link_dropped', {'reason': 'phone_link_closed'}) in state.logs)


def test_link_refuses_an_unencrypted_socket(link_pair):
  link, hud, state = link_pair
  state.security_level = 1
  link.start()
  assert wait_for(lambda: link.status()['failures'] >= 1)
  assert not link.connected() and link.status()['reason'] == 'phone_link_not_encrypted'


def test_link_reports_a_missing_phone_without_its_address(tmp_path):
  calls = []
  link = PhoneLink(PhoneHud(), config=tmp_path / 'phone.json',
                   command=bluez('', {}, sdp=subprocess.TimeoutExpired('sdptool', 8)),
                   socket_factory=lambda *a: calls.append(a))
  with pytest.raises(ConnectionError, match='no_paired_phone'):
    link._connect()
  assert not calls
  assert phone_link._reason(subprocess.TimeoutExpired(['sdptool', 'browse', PHONE], 8)) == 'sdp_timeout'
  assert phone_link._reason(OSError(errno.EHOSTUNREACH, 'x')) == os.strerror(errno.EHOSTUNREACH)


def test_silent_phone_is_dropped(link_pair, monkeypatch):
  monkeypatch.setattr(phone_link, 'SILENCE_LIMIT', 0.3)
  link, hud, state = link_pair
  link.start()
  assert wait_for(lambda: ('phone_link_dropped', {'reason': 'phone_link_silent'}) in state.logs)


def test_close_stops_the_thread(link_pair):
  link, hud, state = link_pair
  link.start()
  assert wait_for(link.connected)
  thread = link.thread
  link.close()
  assert not thread.is_alive() and not link.connected() and link.status()['state'] == 'stopped'
  assert threading.active_count() >= 1
