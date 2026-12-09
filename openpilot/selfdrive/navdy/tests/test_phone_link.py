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
from openpilot.selfdrive.navdy.phone_link import PhoneLink, PhoneTransport, configured_phone, phone_candidates, service_channel
from openpilot.selfdrive.navdy.phone_protocol import (EXTENSION_NOTIFICATION, TYPE_NOTIFICATION, FrameReader, encode_event,
                                                       parse_event)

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


def bluez(listing, infos, sdp=SDP, calls=None):
  def run(args, **_kwargs):
    if calls is not None:
      calls.append(args[:3])
    if args[:2] == ['bluetoothctl', 'devices']:
      return NS(stdout=listing)
    if args[:2] == ['bluetoothctl', 'info']:
      return NS(stdout=infos.get(args[2], ''))
    if args[0] == 'sdptool':
      answer = sdp.get(args[2], SDP.replace('1992b7d7', '0000abcd')) if isinstance(sdp, dict) else sdp
      if isinstance(answer, Exception):
        raise answer
      return NS(stdout=answer)
    raise AssertionError(args)
  return run


def info(name, paired='yes', navdy_uuid=True, icon='phone', bonded=None):
  uuid = '\tUUID: Vendor specific           (1992b7d7-c9b9-4f4f-aa7f-9fe33d95851e)\n' if navdy_uuid else ''
  bonded = paired if bonded is None else bonded
  audio = '\tUUID: Audio Source (0000110a-0000-1000-8000-00805f9b34fb)\n'
  return f'Device X\n\tName: {name}\n\tIcon: {icon}\n\tPaired: {paired}\n\tBonded: {bonded}\n{uuid}{audio}'


LISTING = f'Device {PHONE} Galaxy Z Fold7\nDevice {NAVDY} Navdy-4823\n'


def test_phone_candidates_from_bluez():
  infos = {PHONE: info('Galaxy Z Fold7'), NAVDY: info('Navdy-4823', icon='')}
  assert phone_candidates(bluez(LISTING, infos)) == ([PHONE], []), 'the Navdy display itself never counts'
  # BlueZ has not seen the bridge's service yet: still a bonded phone worth a fresh SDP query.
  assert phone_candidates(bluez(LISTING, {**infos, PHONE: info('Galaxy Z Fold7', navdy_uuid=False)})) == ([], [PHONE])
  assert phone_candidates(bluez(LISTING, {**infos, PHONE: info('Galaxy Z Fold7', paired='no')})) == ([], [])
  assert phone_candidates(bluez(LISTING, {**infos, PHONE: info('Galaxy Z Fold7', bonded='no')})) == ([], []), \
    'paired without a stored key is not a bond'
  speaker = info('Speaker', navdy_uuid=False, icon='audio-card')
  listing = LISTING + 'Device AA:BB:CC:DD:EE:01 Speaker\n'
  assert phone_candidates(bluez(listing, {**infos, 'AA:BB:CC:DD:EE:01': speaker})) == ([PHONE], [])
  # No Icon from BlueZ: the Class of Device still says phone (major class 2), as Carrot Web reads it too.
  no_icon = info('Galaxy Z Fold7', navdy_uuid=False, icon='').replace('\tIcon: \n', '\tClass: 0x005a020c (5898764)\n')
  assert phone_candidates(bluez(LISTING, {**infos, PHONE: no_icon})) == ([], [PHONE])
  keyboard = info('Keyboard', navdy_uuid=False, icon='').replace('\tIcon: \n', '\tClass: 0x00002540 (9536)\n')
  assert phone_candidates(bluez(LISTING, {**infos, PHONE: keyboard})) == ([], [])


def test_finds_the_phone_by_sdp_when_bluez_has_no_service_record(tmp_path):
  other = 'AA:BB:CC:DD:EE:FF'
  infos = {PHONE: info('Galaxy Z Fold7', navdy_uuid=False), other: info('Old phone', navdy_uuid=False),
           NAVDY: info('Navdy-4823', icon='')}
  listing = LISTING + f'Device {other} Old phone\n'
  calls = []
  sdp = {PHONE: SDP, other: subprocess.TimeoutExpired('sdptool', 8)}
  link = PhoneLink(PhoneHud(), config=tmp_path / 'phone.json', command=bluez(listing, infos, sdp=sdp, calls=calls))
  assert link._find() == (PHONE, 17)
  assert ['sdptool', 'browse', PHONE] in calls and ['sdptool', 'browse', other] in calls
  both = PhoneLink(PhoneHud(), config=tmp_path / 'phone.json', command=bluez(listing, infos, sdp={PHONE: SDP, other: SDP}))
  with pytest.raises(ConnectionError, match='ambiguous_phone'):
    both._find()
  two = {**infos, PHONE: info('Galaxy Z Fold7'), other: info('Old phone')}
  with pytest.raises(ConnectionError, match='ambiguous_phone'):
    PhoneLink(PhoneHud(), config=tmp_path / 'phone.json', command=bluez(listing, two))._find()
  with pytest.raises(subprocess.TimeoutExpired):
    PhoneLink(PhoneHud(), config=tmp_path / 'phone.json',
              command=bluez(listing, infos, sdp={PHONE: subprocess.TimeoutExpired('sdptool', 8),
                                                 other: subprocess.TimeoutExpired('sdptool', 8)}))._find()


def test_a_stale_cached_service_does_not_hide_the_phone_that_serves_it(tmp_path):
  other = 'AA:BB:CC:DD:EE:FF'
  infos = {PHONE: info('Galaxy Z Fold7', navdy_uuid=False), other: info('Old phone'), NAVDY: info('Navdy-4823', icon='')}
  listing = LISTING + f'Device {other} Old phone\n'
  calls = []
  sdp = {PHONE: SDP, other: SDP.replace('1992b7d7', '0000abcd')}   # the old phone listed the UUID once, not now
  link = PhoneLink(PhoneHud(), config=tmp_path / 'phone.json', command=bluez(listing, infos, sdp=sdp, calls=calls))
  assert link._find() == (PHONE, 17)
  assert [c for c in calls if c[0] == 'sdptool'] == [['sdptool', 'browse', other], ['sdptool', 'browse', PHONE]], \
    'the cached one is asked first, then the others'


def test_no_rfcomm_attempt_once_closed_during_the_service_query(tmp_path):
  release, asked = threading.Event(), threading.Event()
  sockets = []
  plain = bluez(LISTING, {PHONE: info('Galaxy Z Fold7'), NAVDY: info('Navdy-4823', icon='')})

  def command(args, **kwargs):
    if args[0] == 'sdptool':
      asked.set()
      release.wait(3)
    return plain(args, **kwargs)
  link = PhoneLink(PhoneHud(), config=tmp_path / 'phone.json', command=command,
                   socket_factory=lambda *a: sockets.append(a))
  link.start()
  assert asked.wait(3)
  thread = link.thread
  link.stop_event.set()   # what close() does first; its join would time out while the query is held
  link._drop('stopped')
  release.set()
  thread.join(3)
  assert not thread.is_alive() and not sockets and link.status()['state'] == 'stopped'


def test_a_configured_address_must_already_be_bonded(tmp_path):
  config = tmp_path / 'phone.json'
  config.write_text(json.dumps({'peer': PHONE}))
  calls = []
  sockets = []
  link = PhoneLink(PhoneHud(), config=config, socket_factory=lambda *a: sockets.append(a),
                   command=bluez(LISTING, {PHONE: info('Galaxy Z Fold7', paired='no')}, calls=calls))
  with pytest.raises(ConnectionError, match='phone_not_paired'):
    link._connect()
  assert calls == [['bluetoothctl', 'info', PHONE]] and not sockets, 'no service query and no socket for an unbonded address'
  link.command = bluez(LISTING, {PHONE: info('Galaxy Z Fold7', navdy_uuid=False)})
  assert link._find() == (PHONE, 17)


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
  for reason in ('phone_not_paired', 'ambiguous_phone', 'stopped'):
    assert phone_link._reason(ConnectionError(reason)) == reason


def test_a_connect_that_finishes_after_close_leaves_nothing_open(tmp_path):
  """close() returns while the connect is still in flight (its join gives up); the late socket is closed, not kept."""
  release = threading.Event()
  state = NS(security=None, security_level=2, address=None, phones=[], closed=[])

  class SlowSocket(PairSocket):
    def connect(self, address):
      release.wait(3)
      super().connect(address)

    def close(self):
      state.closed.append(True)
      super().close()

  def factory(*_args):
    comma, phone = socket.socketpair()
    state.phones.append(phone)
    return SlowSocket(comma, state)

  hud = PhoneHud()
  link = PhoneLink(hud, config=tmp_path / 'phone.json', socket_factory=factory,
                   command=bluez(LISTING, {PHONE: info('Galaxy Z Fold7'), NAVDY: info('Navdy-4823', icon='')}))
  link.start()
  assert wait_for(lambda: link.status()['state'] == 'connecting')
  thread = link.thread
  link.stop_event.set()   # what close() does first; its join would time out while the connect is held
  link._drop('stopped')
  release.set()
  thread.join(3)
  assert not thread.is_alive()
  assert state.closed and not link.connected() and not hud.connected and link.status()['state'] == 'stopped'
  for phone in state.phones:
    phone.close()


def test_no_ack_once_the_link_dropped(link_pair):
  link, hud, state = link_pair
  link.start()
  assert wait_for(link.connected)
  transport = PhoneTransport(link)
  assert transport.exchange({})['cameraSpeedKph'] == 0
  link._drop('phone_link_closed')
  with pytest.raises(ConnectionError, match='phone_link_down'):
    hud.ack({})   # what an exchange that looked just before the drop would reach


def test_a_damaged_notification_body_keeps_the_link(link_pair):
  link, hud, state = link_pair
  link.start()
  assert wait_for(link.connected)
  # A well-framed event whose NotificationEvent (extension 126) has a text field that runs past its end.
  frame = encode_event(TYPE_NOTIFICATION, EXTENSION_NOTIFICATION, bytes([0x2a, 0x10]) + b'short')
  state.phones[-1].sendall(frame + FRAMES['camera_fixed'])
  assert wait_for(lambda: hud.ack({})['cameraSpeedKph'] == 60), 'the next frame still arrives'
  assert not any(kind == 'phone_link_dropped' for kind, _ in state.logs)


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
