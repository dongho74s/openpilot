"""b1_remote: 앱 명령이 언제 차에 가고 언제 안 가는지, 결과를 어떻게 말하는지, 차 상태를 어떻게 읽는지."""
import asyncio
import base64
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_remote as b1
from openpilot.selfdrive.carrot.b1_remote import CarState, Dongle, NotSent, Remote, Unknown

# 2026-12-22 이 차의 저속 CAN에서 그대로 옮긴 값
REAL = {0x3D4000: '24243e3d433d', 0x800000: '004d00006b97', 0x248000: '000064a6a6e100', 0x728000: '08', 0x448000: '00003600',
        0x64A000: '0000', 0x6AA000: '00', 0x6C0000: '003fa5d600', 0x414000: '0000fb07', 0x2D0000: '01660291930000ff', 0x242000: '00',
        0x630000: '80', 0x2F6000: '00', 0x2F8000: '00', 0x2FA000: '00', 0x390000: '00'}


def frame(ident, data, ms=0):
  return NS(address=0x0C000040 | ident, data=bytes.fromhex(data), extended=True, remote=False, seq=0, board_ms=ms)


def car(**change):
  c = CarState()
  c.take([frame(i, d) for i, d in REAL.items()] + [frame(int(i, 16), d) for i, d in change.items()], False, 1000, None)
  return c


def test_a_car_of_another_kind_tells_its_fuel_in_percent_only(tmp_path):
  """탱크 크기를 모르는 차의 연료를 트래버스 탱크로 셈하지 않는다."""
  c, params = car(), tmp_path / 'CarParamsPersistent'
  assert b1.tank_liters(params) is None                                                  # 아직 차를 만난 적이 없다
  params.write_bytes(b'\0\0CHEVROLET_MALIBU\0')
  c.tank = b1.tank_liters(params)
  d = c.data(asleep=False)
  assert d['fuel'] == '30.2%' and d['details']['fuel'] == {'levelPercent': 30.2, 'rangeKm': 216}
  params.write_bytes(b'\0\0CHEVROLET_TRAVERSE\0')
  assert b1.tank_liters(params) == 82.1


def test_status_uses_the_tank_of_the_car_the_comma_knows(tmp_path, monkeypatch):
  params = tmp_path / 'CarParamsPersistent'
  monkeypatch.setattr(b1, 'CAR_PARAMS', params)
  for name, want in ((b'CHEVROLET_TRAVERSE', '24.8'), (b'CHEVROLET_EQUINOX', '30.2%')):
    params.write_bytes(name)
    r = make(tmp_path)
    asyncio.run(r.upload(force=True))
    assert [b['data']['fuel'] for p, b in r.cloud.posts if p == 'status'] == [want]


def test_status_of_this_car():
  c = car()
  c.tank = 82.1
  d = c.data(asleep=False)
  assert (d['battery'], d['fuel'], d['mileage'], d['oil']) == ('13.0', '24.8', '65,175', '58') and d['source'] == 'carrot-b1'
  x = d['details']
  assert x['tires'] == {'frontLeftKpa': 248, 'frontRightKpa': 268, 'rearLeftKpa': 244, 'rearRightKpa': 244}
  assert x['fuel'] == {'levelPercent': 30.2, 'levelLiters': 24.8, 'capacityLiters': 82.1, 'rangeKm': 216}
  assert x['closures']['doors'] == {'raw': 1, 'active': True, 'label': '잠금 해제'} and not x['closures']['hood']['active']
  assert x['vehicleState'] == {'engineRunning': False, 'power': 'off'} and x['remoteStart'] == {'active': False}
  assert 'sunroof' not in x['closures'] and 'diagnostics' not in x      # 읽은 적 없으면 말하지 않는다


def test_status_changes():
  assert car(**{'0x414000': '00010000'}).data(True)['details']['closures']['doors'] == {'raw': 0, 'active': False, 'label': '잠김'}
  assert car(**{'0x414000': '0000c000'}).data(True)['details']['closures']['doors']['raw'] == 2
  d = car(**{'0x64a000': '0100', '0x728000': '01', '0x6aa000': '01', '0x2f8000': '01'}).data(True)['details']['closures']
  assert [k for k, v in d.items() if v['active'] and k != 'doors'] == ['hood', 'trunk', 'doorRearLeft', 'windowFrontLeft']
  c = car()
  c.dongle.update(sunroof=2, faults=[])
  d = c.data(True)['details']
  assert d['closures']['sunroof'] == {'active': True} and d['diagnostics'] == {'reportedCount': 0, 'failedCount': 0, 'records': []}
  assert CarState().data(True) == {'source': 'carrot-b1', 'asleep': True, 'details': {'schemaVersion': 'carrot-b1-v1'}}


def test_blank_values_while_waking_are_ignored():
  c = car(**{'0x3d4000': '000000000000', '0x6c0000': '000000000000', '0x448000': '00000000', '0x248000': '00000000000000', '0x630000': '01'})
  assert c.data(False)['mileage'] == '65,175' and c.flag('doorFrontLeft') is False and c.value('volts') == pytest.approx(13)
  assert car(**{'0x448000': '00020000'}).data(False).get('range') is None       # 무효 표시


def test_battery_sensor_values_from_the_high_speed_bus():
  c = car()
  h = lambda **x: c.hear({int(k[1:], 16): bytes.fromhex(v) for k, v in x.items()}, 2000)  # noqa: E731
  assert c.data(True)['details']['battery12v'] == {'voltageV': 13.0} and 'battery_level' not in c.data(True)
  h(x4ED='a02526105fff48', x4EF='00fdfeb9')                                       # 12/22 20:37 이 차의 값
  assert c.data(True)['details']['battery12v'] == {'voltageV': 13.0, 'chargePercent': 95, 'healthPercent': 100, 'temperatureC': 32}
  assert c.data(True)['battery_level'] == '95' and c.observed() == 1000           # 차 상태를 받은 때는 저속 CAN으로만 말한다
  h(x4EF='00e7beb3')                                                              # 9/11 값. 그때 멀티팩은 75%라고 했다
  assert c.data(True)['details']['battery12v']['healthPercent'] == 75
  for bad in ('00000000000000', 'ffffffffffffff', 'a02526', 'a0252610ffff00'):
    h(x4ED=bad)
  h(x4EF='00000000')
  assert c.data(True)['details']['battery12v']['chargePercent'] == 95 and c.value('batteryTemp') == 32 and c.value('health') > 70


def test_outside_and_cabin_temperature():
  assert 'climate' not in car().data(True)['details']
  c = car(**{'0x424000': '045c7f', '0x440000': '10000000898645'})                  # 12/22 20:37 시동이 켜져 있을 때
  same = {'outsideC': 6.0, 'cabinC': 27.0, 'ceilingC': 27.0, 'cabinAt': 1000_000}
  assert c.data(True)['details']['climate'] == same
  c.take([frame(0x440000, '00000000000000'), frame(0x424000, '000000')], False, 2000, None)
  assert c.data(True)['details']['climate'] == same                                # 빈 값은 버린다
  c.take([frame(0x440000, '10000000504a2d'), frame(0x424000, '043c3c')], False, 2000, None)
  assert c.data(True)['details']['climate'] == {'outsideC': -10.0, 'cabinC': -3.0, 'ceilingC': -3.0, 'cabinAt': 2000_000}
  assert car(**{'0x424000': '055c7f'}).data(True)['details'].get('climate') is None  # 무효 표시


def test_only_packets_with_battery_signals_are_opened():
  opened = []

  def parse(raw):
    opened.append(raw)
    return NS(can=[NS(src=1, address=0x4ED, dat=b'x'), NS(src=0, address=0x4ED, dat=b'y'), NS(src=0, address=0x130, dat=b'z')])
  packets = [b'..' + (0x130).to_bytes(4, 'little') + b'..', b'..' + (0x4ED).to_bytes(4, 'little') + b'..']
  assert b1.HighSpeed.pick(packets, parse) == {0x4ED: b'y'} and opened == packets[1:]
  assert b1.HighSpeed.pick([], parse) == {}
  assert len(b1.HighSpeed.pick([(0x12A).to_bytes(4, 'little')], lambda raw: NS(can=[NS(src=0, address=0x12A, dat=b'12345678')]))) == 1


def test_remembered_values_keep_their_time(tmp_path):
  c = CarState(tmp_path / 'car.json')
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, None)
  assert not c.seen                                                               # 보드 시각을 모르면 받지 않는다
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, 100)
  assert c.observed() == 950
  c.take([frame(0x414000, '0000fb07')], False, 990, None)
  c.take([frame(0x414000, '00010000', ms=50_000)], True, 1000, 100)
  assert c.value('lock') == 1                                                     # 더 옛 값이 새 값을 덮지 않는다
  c.seen[0x414000], c.dongle['sunroof'] = (990.0449, c.seen[0x414000][1]), 0
  c.save()
  again = CarState(tmp_path / 'car.json')
  assert again.seen == c.seen and again.dongle == {'sunroof': 0}
  (tmp_path / 'car.json').write_text('{"seen": [')
  assert not CarState(tmp_path / 'car.json').seen


def test_lock_state_from_the_other_bus_when_newer(tmp_path):
  p = tmp_path / 'lock.json'
  c = car()
  for text in ('', '[]', '{"locked": 1, "observedAt": "2026-12-22T13:01:56.325Z"}', '{"locked": true, "observedAt": "x"}', '{"locked": true, "observedAt": "1970-01-01T00:16:41Z"}'):
    p.write_text(text)
    c.note_lock(p)
    assert c.value('lock') == 1
  p.write_text('{"locked":true,"observedAt":"2026-12-22T13:01:56.325Z","bus":0,"address":304,"byteIndex":0,"mask":6,"doorOpen":false}')
  c.note_lock(p)
  assert c.data(True)['details']['closures']['doors']['raw'] == 0 and c.data(True)['last_update'] == '2026-12-22 22:01:56'
  p.write_text('{"locked":false,"observedAt":"2026-12-22T14:01:56Z"}')
  c.note_lock(p)
  assert c.data(True)['details']['closures']['doors']['raw'] == 1
  c.note_lock(tmp_path / 'none')


# ── 동글 ──
class Port:
  """ELM327 흉내. says: 요청 → 답(없으면 OK). None이면 답하지 않는다."""
  def __init__(self, **says):
    self.says, self.sent, self.out = {'ATZ': 'ELM327 v1.5', '2290E01': '6290E000', '20': '60', '3E': '7E', **says}, [], b''

  def settimeout(self, t):
    pass

  def sendall(self, data):
    c = data.decode().strip()
    self.sent.append(c)
    says = self.says.get(c, 'OK')
    says = says.pop(0) if isinstance(says, list) else says
    if says is not None:
      self.out += says.encode() + b'\r\r>'

  def recv(self, n):
    if not self.out:
      raise TimeoutError
    out, self.out = self.out, b''
    return out

  def close(self):
    self.sent.append('close')


class Wall:
  t = 0.

  def __call__(self):
    self.t += .01
    return self.t

  def sleep(self, s):
    self.t += s


def dongle(**says):
  w = Wall()
  p = Port(**says)
  return Dongle(p, w.sleep, w), p


def test_window_is_held_then_released():
  d, p = dongle(AE3B0F02020202='7FAE78\rEE3B')
  assert d.move('WINDOW_CLOSE') == 0
  after = p.sent[len(Dongle.SETUP):]
  assert after[:4] == ['2290E01', '20', 'ATSTFF', 'AE3B0F02020202'] and after[-2:] == ['20', '2290E01']
  assert after.count('AE3B0F02020202') == 1 and 2 <= after.count('3E') <= 5


def test_dongle_says_what_it_knows():
  d, p = dongle(AE4C8888000000='7FAE22')
  with pytest.raises(NotSent, match='거절'):
    d.move('SUNROOF_OPEN')
  d, p = dongle(AE4C8888000000=None)
  with pytest.raises(Unknown):
    d.move('SUNROOF_OPEN')
  assert p.sent.count('AE4C8888000000') == 1                                       # 다시 보내지 않는다
  d, p = dongle(AE4C8888000000='NO DATA')
  with pytest.raises(Unknown):
    d.move('SUNROOF_OPEN')
  d, p = dongle(**{'2290E01': 'CAN ERROR'})
  with pytest.raises(NotSent, match='답하지 않아'):
    d.move('PANIC')
  assert 'AE10FFFFFFFFFF' not in p.sent
  d, p = dongle(**{'2290E01': ['CAN ERROR', '6290E001']})
  assert d.roof() == 1
  d, p = dongle(AE3B0F01010101='EE3B', **{'3E': None})
  with pytest.raises(Unknown, match='받아들였지만'):
    d.move('WINDOW_OPEN')
  with pytest.raises(ValueError):
    d.ask('AE15FFFFFFFFFF')
  with pytest.raises(OSError):
    dongle(ATZ='hello')


def test_every_dongle_command_is_on_the_list_and_no_forbidden_output():
  outputs = {c[2:4] for c in Dongle.ALLOWED if c.startswith('AE')}
  assert outputs == {'3B', '4C', '10'} and not outputs & {'15', '66', '7A', '92', '7F', '83'}


def test_faults():
  says = {'FE03A98112000000': '54181C1551111AAAA\r54181C1551111\r5488100000000\r54181C1840018\r54181C1840011\r54C81D8B40011'}
  d, p = dongle(**says)
  f = d.faults()
  assert [(x['displayCode'], x['fail']) for x in f] == [('U0155', 0), ('U0184', 0), ('U18B4', 0)] and f[0]['category'] == '차량 통신'
  assert p.sent[-1] == 'ATCRA641'                                                  # 차체 모듈 설정으로 되돌린다
  assert dongle(FE03A98112000000='NO DATA')[0].faults() is None
  assert dongle(FE03A98112000000='5488100000000')[0].faults() == []
  assert b1.fault(0x0171, 0x13)['displayCode'] == 'P0171' and b1.fault(0x0171, 0x13)['fail'] == 1


def test_remote_starts_left():
  assert dongle(**{'2290251': '62902502', '2285371': '6285370000'})[0].starts() == (2, 0)
  assert dongle(**{'2290251': '62 90 25 01', '2285371': '62 85 37 00 54'})[0].starts() == (1, 840)      # 12/17 03:42 원격시동 1분 뒤
  assert dongle(**{'2290251': 'NO DATA', '2285371': '7F2231'})[0].starts() == (None, None)


# ── 명령 ──
class Cloud:
  def __init__(self, allow=200):
    self.allow, self.posts = allow, []

  def post(self, path, body):
    self.posts.append((path.rsplit('/', 1)[1], body))
    if isinstance(self.allow, Exception):
      raise self.allow
    return self.allow if body.get('status') == 'running' else 200

  def acks(self):
    return [(b['status'], b['message']) for p, b in self.posts if p == 'ack']


class Board:
  """보드 흉내. says: 명령 바이트 → 답 글들. 답에 None이 있으면 그때 연결이 끊긴다."""
  state, firmware = 'connected', 'tx24-20261224'

  def __init__(self, remote, **says):
    self.remote, self.sent = remote, []
    self.says = {0x80: ['[tx] ARMED 15s'], **{b1.CAR_COMMANDS[k][0]: v for k, v in says.items()}}

  async def send(self, op, body=b''):
    self.sent.append((op, body[0] if body else None))
    if op == b1.CAR:
      for t in self.says.get(body[0], []):
        self.remote.lost() if t is None else self.remote.reply(op, 0, t)


async def nap(s):
  await asyncio.sleep(0)


b1.LOCK_STATUS = '/nonexistent'


def make(tmp_path, says=None, onroad=False, rate=100, cloud=None, dongles=(), **change):
  left = list(dongles)

  def open_dongle():
    d = left.pop(0) if left else OSError()
    if isinstance(d, Exception):
      raise d
    return d
  r = Remote(lambda s: None, cloud or Cloud(), open_dongle, tmp_path, sleep=nap, car_name=lambda: 'CHEVROLET_TRAVERSE')
  r.car.seen = car(**change).seen
  r.attach(Board(r, **(says or {})))
  r.status(NS(uptime=100, rate=rate))
  r.set_onroad(onroad)
  return r


def do(r, command):
  asyncio.run(r.ordered(command, 'x' * 12))
  return r.cloud.acks(), [b for op, b in r.board.sent if op == b1.CAR]


OK = {'DOOR_LOCK': ['[tx] LOCK OK req=ack release=ack bcm=yes bcm_ms=52 way=1 net=ack rx=900']}


def test_command_runs_once_after_permission(tmp_path):
  r = make(tmp_path, OK)
  acks, sent = do(r, 'DOOR_LOCK')
  assert acks == [('running', ''), ('done', '차 문을 잠갔습니다')] and sent == [0x80, 1]
  assert [p for p, _ in r.cloud.posts] == ['ack', 'status', 'ack']                  # 새 상태가 먼저 올라가 있다


@pytest.mark.parametrize('allow', [409, 404, 401, 503, OSError()])
def test_no_permission_means_nothing_is_sent(tmp_path, allow):
  r = make(tmp_path, OK, cloud=Cloud(allow))
  acks, sent = do(r, 'DOOR_LOCK')
  assert len(acks) == 1 and sent == []


@pytest.mark.parametrize('command, texts, status, words, sends', [
  ('DOOR_UNLOCK', ['[tx] UNLOCK ABORTED req=no release=no bcm=no reason=no_vehicle_signal way=9 rx=0 be=9 tec=0'], 'failed', '깨지 않아', 1),
  ('DOOR_UNLOCK', ['[tx] UNLOCK ABORTED req=no release=ack bcm=no reason=request_no_ack way=1 net=no rx=5'], 'unknown', '받았다는 신호가 없습니다', 1),
  ('DOOR_UNLOCK', ['[tx] UNLOCK REFUSED cooldown'], 'failed', '3초', 1),
  ('DOOR_UNLOCK', ['[tx] LOCK REFUSED busy', '[tx] UNLOCK OK req=ack'], 'done', '풀었습니다', 1),       # 맥 앱이 시킨 다른 명령의 답
  ('DOOR_UNLOCK', ['[tx] UNLOCK NO_REACTION req=ack release=ack bcm=no'], 'done', '이미 풀려', 1),
  ('DOOR_LOCK', ['[tx] LOCK NO_REACTION req=ack release=ack bcm=no'], 'unknown', '응답하지 않았습니다', 1),
  ('DOOR_LOCK', [None], 'unknown', '결과를 모릅니다', 1),
  ('VEHICLE_START', ['[tx] RSON ABORTED req=no release=no bcm=no reason=not_in_park way=1 net=ack rx=5'], 'failed', 'P가 아니라서', 1),
  ('VEHICLE_START', ['[tx] RSON NO_REACTION req=ack release=ack bcm=no'], 'unknown', '두 번 쓰면', 1),
  ('VEHICLE_STOP', ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no'], 'done', '꺼져 있습니다', 1),
])
def test_what_the_board_says(tmp_path, command, texts, status, words, sends):
  acks, sent = do(make(tmp_path, {command: texts}), command)
  assert acks[-1][0] == status and words in acks[-1][1]
  assert sent.count(b1.CAR_COMMANDS[command][0]) == sends


def test_silent_board(tmp_path, monkeypatch):
  real = asyncio.wait_for
  monkeypatch.setattr(b1.asyncio, 'wait_for', lambda f, t: real(f, .01))
  acks, sent = do(make(tmp_path, {}), 'DOOR_LOCK')
  assert acks[-1][0] == 'unknown' and sent == [0x80, 1]
  r = make(tmp_path, {})
  r.board.says[0x80] = []
  acks, sent = do(r, 'DOOR_LOCK')
  assert acks[-1][0] == 'failed' and sent == [0x80]


@pytest.mark.parametrize('change, onroad, words', [
  ({'0x728000': '01'}, False, '후드'), ({'0x2fa000': '01'}, False, '문이 열려'), ({}, True, '주행 중'), ({}, None, '주행 중')])
def test_remote_start_is_not_asked_for(tmp_path, change, onroad, words):
  acks, sent = do(make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, onroad=onroad, **change), 'VEHICLE_START')
  assert acks[-1][0] == 'failed' and words in acks[-1][1] and sent == []


def test_remote_start_needs_known_doors_and_hood(tmp_path):
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']})
  del r.car.seen[0x2FA000]
  acks, sent = do(r, 'VEHICLE_START')
  assert acks[-1][0] == 'failed' and sent == []
  acks, sent = do(make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}), 'VEHICLE_START')
  assert acks[-1] == ('done', '원격시동을 걸었습니다') and sent == [0x80, 3]


@pytest.mark.parametrize('onroad', [True, False, None])
def test_window_opens_its_own_link_when_the_lamps_do_not_hold_it(tmp_path, onroad):
  d, p = dongle(AE3B0F02020202='EE3B')
  acks, sent = do(make(tmp_path, dongles=[d], onroad=onroad), 'WINDOW_CLOSE')
  assert acks[-1] == ('done', '창문을 닫았습니다') and sent == [] and p.sent[-1] == 'close'


def lamps(tmp_path, monkeypatch, answer=None, **status):
  """동글을 쥔 obd_control 흉내. answer: 요청을 받을 때마다 부르고, 돌려준 것을 답 파일에 적는다."""
  for name in ('LAMPS', 'LAMPS_ASK', 'LAMPS_ANSWER'):
    monkeypatch.setattr(b1, name, str(tmp_path / name))
  b1.write_json(b1.LAMPS, {'connected': True, 'stopped': False, 'mono': b1.time.monotonic(), **status})
  asked, clock = [], [0.]

  async def sleep(s):
    clock[0] += s
    m = b1.read_json(b1.LAMPS_ASK)
    if m and (not asked or asked[-1]['id'] != m['id']):
      asked.append(m)
    if m and answer and (a := answer(m)):
      b1.write_json(b1.LAMPS_ANSWER, {'id': m['id'], **a})
    await asyncio.sleep(0)
  start = b1.time.monotonic()
  monkeypatch.setattr(b1.time, 'monotonic', lambda: start + clock[0])
  return asked, sleep, clock


@pytest.mark.parametrize('answer, status, words', [
  ({'state': 'ok', 'roof': 0}, 'done', '창문을 닫았습니다'), ({'state': 'refused', 'roof': None}, 'failed', '거절'),
  ({'state': 'unknown', 'roof': None}, 'unknown', '직접 보세요'), ({'state': 'sending', 'roof': None}, 'unknown', '직접 보세요'),
  (None, 'failed', '보내지 않았습니다')])
def test_with_the_ignition_on_the_lamp_control_sends_it(tmp_path, monkeypatch, answer, status, words):
  asked, sleep, clock = lamps(tmp_path, monkeypatch, lambda m: answer)
  d, p = dongle()
  r = make(tmp_path, dongles=[d], onroad=True)
  r.sleep = sleep
  sent_before = len(p.sent)
  acks, _ = do(r, 'WINDOW_CLOSE')
  assert acks[-1][0] == status and words in acks[-1][1] and clock[0] < 60
  assert [m['command'] for m in asked] == ['WINDOW_CLOSE'] and len(p.sent) == sent_before   # 한 번만, 동글은 따로 열지 않는다


def test_lamp_control_state(tmp_path, monkeypatch):
  lamps(tmp_path, monkeypatch)
  now = b1.time.monotonic()
  for status, state in (({}, 'linked'), ({'connected': False}, 'trying'), ({'stopped': True}, None), ({'mono': now - 30}, None)):
    b1.write_json(b1.LAMPS, {'connected': True, 'stopped': False, 'mono': now, **status})
    assert b1.lamps_state() == state
  (tmp_path / 'LAMPS').write_text('{')
  assert b1.lamps_state() is None


def test_refresh_reads_the_sunroof_through_the_lamp_control(tmp_path, monkeypatch):
  asked, sleep, _ = lamps(tmp_path, monkeypatch, lambda m: {'state': 'ok', 'roof': 3})
  r = make(tmp_path, onroad=True)
  r.sleep = sleep
  assert do(r, 'REFRESH')[0][-1][0] == 'done' and r.car.dongle['sunroof'] == 3 and [m['command'] for m in asked] == ['ROOF']


def test_a_horn_whose_link_drops_is_let_go(tmp_path, monkeypatch):
  left = []
  monkeypatch.setattr(b1, 'leave_release', lambda: left.append(1))
  d, _ = dongle(AE10FFFFFFFFFF='EE10', **{'20': ['60', None]})
  again, p = dongle(**{'20': '60'})
  acks, _ = do(make(tmp_path, dongles=[d, OSError(), again]), 'PANIC')
  assert acks[-1][0] == 'unknown' and p.sent[-2:] == ['20', 'close'] and not left
  d, _ = dongle(AE10FFFFFFFFFF='EE10', **{'20': ['60', None]})
  acks, _ = do(make(tmp_path, dongles=[d]), 'PANIC')                                 # 끝내 못 붙으면 obd_control에 맡긴다
  assert acks[-1][0] == 'unknown' and left == [1]


def test_sleeping_dongle_wakes_the_car_only_when_no_signal_at_all(tmp_path):
  stop = {'VEHICLE_STOP': ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no']}
  d, _ = dongle(AE4C4444000000='EE4C')
  acks, sent = do(make(tmp_path, stop, rate=0, dongles=[OSError(), OSError(), d]), 'SUNROOF_CLOSE')
  assert acks[-1][0] == 'done' and sent == [4]
  d, _ = dongle(AE3B0F02020202='EE3B')                                             # 차가 깨어 있으면(원격시동 중일 수 있다) 끄기를 보내지 않는다
  acks, sent = do(make(tmp_path, stop, rate=300, dongles=[OSError(), d]), 'WINDOW_CLOSE')
  assert acks[-1][0] == 'done' and sent == []
  r = make(tmp_path, stop, rate=0, dongles=[])
  r.uptime_at -= 60                                                                 # 보드 소식이 낡았으면 자는지 모르는 것
  b1_limit, b1.WAKE_LIMIT_S = b1.WAKE_LIMIT_S, .05
  try:
    acks, sent = do(r, 'WINDOW_CLOSE')
  finally:
    b1.WAKE_LIMIT_S = b1_limit
  assert acks[-1] == ('failed', 'OBD 동글에 붙지 못해 보내지 않았습니다') and sent == []


def test_refresh_reads_without_waking(tmp_path):
  d, p = dongle(FE03A98112000000='5488100000000')
  r = make(tmp_path, rate=0, dongles=[d])
  acks, sent = do(r, 'REFRESH')
  assert acks[-1] == ('done', '차가 자고 있어 마지막 값을 보여 줍니다') and sent == [] and (b1.STREAM, 1) in r.board.sent
  assert r.car.dongle == {'sunroof': 0, 'faults': []}


def test_status_is_uploaded_when_it_changes(tmp_path):
  r = make(tmp_path)
  now = [1000.]
  r.clock = lambda: now[0]
  r.status(NS(uptime=100, rate=50))

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return len(r.cloud.posts) - n
  assert tick(0) == 1 and tick(10) == 0
  assert tick(10, **{'0x248000': '000070a6a6e100'}) == 0                            # 전압만 흔들리면 기다린다
  assert tick(10, **{'0x414000': '00010000'}) == 1 and tick(1, **{'0x414000': '0000fb07'}) == 0 and tick(1) == 1
  assert tick(301) == 1
  body = r.cloud.posts[-1][1]
  assert body['observedAt'].endswith('Z') and body['data']['battery'] == '14.2'
  r.set_onroad(True)
  assert tick(10, **{'0x3d4000': '24243f3d433d'}) == 0 and tick(5) == 1             # 달리는 중에는 천천히


# ── 넘겨주기 ──
def test_relay_text():
  pack = lambda m: b1.PREFIX + base64.urlsafe_b64encode(json.dumps(m).encode()).decode().rstrip('=')  # noqa: E731
  ident = '00000000-0000-4000-8000-000000000001'
  for command in (*b1.CAR_COMMANDS, *b1.MOVES, 'REFRESH'):                          # 글 길이마다 끝맺음이 다르다
    for n in range(4):
      assert b1.decode(pack({'id': ident + 'a' * n, 'command': command})) == (command, ident + 'a' * n)
  for bad in ({'id': ident, 'command': 'HOOD_OPEN'}, {'id': 'a b', 'command': 'DOOR_LOCK'}, {'command': 'DOOR_LOCK'}, [], {'id': ident, 'command': ['DOOR_LOCK']}):
    assert b1.decode(pack(bad)) is None
  assert b1.decode(b1.PREFIX + '***') is None


def test_socket(tmp_path, monkeypatch):
  import shutil
  import stat
  import tempfile
  short = tempfile.mkdtemp(dir='/tmp')                                             # 유닉스 소켓 경로는 짧아야 한다
  path = short + '/s'

  async def ask(line):
    reader, writer = await asyncio.open_unix_connection(path)
    writer.write((json.dumps(line) + '\n').encode())
    out = await asyncio.wait_for(reader.read(), 3)
    writer.close()
    return json.loads(out) if out else None

  async def go():
    r = make(tmp_path, OK | {'DOOR_UNLOCK': ['[tx] UNLOCK OK req=ack']})
    server = await r.serve(path)
    assert stat.S_IMODE(b1.os.stat(path).st_mode) == 0o600
    assert await ask({'command': 'DOOR_LOCK'}) == {'status': 'done', 'message': '차 문을 잠갔습니다'}
    assert not r.cloud.acks()                                                        # 근접 잠금은 서버를 거치지 않는다
    for bad in ('VEHICLE_START', 'WINDOW_OPEN', 'REFRESH', 'NOPE'):
      assert await ask({'command': bad}) is None
    assert await asyncio.to_thread(b1.hand_over, 'DOOR_UNLOCK', 'phone-0001', path)
    for _ in range(100):
      await asyncio.sleep(.01)
      if len(r.cloud.acks()) == 2:
        break
    assert r.cloud.acks()[-1][0] == 'done'
    async with r.dongle_lock:                                                        # 앱이 상태를 새로 읽는 중에도 문은 바로 잠긴다
      assert (await ask({'command': 'DOOR_LOCK'}))['status'] == 'done'
    async with r.board_lock:
      assert (await ask({'command': 'DOOR_LOCK'}))['status'] == 'failed'
    assert not r.busy
    server.close()
    assert [b for op, b in r.board.sent if op == b1.CAR] == [0x80, 1, 0x80, 2, 0x80, 1]
  try:
    asyncio.run(go())
    assert not b1.hand_over('DOOR_LOCK', 'phone-0002', short + '/none')
  finally:
    shutil.rmtree(short)


@pytest.mark.parametrize('back, status', [(35, 'done'), (60, 'failed')])
def test_a_command_waits_for_a_slow_reconnect(tmp_path, back, status):
  r = make(tmp_path, OK)
  board, waited = r.board, [0.]
  r.attach(None)

  async def sleep(s):
    waited[0] += s
    if waited[0] >= back and r.board is None:
      r.attach(board)
      r.status(NS(uptime=100, rate=100))
    await asyncio.sleep(0)
  r.sleep = sleep
  asyncio.run(r.ordered('DOOR_LOCK', 'x' * 12))
  acks = r.cloud.acks()
  assert acks[-1][0] == status and [b for op, b in board.sent if op == b1.CAR] == ([0x80, 1] if status == 'done' else [])


def test_windows_are_unknown_until_the_car_tells_again(tmp_path):
  d, _ = dongle(AE3B0F01010101='EE3B')
  r = make(tmp_path, dongles=[d])                                                   # 깨어 있는 차: 기다리면 차가 스스로 알린다
  r.car.dongle['faults'] = []
  acks, sent = do(r, 'WINDOW_OPEN')
  shown = [b['data']['details']['closures'] for p, b in r.cloud.posts if p == 'status'][-1]
  assert acks[-1][0] == 'done' and sent == [] and not set(shown) & set(b1.WINDOWS) and shown['doors'] and shown['sunroof'] == {'active': False}
  r.frames([frame(0x64A000, '3636')], False)
  assert all(r.car.data(False)['details']['closures'][k]['active'] for k in b1.WINDOWS)
  r.car.save()
  assert CarState(tmp_path / 'car.json').data(True)['details']['closures']['windowRearLeft'] == {'active': True}
  d, _ = dongle(AE3B0F02020202='7FAE22')                                             # 차가 거절했으면 앞 값이 그대로 맞다
  (tmp_path / 'b').mkdir()
  r = make(tmp_path / 'b', dongles=[d])
  assert do(r, 'WINDOW_CLOSE')[0][-1][0] == 'failed' and r.car.flag('windowFrontLeft') is False


STOP = {'VEHICLE_STOP': ['[tx] RSOFF NO_REACTION req=ack release=ack bcm=no']}


@pytest.mark.parametrize('rate, onroad, stale, wakes', [(0, False, 60, [4]), (300, False, 60, []), (0, True, 60, []), (0, None, 60, []), (0, False, 3, [])])
def test_a_sleeping_car_is_woken_once_to_hear_the_windows(tmp_path, rate, onroad, stale, wakes):
  d, _ = dongle(AE3B0F02020202='EE3B')
  r = make(tmp_path, STOP, rate=rate, onroad=onroad, dongles=[d])
  r.car.dongle['faults'], now = [], b1.time.time()
  r.car.seen = {k: (now - stale, x) for k, (_, x) in r.car.seen.items()}
  acks, sent = do(r, 'WINDOW_CLOSE')
  assert acks[-1] == ('done', '창문을 닫았습니다') and sent == wakes
  assert [p for p, _ in r.cloud.posts] == ['ack', 'status', 'ack']                    # 깨우기 전에 결과를 먼저 알린다


def test_a_door_command_waits_for_the_wake_and_is_not_refused(tmp_path):
  r = make(tmp_path, {**STOP, **OK}, rate=0)

  async def both():
    waking = asyncio.create_task(r.wake())
    await asyncio.sleep(0)
    assert r.waking and r.board_lock.locked()
    await asyncio.gather(waking, r.ordered('DOOR_LOCK', 'x' * 12))
  asyncio.run(both())
  assert r.cloud.acks()[-1][0] == 'done' and [b for op, b in r.board.sent if op == b1.CAR] == [4, 0x80, 1] and not r.waking


def test_unknown_faults_are_read_while_the_dongle_answers(tmp_path):
  d, _ = dongle(AE4C4444000000='EE4C')
  f, p = dongle(FE03A98112000000='5488100000000')
  r = make(tmp_path, dongles=[d, f])
  acks, sent = do(r, 'SUNROOF_CLOSE')
  assert acks[-1][0] == 'done' and sent == [] and r.car.dongle['faults'] == [] and 'FE03A98112000000' in p.sent


def test_remote_starts_left_are_read_after_a_remote_start(tmp_path):
  d, p = dongle(**{'2290251': '62902501', '2285371': '6285370054'})
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, dongles=[d])
  r.car.dongle.update(sunroof=0, faults=[])
  acks, _ = do(r, 'VEHICLE_START')
  r.car.take([frame(0x390000, '01')], False, r.clock(), None)
  left = r.car.data(False)['details']['remoteStart']
  assert acks[-1][0] == 'done' and left['remainingStarts'] == 1 and 'FE03A98112000000' not in p.sent    # 고장코드까지 묻지는 않는다
  assert abs(left['endsAt'] / 1000 - r.clock() - 840) < 5
  r.car.take([frame(0x390000, '00')], False, r.clock(), None)
  assert r.car.data(False)['details']['remoteStart'] == {'active': False, 'remainingStarts': 1}         # 꺼졌으면 남은 시간은 없다
  r.set_onroad(True)
  assert r.car.data(False)['details']['remoteStart'] == {'active': False}                               # 시동을 켜면 횟수가 다시 찬다


def test_battery_change_is_uploaded_but_voltage_noise_is_not(tmp_path):
  async def go():
    now = [5000.]
    r = make(tmp_path)
    r.clock = lambda: now[0]
    status = lambda: len([1 for p, _ in r.cloud.posts if p == 'status'])  # noqa: E731
    await r.upload()
    first = status()
    now[0] += 10
    r.car.take([frame(0x248000, '000064a6a6e100'.replace('64', '65'))], False, now[0], None)
    await r.upload()
    same = status()
    r.car.hear({0x4ED: bytes.fromhex('a02526105fff48')}, now[0])
    await r.upload()
    return first, same, status()
  assert asyncio.run(go()) == (1, 1, 2)


@pytest.mark.parametrize('known, look', [({}, True), ({'faults': []}, True), ({'starts': 2}, True), ({'faults': [], 'starts': 2}, False)])
def test_what_the_dongle_never_told_is_read_once_after_start(tmp_path, known, look):
  c = CarState(tmp_path / 'car.json')
  c.dongle.update(known)
  c.save()
  assert Remote(lambda s: None, Cloud(), None, tmp_path).look is look


def test_phone_switch_off_sends_nothing_and_says_why(tmp_path):
  r = make(tmp_path)
  r.phone = lambda: False
  asyncio.run(r.ordered('DOOR_UNLOCK', 'abcdefgh'))
  assert not r.board.sent and [(s, '꺼져' in m) for s, m in r.cloud.acks()] == [('failed', True)]


def test_phone_switch_off_stops_the_status(tmp_path):
  r = make(tmp_path)
  r.phone, r.streaming, turns = (lambda: False), True, []

  async def sleep(s):
    turns.append(s)
    if len(turns) > 5:
      raise asyncio.CancelledError
  r.sleep = sleep
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  assert r.streaming is False and r.board.sent == [(b1.STREAM, 0)] and not r.cloud.posts


FOUR = [(3, True), (3, True), (3, False)] * 4 + [(0, False)]   # 켜진 동안에는 다시 알리기도 한다


@pytest.mark.parametrize('side, shows, says, answer', [
  ('hazard', FOUR, None, 'ok'), ('hazard', FOUR, '[live] SEAT left', 'ok'), ('hazard', FOUR[3:], None, 'ok'),
  ('hazard', FOUR[6:], None, 'failed'), ('left', FOUR, None, 'failed'),                       # 한두 번만 나갔거나 다른 쪽
  ('hazard', FOUR, '[live] SIGNAL skipped no_light_value', 'failed'), ('hazard', FOUR, '[live] PAUSED no_ack', 'failed'),
  ('hazard', FOUR[:4], 'lost', 'offline'), ('hazard', [], None, 'failed'), ('up', [], None, 'invalid'), (None, [], None, 'invalid')])
def test_what_the_cluster_side_of_the_test_answers(tmp_path, monkeypatch, side, shows, says, answer):
  monkeypatch.setattr(b1, 'TRIAL_S', .05)
  r = make(tmp_path, onroad=True)

  async def go():
    task = asyncio.create_task(r.cluster(side))
    await asyncio.sleep(0)
    for s in shows:
      r.signalled(*s)
    if says == 'lost':
      r.lost()
    elif says:
      r.reply(b1.CAR, 0, says)
    return await task
  assert asyncio.run(go()) == answer
  assert r.trial is None and r.replies.empty() and not r.board.sent   # 보내기는 b1_alerts가 한다


@pytest.mark.parametrize('firmware, side, answer', [('tx13-20261222', 'hazard', 'old'), ('tx13-20261222', 'left', 'failed'), ('tx15-20261223', 'hazard', 'failed'),
  ('rx13-20261225', 'left', 'rx'), ('rx13-20261225', 'hazard', 'rx'), ('tx12-20261222', 'left', 'old'),
  ('rx14-20261225', 'left', 'failed'), ('rx14-20261225', 'hazard', 'failed')])
def test_hazards_need_newer_firmware(tmp_path, monkeypatch, firmware, side, answer):
  monkeypatch.setattr(b1, 'TRIAL_S', .01)
  r = make(tmp_path, onroad=True)
  r.board.firmware = firmware
  assert asyncio.run(r.cluster(side)) == answer


# ── 공조 ──
RUN = {'0x242000': '02', '0x2ca000': '40000000000100', '0x424000': '045b7b', '0x440000': '10000000756b3c', '0x814000': 'a0680000', '0x6d4000': '00007d',
       '0x720000': '1e00000000', '0x722000': '0c092c3c', '0x768000': '0c003c00', '0x42a000': '0000'}


def test_climate_while_the_engine_runs():
  c = car(**RUN).data(False)['details']['climate']
  assert (c['outsideC'], c['cabinC'], c['ceilingC'], c['cabinAt']) == (5.5, 13.5, 13.5, 1000_000)
  assert (c['on'], c['mode'], c['fanPercent'], c['ac'], c['rearDefrost'], c['wheelHeat'], c['heaterC']) == (True, 'heat', 41, True, False, True, 85)
  assert c['seats'] == {'frontLeft': {'mode': 'heat', 'level': 2}, 'frontRight': {'mode': 'vent', 'level': 3},
                        'rearLeft': {'mode': 'heat', 'level': 3}, 'rearRight': {'level': 0}}
  assert car(**RUN | {'0x424000': '04915b'}).data(False)['details']['climate']['mode'] == 'cool'      # 바깥 32.5°C, 에어컨 켜짐
  assert car(**RUN | {'0x424000': '04915b', '0x814000': '00680000'}).data(False)['details']['climate']['mode'] == 'fan'
  still = car(**RUN | {'0x814000': '20000000'}).data(False)['details']['climate']
  assert still['on'] is False and 'mode' not in still and still['seats']['frontLeft']['level'] == 2


def test_climate_of_a_remote_start():
  c = car(**RUN | {'0x242000': '00', '0x390000': '03', '0x814000': '00680000', '0x720000': '0600000000', '0x722000': '00000000', '0x768000': '00000000', '0x42a000': '1840'})
  d = c.data(False)['details']
  assert d['climate']['on'] and d['climate']['wheelHeat'] and d['climate']['seats']['frontLeft'] == {'mode': 'heat', 'level': 3}
  assert d['climate']['seats']['frontRight'] == {'level': 0} and d['vehicleState']['engineRunning']
  for raw, left, right in (('0840', 1, 0), ('1040', 2, 0), ('5240', 2, 2), ('5b40', 3, 3), ('0000', 0, 0)):          # 12/22~12/23 이 차에서 나온 값
    c.take([frame(0x42A000, raw)], False, 1000, None)
    assert [c.seats(True)[k]['level'] for k in ('frontLeft', 'frontRight')] == [left, right]
  c.take([frame(0x42A000, '1880')], False, 1000, None)
  assert c.seats(True)['frontLeft'] == {'mode': 'vent', 'level': 3} and c.seats(False)['frontLeft'] == {'level': 0}


def test_a_parked_car_keeps_telling_its_cabin(tmp_path):
  c = car(**RUN)
  c.take([frame(0x440000, '08000000837c40'), frame(0x242000, '00')], False, 2000, None)                              # 08: 시동이 꺼진 뒤에도 차가 알려 주는 값
  assert c.data(False)['details']['climate'] == {'outsideC': 5.5, 'cabinC': 22.0, 'ceilingC': 22.0, 'cabinAt': 2000_000, 'on': False}
  c.take([frame(0x440000, '08000000000000')], False, 3000, None)                                                     # 막 깰 때의 빈 값
  assert c.data(False)['details']['climate']['ceilingC'] == 22.0
  c.path = tmp_path / 'car.json'
  c.save()
  assert CarState(c.path).data(False)['details']['climate']['ceilingC'] == 22.0


# ── 활동 기록 ──
def test_what_changed_is_noted_once(tmp_path):
  c = car(**{'0x2ca000': '00000000000100'})
  c.path = tmp_path / 'car.json'
  put = lambda t, **x: c.take([frame(int(i, 16), d) for i, d in x.items()], False, t, None)  # noqa: E731
  told = lambda: [(e['kind'], e['on'], e['at'], e.get('by')) for e in c.events]              # noqa: E731
  assert c.notice(1000, True) == [] and not c.events                                                                  # 처음 안 것은 바뀐 것이 아니다
  put(1010, **{'0x414000': '00010000'})
  c.asked['lock'] = True, 1009, 'near'
  assert c.notice(1010, True) == ['lock'] and c.notice(1011, True) == [] and told() == [('lock', True, 1010_000, 'near')]
  put(1100, **{'0x414000': '0000fb07', '0x630000': '81'})
  c.asked['lock'] = False, 1000, 'phone'                                                                              # 오래전에 시킨 것은 상관없다
  assert c.notice(1100, True) == ['lock', 'doorFrontLeft'] and told()[1:] == [('lock', False, 1100_000, None), ('doorFrontLeft', True, 1100_000, None)]
  put(1110, **{'0x630000': '80', '0x242000': '02', '0x2ca000': '40000000000100'})
  assert c.notice(1110, False) == ['engine', 'doorFrontLeft']
  c.save()
  again = CarState(c.path)
  assert again.events == c.events and again.known == c.known and again.notice(1111, False) == []
  assert len({e['id'] for e in c.events}) == len(c.events) == 5


@pytest.mark.parametrize('lock, parked, unlocks, tells', [
  ('00010000', True, False, True), ('00010000', True, True, False), ('00010000', False, False, False), ('0000fb07', True, False, False)])
def test_a_door_opened_while_locked(lock, parked, unlocks, tells):
  c = car(**{'0x414000': lock, '0x2ca000': '00000000000100'})
  c.notice(1000, parked)
  c.take([frame(0x2F6000, '01')], False, 1010, None)
  c.notice(1010, parked)
  if unlocks:                                                                                                         # 안에서 열면 문이 열린 뒤에 잠금이 풀리기도 한다
    c.take([frame(0x414000, '0000fb07')], False, 1011, None)
  c.notice(1012, parked)
  assert not [e for e in c.events if e['kind'] == 'forced']
  c.notice(1014, parked)
  c.notice(1020, parked)
  assert [(e['part'], e['at']) for e in c.events if e['kind'] == 'forced'] == ([('doorFrontRight', 1010_000)] if tells else [])


def test_doors_from_the_high_speed_bus():
  c = car()
  shut, right, rear = '0000000000000000', '0004000000000000', '0000800000000000'
  hear = lambda x, t: c.hear({b1.BELTS: bytes.fromhex(x)}, t)  # noqa: E731
  hear(shut, 1005)
  assert c.seen[0x2F6000][0] == 1000                                                                                   # 같은 값이면 그대로 둔다
  hear(right, 1010)
  assert c.flag('doorFrontRight') and c.seen[0x2F6000][0] == 1010 and not c.flag('doorFrontLeft')
  hear(rear, 1011)
  assert c.flag('doorRearRight') and c.flag('doorFrontRight') is False
  hear('ff', 1012)
  assert CarState().hear({b1.BELTS: bytes.fromhex(right)}, 1) is None and b1.BELTS not in c.seen


def test_events_stay_until_the_server_has_them(tmp_path):
  r = make(tmp_path, **{'0x2ca000': '00000000000100'})
  now = [1000.]
  r.clock = lambda: now[0]
  answer = [200]
  post = r.cloud.post
  r.cloud.post = lambda path, body: (post(path, body), answer[0])[1]

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return [b for _, b in r.cloud.posts[n:]]
  assert 'events' not in tick(1)[0]
  answer[0] = 503
  assert [e['kind'] for e in tick(5, **{'0x414000': '00010000'})[0]['events']] == ['lock'] and len(r.car.events) == 1
  assert tick(5) == []                                                                                                # 안 되면 15초 뒤에
  answer[0] = 200
  assert len(tick(11)[0]['events']) == 1 and r.car.events == [] and tick(3) == []


def test_a_lock_is_told_at_once_even_while_driving(tmp_path):
  r = make(tmp_path, onroad=True, **RUN)
  now = [1000.]
  r.clock = lambda: now[0]

  def tick(seconds, **change):
    now[0] += seconds
    r.status(NS(uptime=100, rate=50))
    r.frames([frame(int(i, 16), d) for i, d in change.items()], False)
    n = len(r.cloud.posts)
    asyncio.run(r.upload())
    return len(r.cloud.posts) - n
  assert tick(0) == 1
  assert tick(2, **{'0x414000': '00010000'}) == 1                                                                     # 출발하며 잠김
  assert tick(3, **{'0x424000': '045c7b'}) == 0 and tick(12) == 1                                                     # 온도는 15초마다


@pytest.mark.parametrize('by_phone', [True, False])
def test_time_left_is_read_for_any_remote_start(tmp_path, by_phone):
  r = make(tmp_path, {'VEHICLE_START': ['[tx] RSON OK ']}, **{'0x2ca000': '00000000000100'})
  r.car.dongle.update(starts=2, ends_at=5, faults=[])
  reads = []

  async def read(faults=True):
    reads.append(faults)
  r.read_dongle = read

  async def go():
    await r.upload()
    r.frames([frame(0x390000, '03')], False)
    if by_phone:
      await r.begin(r.ordered('VEHICLE_START', 'x' * 12))
    else:
      await r.upload(force=True)
    await asyncio.gather(*r.tasks)
  asyncio.run(go())
  assert reads == [False] and 'ends_at' not in r.car.dongle
  assert [e.get('by') for _, b in r.cloud.posts for e in b.get('events', []) if e['kind'] == 'remote'] == ['phone' if by_phone else None]


# ── 트렁크 ──
@pytest.mark.parametrize('command, text, status, words', [
  ('TRUNK_OPEN', '[tx] TRUNK OK req=ack bcm=yes bcm_ms=20 open_ms=190', 'done', '열었습니다'),
  ('TRUNK_CLOSE', '[tx] TRUNK_CLOSE OK req=ack bcm=yes bcm_ms=20 close_ms=300', 'done', '닫고 있습니다'),
  ('TRUNK_OPEN', '[tx] TRUNK DENIED req=ack bcm=no was=open', 'failed', '이미 열려'),
  ('TRUNK_CLOSE', '[tx] TRUNK_CLOSE NO_REACTION req=ack bcm=no was=closed', 'failed', '이미 닫혀'),
  ('TRUNK_OPEN', '[tx] TRUNK DENIED req=ack bcm=no nrc=22', 'failed', '거절해'),
  ('TRUNK_OPEN', '[tx] TRUNK NO_REACTION req=ack bcm=no', 'unknown', '응답하지 않았습니다'),
  ('TRUNK_OPEN', '[tx] TRUNK REFUSED unknown', 'failed', '보내지 않았습니다')])
def test_trunk(tmp_path, command, text, status, words):
  acks, sent = do(make(tmp_path, {command: [text]}), command)
  assert acks[-1][0] == status and words in acks[-1][1] and sent == [0x80, b1.CAR_COMMANDS[command][0]]


# ── 시동이 켜진 동안 읽기 ──
def test_while_driving_the_board_is_read_in_one_go_and_never_during_a_blink(tmp_path, monkeypatch):
  r = make(tmp_path, onroad=True)
  now, naps, calm = [1000.], [0], [True]
  r.clock, r.calm = lambda: now[0], lambda: calm[0]
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)

  async def nap(s):
    now[0] += s
    naps[0] += 1
    r.status(NS(uptime=100, rate=50))
    if naps[0] == 41:
      calm[0] = False
    if naps[0] > 90:
      raise asyncio.CancelledError
  r.sleep = nap
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  ops = [op for op, _ in r.board.sent]
  assert r.board.sent[0] == (b1.STREAM, 0) and ops.count(b1.STREAM) == 1 and ops.count(b1.SNAPSHOT) == 4


def test_allowlist_by_car():
  assert b1.allowed_commands('CHEVROLET_TRAVERSE') == frozenset((*b1.CAR_COMMANDS, *b1.MOVES, *b1.FOLDING))
  for car_name in ('CHEVROLET_EQUINOX', '', None):
    assert b1.allowed_commands(car_name) == frozenset()   # 주차 시험 전 차종은 명령 0건

class Tape:
  broken = False

  def __init__(self):
    self.got = []

  def take(self, frames, snapshot):
    self.got.append((len(frames), snapshot))


@pytest.mark.parametrize('phone', [True, False])
def test_while_driving_live_frames_go_to_the_log_only(tmp_path, monkeypatch, phone):
  """주행 로그에 남기려고 실시간으로 받는다. 상태는 전처럼 한 번에 읽은 값으로만 바뀐다. 휴대폰 앱 스위치와는 상관없다."""
  r = make(tmp_path, onroad=True)
  r.tape, r.phone, r.calm = Tape(), (lambda: phone), lambda: True
  now, naps = [1000.], [0]
  r.clock = lambda: now[0]
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)

  async def nap(s):
    now[0] += s
    naps[0] += 1
    r.status(NS(uptime=100, rate=50))
    if naps[0] > 30:
      raise asyncio.CancelledError
  r.sleep = nap
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  ops = [op for op, _ in r.board.sent]
  assert r.board.sent[0] == (b1.STREAM, 1) and ops.count(b1.STREAM) == 1 and r.streaming == b1.LOG
  assert ops.count(b1.SNAPSHOT) == (2 if phone else 0)                                    # 켤 때는 보드가 전체 값을 먼저 준다
  before = dict(r.car.seen)
  r.uptime, r.uptime_at = 100, now[0]
  r.frames([frame(0x414000, '00010000', 99_900)], False)
  assert r.tape.got == [(1, False)] and r.car.seen == before                              # 로그에만
  r.frames([frame(0x414000, '00010000', 99_900)], True)
  assert r.tape.got[-1] == (1, True) and r.locked() is True


def test_the_log_stream_waits_for_a_blink_and_yields_to_reverse(tmp_path):
  r, calm = make(tmp_path, onroad=True), [False]
  r.tape, r.streaming, r.calm = Tape(), None, lambda: calm[0]
  assert asyncio.run(r.drive_stream()) is False and not r.board.sent                      # 켜면 전체 값이 몰려오므로 깜빡이가 끝난 뒤에
  calm[0] = True
  assert asyncio.run(r.drive_stream()) is True and r.streaming == b1.LOG
  calm[0] = False
  assert asyncio.run(r.drive_stream()) is False and r.streaming == b1.LOG                 # 받던 것은 깜빡이는 동안에도 이어진다
  asyncio.run(r.follow_reverse(True))
  assert r.streaming is True and r.board.sent[-1] == (b1.STREAM, 1)                       # 후진 센서는 그 자리에서 풀어 쓴다
  assert asyncio.run(r.drive_stream()) is False and r.streaming is True
  calm[0] = True
  asyncio.run(r.follow_reverse(False))
  assert asyncio.run(r.drive_stream()) is True and r.streaming == b1.LOG
  r.tape.broken = True                                                                    # 남길 수 없으면 받지도 않는다
  assert asyncio.run(r.drive_stream()) is True and r.streaming is False and r.board.sent[-1] == (b1.STREAM, 0)


def test_nothing_is_logged_with_the_car_off(tmp_path):
  r = make(tmp_path)
  r.tape, r.streaming = Tape(), True
  r.frames([frame(0x414000, '00010000')], False)
  assert not r.tape.got and r.locked() is True




@pytest.mark.parametrize('car_name', ['CHEVROLET_EQUINOX', ''])
def test_unverified_car_sends_no_command_but_reads(tmp_path, car_name):
  r = make(tmp_path, OK)
  r.car_name = lambda: car_name
  acks, sent = do(r, 'DOOR_LOCK')
  assert sent == [] and acks[-1][0] == 'failed' and '주차 시험' in acks[-1][1]
  assert r.allowed('REFRESH') and not r.allowed('VEHICLE_START') and not r.allowed('WINDOW_OPEN')


def test_commands_switch_off_blocks_commands_not_reading(tmp_path):
  r = make(tmp_path, OK)
  r.commands = lambda: False
  acks, sent = do(r, 'DOOR_UNLOCK')
  assert sent == [] and acks[-1][0] == 'failed' and '차량 명령이 꺼져' in acks[-1][1]
  assert r.allowed('REFRESH')


def test_proximity_also_goes_through_allowlist(tmp_path):
  import shutil
  import tempfile
  short = tempfile.mkdtemp(dir='/tmp')
  path = short + '/s'

  async def go():
    r = make(tmp_path, OK)
    r.car_name = lambda: 'CHEVROLET_EQUINOX'   # 잠금 미확인 차종은 근접도어도 허용 목록에서 막힌다
    server = await r.serve(path)
    reader, writer = await asyncio.open_unix_connection(path)
    writer.write((json.dumps({'command': 'DOOR_LOCK'}) + '\n').encode())
    out = json.loads(await asyncio.wait_for(reader.read(), 3))
    writer.close()
    server.close()
    assert out['status'] == 'failed' and '주차 시험' in out['message'] and not r.board.sent
  try:
    asyncio.run(go())
  finally:
    shutil.rmtree(short)


def test_trailblazer_comfort_and_confirmed_locks():
  for car_name in ('CHEVROLET_TRAILBLAZER', 'CHEVROLET_TRAILBLAZER_CC'):
    # 열선·통풍·앞뒤 열선과 실차 확인된 문 잠금·해제. 시동·트렁크·창문은 계속 닫힘
    assert b1.allowed_commands(car_name) == frozenset((*b1.COMFORT, 'DOOR_LOCK', 'DOOR_UNLOCK'))
    assert not {'VEHICLE_START', 'VEHICLE_STOP', 'TRUNK_OPEN', 'WINDOW_OPEN'} & b1.allowed_commands(car_name)
  assert b1.COMFORT['DRIVER_HEAT_3'][:3] == (2, 0, 3) and b1.COMFORT['PASSENGER_VENT_2'][:3] == (2, 1, 5)
  assert b1.COMFORT['FRONT_DEFROST_ON'][:3] == (8, 1, 0) and b1.COMFORT['REAR_DEFROST_OFF'][:3] == (9, 0, 0)


class Seats:
  """The car's own seat module: reacts to the button edge like the Trailblazer did on 2027-01-02."""
  def __init__(self, r, modes=(0, 0), levels=(0, 0), dead=False, drop=0):
    self.r, self.modes, self.levels, self.dead, self.drop = r, list(modes), list(levels), dead, drop
    self.down, self.sent, self.pressed = 0, [], []
    r.board.send = self.send

  def state(self):
    return bytes([*self.modes, *({3: 0x3C, 2: 0x2C, 1: 0x24, 0: 0}[n] for n in self.levels)])

  async def send(self, op, body=b''):
    r = self.r
    if op == b1.SNAPSHOT:
      r.frames([NS(address=0x10722040, data=self.state(), extended=True, remote=False, board_ms=int((r.uptime + r.clock() - r.uptime_at) * 1000))], True)
    elif op == b1.CAR:
      r.reply(op, 0, '[tx] ARMED 15s')
    else:
      assert len(body) == 11 and body[0] == 0x7F and body[1:5] == (0x10724099).to_bytes(4, 'little') and body[5] == 1 and body[7:] == b'\1\0\0\0'
      bit = body[6]
      if bit == 0 and self.drop:
        self.drop -= 1
        return r.reply(op, 1, '[tx] RAW REFUSED cooldown id=0x10724099 len=1 sent=0')
      self.sent.append(bit)
      if bit and not self.down and not self.dead:
        seat, mode = {1: (0, 12), 4: (0, 9), 8: (1, 12), 0x20: (1, 9)}[bit]
        self.levels[seat] = 3 if self.modes[seat] != mode else self.levels[seat] - 1
        self.modes[seat] = mode if self.levels[seat] else 0
      self.down = bit
      r.reply(op, 0, '[tx] RAW OK req=ack id=0x10724099 len=1 sent=1')


def seats(tmp_path, **k):
  r = make(tmp_path, onroad=True)
  r.car_name, r.board.firmware = lambda: 'CHEVROLET_TRAILBLAZER', 'rx27-20270101'
  return r, Seats(r, **k)


@pytest.mark.parametrize('command, modes, levels, presses, after', [
  ('DRIVER_HEAT_3', (0, 0), (0, 0), [1], ([12, 0], [3, 0])),
  ('DRIVER_HEAT_1', (0, 0), (0, 0), [1, 1, 1], ([12, 0], [1, 0])),
  ('DRIVER_VENT_3', (12, 9), (1, 2), [4], ([9, 9], [3, 2])),
  ('DRIVER_HEAT_3', (12, 0), (2, 0), [1, 1, 1], ([12, 0], [3, 0])),
  ('PASSENGER_HEAT_2', (0, 0), (0, 0), [8, 8], ([0, 12], [0, 2])),
  ('PASSENGER_VENT_2', (0, 9), (0, 2), [], ([0, 9], [0, 2])),
  ('PASSENGER_SEAT_OFF', (12, 9), (3, 3), [0x20] * 3, ([12, 0], [3, 0])),
  ('DRIVER_SEAT_OFF', (12, 0), (1, 0), [1], ([0, 0], [0, 0])),
  ('DRIVER_SEAT_OFF', (0, 0), (0, 0), [], ([0, 0], [0, 0]))])
def test_seat_buttons_are_pressed_until_the_car_says_so(tmp_path, command, modes, levels, presses, after):
  r, c = seats(tmp_path, modes=modes, levels=levels)
  assert asyncio.run(r.outcome(command))[0] == 'done'
  assert c.sent == [x for p in presses for x in (p, 0)] and (c.modes, c.levels) == after and c.down == 0


def test_a_seat_that_does_not_react_is_not_called_done(tmp_path):
  r, c = seats(tmp_path, dead=True)
  status, message = asyncio.run(r.outcome('DRIVER_HEAT_3'))
  assert status == 'unknown' and '반응하지' in message and c.sent == [1, 0]


def test_the_button_is_let_go_even_when_refused_at_first(tmp_path):
  r, c = seats(tmp_path, drop=2)
  assert asyncio.run(r.outcome('DRIVER_HEAT_3'))[0] == 'done' and c.sent == [1, 0]
  r, c = seats(tmp_path, drop=9)
  status, message = asyncio.run(r.outcome('DRIVER_HEAT_3'))
  assert status == 'unknown' and '직접 한 번 눌러' in message


def test_seats_are_not_sent_to_an_older_board_or_without_a_state(tmp_path):
  r, c = seats(tmp_path)
  r.board.firmware = 'rx26-20270101'
  status, message = asyncio.run(r.outcome('DRIVER_HEAT_3'))
  assert status == 'failed' and 'rx27' in message and c.sent == []
  r, c = seats(tmp_path)
  r.uptime = None
  assert asyncio.run(r.outcome('DRIVER_HEAT_3'))[0] == 'failed' and c.sent == []


def test_comfort_command_goes_to_rx14_board(tmp_path):
  r = make(tmp_path)
  r.car_name = lambda: 'CHEVROLET_TRAILBLAZER'
  r.board.firmware = 'rx14-20261225'
  sent = []
  async def send(op, body=b''):
    sent.append((op, bytes(body)))
    if op == b1.CAR:
      r.reply(op, 0, '[tx] ARMED 15s')
    elif op == b1.OP_COMFORT:
      r.reply(op, 0, '[tx] REAR_DEFROST OK req=ack id=0x10380099 len=1 sent=1')
  r.board.send = send
  status, message = asyncio.run(r.outcome('REAR_DEFROST_ON'))
  assert status == 'done' and sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([9, 1, 0]))]
  r.board.firmware = 'rx13-20261225'
  status, message = asyncio.run(r.outcome('REAR_DEFROST_ON'))
  assert status == 'failed' and 'rx14' in message and len(sent) == 2   # 옛 보드에는 안 보낸다


def bench(tmp_path, name, answer, firmware='rx18-20261227', car='CHEVROLET_TRAILBLAZER', **change):
  r = make(tmp_path)
  r.car_name, r.board.firmware, sent = lambda: car, firmware, []
  for k, v in change.items():
    setattr(r, k, v)
  async def send(op, body=b''):
    sent.append((op, bytes(body)))
    r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else answer)
  r.board.send = send
  return asyncio.run(r.bench(name)), sent


@pytest.mark.parametrize('name, code, tag', [('lock', 1, 'LOCK'), ('unlock', 2, 'UNLOCK'), ('start', 3, 'RSON'), ('stop', 4, 'RSOFF')])
def test_bench_sends_one_request(tmp_path, name, code, tag):
  (status, _), sent = bench(tmp_path, name, f'[tx] {tag} OK bcm=yes id=0x1024E097 len=3 sent=2')
  assert status == 'done' and sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, code]))]


@pytest.mark.parametrize('answer, status, words', [
  ('[tx] RSON REFUSED door_open id=0x1024E097 len=3 sent=0', 'failed', '문이 열려'),
  ('[tx] RSON REFUSED gear_unknown id=0x1024E097 len=3 sent=0', 'failed', 'P인지'),
  ('[tx] RSON REFUSED low_power id=0x1024E097 len=3 sent=0', 'failed', '전압'),
  ('[tx] BENCH REFUSED bad_arg', 'failed', '거절'),
  ('[tx] REFUSED not_armed', 'failed', '거절'),
  ('[tx] RSON NO_REACTION id=0x1024E097 len=3 sent=2', 'unknown', '반응'),
  ('[tx] RSON ABORTED reason=request_no_ack id=0x1024E097 len=3', 'unknown', '전달')])
def test_bench_tells_what_happened(tmp_path, answer, status, words):
  told, sent = bench(tmp_path, 'start', answer)
  assert told[0] == status and words in told[1] and len(sent) == 2


@pytest.mark.parametrize('change', [{'firmware': 'rx17-20261226'}, {'firmware': 'tx24-20261224'}, {'car': 'CHEVROLET_TRAVERSE'}, {'car': ''},
                                    {'onroad': True}, {'onroad': None}, {'commands': lambda: False}])
def test_bench_sends_nothing_when_not_allowed(tmp_path, change):
  told, sent = bench(tmp_path, 'start', '', **change)
  assert told[0] == 'failed' and sent == []


def test_bench_long_start(tmp_path):
  ok, no = '[tx] RSON OK bcm=yes id=0x1024E097 len=3 sent=41', '[tx] RSON NO_REACTION id=0x1024E097 len=3 sent=41'
  (status, _), sent = bench(tmp_path, 'start_long', ok, firmware='rx22-20270101')
  assert status == 'done' and sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, 5]))]
  told, sent = bench(tmp_path, 'start_long', ok, firmware='rx21-20261228')
  assert told[0] == 'failed' and 'rx22' in told[1] and sent == []
  # 보드가 먼저 알린 차의 반응을 결과에 붙인다
  r = make(tmp_path)
  r.car_name, r.board.firmware = lambda: 'CHEVROLET_TRAILBLAZER', 'rx22-20270101'
  async def send(op, body=b''):
    for text in ['[tx] ARMED 15s'] if op == b1.CAR else ['[diag] start lock=2 power=0 asked=1 remote=0 engine=0', no]:
      r.reply(op, 0, text)
  r.board.send = send
  status, message = asyncio.run(r.bench('start_long'))
  assert status == 'unknown' and 'lock=2' in message and 'asked=1' in message
  assert 'start_long' not in b1.CONFIRMABLE and r.benched is None   # 이것으로는 앱이 열리지 않는다


def test_bench_tells_how_the_car_woke(tmp_path):
  for end, status in (('UNLOCK OK bcm=yes', 'done'), ('UNLOCK REFUSED no_power_signal', 'failed')):
    r = make(tmp_path)
    r.car_name, r.board.firmware = lambda: 'CHEVROLET_TRAILBLAZER', 'rx23-20270101'
    async def send(op, body=b'', end=end):
      for text in ['[tx] ARMED 15s'] if op == b1.CAR else ['[diag] wake rounds=1 frames=83 ms=5700', f'[tx] {end} id=0x1024E097 len=3 sent=2']:
        r.reply(op, 0, text)
    r.board.send = send
    told = asyncio.run(r.bench('unlock'))
    assert told[0] == status and 'frames=83' in told[1]


def test_start_stays_closed_lock_is_open_to_the_app(tmp_path):
  # 트레일블레이저: 시동·끄기는 앱·근접·웹 어디에도 안 연다. 문 잠금·해제는 실차 확인되어 연다(2026-12-27).
  for car in b1.BENCH_CARS:
    assert not {'VEHICLE_START', 'VEHICLE_STOP'} & b1.allowed_commands(car)
    assert {'DOOR_LOCK', 'DOOR_UNLOCK'} <= b1.allowed_commands(car)


def frameapp(tmp_path, answer, car='CHEVROLET_TRAILBLAZER', firmware='rx18-20261227', cloud=None, **change):
  r = make(tmp_path, cloud=cloud)
  r.car_name, r.board.firmware, sent = lambda: car, firmware, []
  for k, v in change.items():
    setattr(r, k, v)
  async def send(op, body=b''):
    sent.append((op, bytes(body)))
    r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else answer)
  r.board.send = send
  return r, sent


@pytest.mark.parametrize('command, code, tag, done', [('DOOR_LOCK', 1, 'LOCK', '차 문을 잠갔습니다'),
                                                      ('DOOR_UNLOCK', 2, 'UNLOCK', '차 문 잠금을 풀었습니다')])
def test_app_lock_on_trailblazer_uses_confirmed_frame(tmp_path, command, code, tag, done):
  r, sent = frameapp(tmp_path, f'[tx] {tag} OK bcm=yes id=0x1024E097 len=3 sent=2')
  asyncio.run(r.ordered(command, 'x' * 12))
  assert r.cloud.acks()[-1] == ('done', done)
  assert sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, code]))]   # 시동 시험과 같은 확정 프레임


def test_proximity_unlock_on_trailblazer_uses_confirmed_frame(tmp_path):
  r, sent = frameapp(tmp_path, '[tx] UNLOCK OK bcm=yes id=0x1024E097 len=3 sent=2')
  status, _ = asyncio.run(r.outcome('DOOR_UNLOCK'))   # 근접 도어가 타는 길
  assert status == 'done' and sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, 2]))]


@pytest.mark.parametrize('command', ['VEHICLE_START', 'VEHICLE_STOP'])
def test_app_start_stays_blocked_on_trailblazer(tmp_path, command):
  r, sent = frameapp(tmp_path, '')
  asyncio.run(r.ordered(command, 'x' * 12))
  assert [s for s, _ in r.cloud.acks()] == ['failed'] and sent == []   # 허락 요청도 안 간다


def _socket_car(tmp_path, r, sent, payload):
  import shutil
  import tempfile
  short = tempfile.mkdtemp(dir='/tmp')

  async def go():
    server = await r.serve(short + '/s')
    reader, writer = await asyncio.open_unix_connection(short + '/s')
    writer.write((json.dumps(payload) + '\n').encode())
    out = json.loads(await asyncio.wait_for(reader.readline(), 3))
    writer.close()
    server.close()
    return out
  try:
    return asyncio.run(go()), sent
  finally:
    shutil.rmtree(short)


@pytest.mark.parametrize('command, code, tag', [('DOOR_LOCK', 1, 'LOCK'), ('DOOR_UNLOCK', 2, 'UNLOCK')])
def test_web_car_lock_over_the_socket(tmp_path, command, code, tag):
  r, sent = frameapp(tmp_path, f'[tx] {tag} OK bcm=yes id=0x1024E097 len=3 sent=2')
  out, sent = _socket_car(tmp_path, r, sent, {'ask': 'car', 'command': command})
  assert out['status'] == 'done'
  assert sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, code]))]


@pytest.mark.parametrize('command', ['VEHICLE_START', 'VEHICLE_STOP', 'TRUNK_OPEN', 'open', None])
def test_web_car_sends_nothing_unconfirmed(tmp_path, command):
  r, sent = frameapp(tmp_path, '')
  out, sent = _socket_car(tmp_path, r, sent, {'ask': 'car', 'command': command})
  assert out['status'] == 'failed' and sent == []   # 확인하지 않은 차의 시동, 트렁크·엉뚱한 명령은 웹 car 통로로 안 나간다


def test_web_car_start_after_the_owner_confirmed_it(tmp_path):
  for command, codes in (('VEHICLE_START', [1, 3]), ('VEHICLE_STOP', [4])):
    r, sent = trail(tmp_path)
    for c in ('VEHICLE_START', 'VEHICLE_STOP'):
      r.verified.add('CHEVROLET_TRAILBLAZER', c)

    async def send(op, body=b'', r=r, sent=sent):
      sent.append(body[-1])
      r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else {1: LOCKS, 3: STARTS, 4: '[tx] RSOFF OK bcm=yes'}[body[1]])
    r.board.send = send
    beat(r)
    out, sent = _socket_car(tmp_path, r, sent, {'ask': 'car', 'command': command})
    assert out['status'] == 'done' and [c for c in sent if c != 0x80] == codes


def test_app_lock_refusal_reads_the_board_reason(tmp_path):
  r, sent = frameapp(tmp_path, '[tx] LOCK REFUSED ignition_on id=0x1024E097 len=3 sent=0')
  asyncio.run(r.ordered('DOOR_LOCK', 'x' * 12))
  assert r.cloud.acks()[-1] == ('failed', '차 전원이 켜져 있어 보내지 않았습니다')
  assert sent == [(b1.CAR, b'\x80'), (b1.OP_COMFORT, bytes([0x7E, 1]))]


def test_bench_command_line(tmp_path, capsys, monkeypatch):
  from openpilot.selfdrive.carrot import b1_bench
  asked = []
  monkeypatch.setattr(b1_bench, 'ask', lambda name, path: asked.append(name) or {'status': 'done', 'message': 'ok'})
  assert b1_bench.main(['x']) == 2 and b1_bench.main(['x', 'open']) == 2
  assert b1_bench.main(['x', 'start'], read=lambda _: 'y') == 1 and asked == []
  assert b1_bench.main(['x', 'start'], read=lambda _: 'start') == 0 and b1_bench.main(['x', 'lock']) == 0 and asked == ['start', 'lock']


@pytest.mark.parametrize('name, status', [('lock', 'done'), ('open', 'failed'), (None, 'failed')])
def test_bench_over_the_socket(tmp_path, name, status):
  import shutil
  import tempfile
  from openpilot.selfdrive.carrot import b1_bench
  short = tempfile.mkdtemp(dir='/tmp')

  async def go():
    r = make(tmp_path)
    r.car_name, r.board.firmware = lambda: 'CHEVROLET_TRAILBLAZER', 'rx18-20261227'
    async def send(op, body=b''):
      r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else '[tx] LOCK OK bcm=yes id=0x1024E097 len=3 sent=2')
    r.board.send = send
    server = await r.serve(short + '/s')
    answer = await asyncio.to_thread(b1_bench.ask, name, short + '/s')
    server.close()
    assert answer['status'] == status
  try:
    asyncio.run(go())
  finally:
    shutil.rmtree(short)


# ── 주차 시험으로 하나씩 여는 것 (2026-12-30) ──
def trail(tmp_path, answer='', firmware='rx21-20261228', dongles=()):
  r = make(tmp_path, dongles=dongles)
  r.car_name, r.board.firmware, sent = lambda: 'CHEVROLET_TRAILBLAZER', firmware, []
  async def send(op, body=b''):
    sent.append((op, bytes(body)))
    r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else answer)
  r.board.send = send
  return r, sent


def test_bench_moves_are_short_and_open_only_after_the_owner_saw_them(tmp_path, monkeypatch):
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)
  d, p = dongle(AE3B0F01010101='EE3B')
  r, sent = trail(tmp_path, dongles=[d])
  start = d.clock()
  assert asyncio.run(r.bench('window_open'))[0] == 'done' and sent == []
  assert p.sent.count('AE3B0F01010101') == 1 and p.sent[-3:] == ['20', '2290E01', 'close'] and d.clock() - start < 5
  assert not r.allowed('WINDOW_OPEN')                                                     # 보기 전에는 닫혀 있다
  assert r.confirm('window_close')[0] == 'failed' and not r.allowed('WINDOW_CLOSE')
  assert r.confirm('window_open')[0] == 'failed'                                          # 어긋난 확인은 시험도 지운다
  r.benched = 'window_open', 'CHEVROLET_TRAILBLAZER', r.clock()
  assert r.confirm('window_open')[0] == 'done' and r.allowed('WINDOW_OPEN') and not r.allowed('WINDOW_CLOSE')
  again, _ = trail(tmp_path)
  assert again.allowed('WINDOW_OPEN')                                                     # 다시 켜도 남는다
  again.commands = lambda: False
  assert not again.allowed('WINDOW_OPEN')
  again.commands, again.car_name = lambda: True, lambda: 'CHEVROLET_EQUINOX'
  assert not again.allowed('WINDOW_OPEN')                                                 # 다른 차에는 열리지 않는다
  assert r.close_all()[0] == 'done' and not r.allowed('WINDOW_OPEN') and r.allowed('DOOR_LOCK')


def test_bench_move_waits_for_the_lamps_and_the_ignition(tmp_path, monkeypatch):
  d, p = dongle()
  r, _ = trail(tmp_path, dongles=[d])
  monkeypatch.setattr(b1, 'lamps_state', lambda: 'linked')
  assert asyncio.run(r.bench('horn'))[0] == 'failed'
  monkeypatch.setattr(b1, 'lamps_state', lambda: None)
  r.onroad = True
  assert asyncio.run(r.bench('horn'))[0] == 'failed' and r.confirm('horn')[0] == 'failed' and not p.sent[len(Dongle.SETUP):]


def test_an_old_or_refused_test_opens_nothing(tmp_path):
  r, _ = trail(tmp_path, '[tx] RSOFF REFUSED moving id=0x1024E097 len=3 sent=0')
  assert asyncio.run(r.bench('stop'))[0] == 'failed' and r.confirm('stop')[0] == 'failed'
  r.benched = 'stop', 'CHEVROLET_TRAILBLAZER', r.clock() - b1.CONFIRM_S - 1
  assert r.confirm('stop')[0] == 'failed' and not r.allowed('VEHICLE_STOP')


def test_remote_start_opens_after_stop_too(tmp_path):
  r, sent = trail(tmp_path, '[tx] RSON OK bcm=yes id=0x1024E097 len=3 sent=2')
  assert asyncio.run(r.bench('start'))[0] == 'done' and 'stop' in r.confirm('start')[1]
  assert not r.allowed('VEHICLE_START')
  r.benched = 'stop', 'CHEVROLET_TRAILBLAZER', r.clock()
  assert r.confirm('stop')[0] == 'done' and r.allowed('VEHICLE_START') and r.allowed('VEHICLE_STOP')
  assert not r.can_wake()                                                                 # 깨우기에는 쓰지 않는다
  del sent[:]
  r.onroad = True
  assert asyncio.run(r.outcome('VEHICLE_START'))[0] == 'failed' and sent == []


def beat(r, n=8, age=0.):
  r.beats = [r.clock() - age - i for i in range(n)][::-1]


def open_start(tmp_path, answer=None):
  r, _ = trail(tmp_path)
  for command in ('VEHICLE_START', 'VEHICLE_STOP'):
    r.verified.add('CHEVROLET_TRAILBLAZER', command)
  sent = []

  async def send(op, body=b''):
    if op != b1.CAR:
      sent.append(body[1])
    r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else {1: LOCKS, 3: STARTS, 4: '[tx] RSOFF OK bcm=yes id=0x1024E097'}[body[1]])
    if op != b1.CAR and answer:
      answer(r, body[1])
  r.board.send = send
  return r, sent


@pytest.mark.parametrize('n, age', [(0, 0), (7, 0), (8, 4), (8, -60)])
def test_start_is_not_sent_over_a_shaky_board_link(tmp_path, n, age):
  r, sent = open_start(tmp_path)
  beat(r, n, age)
  told = asyncio.run(r.outcome('VEHICLE_START'))
  assert told[0] == 'failed' and '불안' in told[1] and sent == [] and not r.watching()


def test_link_that_dies_while_locking_stops_the_start(tmp_path):
  r, sent = open_start(tmp_path, lambda r, code: r.beats.clear())
  beat(r)
  told = asyncio.run(r.outcome('VEHICLE_START'))
  assert told[0] == 'failed' and '불안' in told[1] and sent == [1] and not r.watching()


def test_status_beats_make_the_link_steady_and_a_drop_clears_them(tmp_path):
  r, _ = trail(tmp_path)
  now = [1000.]
  r.clock, r.beats = lambda: now[0], []
  for _ in range(8):
    assert not r.steady()
    now[0] += 1
    r.status(NS(uptime=now[0], rate=0))
  assert r.steady()
  r.lost()
  assert not r.steady()


def test_stop_waits_for_the_command_before_it_and_cancels_a_start_not_sent_yet(tmp_path):
  async def go(at):
    r, sent = open_start(tmp_path)
    beat(r)
    stop, real = [], r.board.send

    async def send(op, body=b''):
      if op != b1.CAR and body[1] == at:
        stop.append(asyncio.ensure_future(r.outcome('VEHICLE_STOP')))
        await asyncio.sleep(0)
      await real(op, body)
    r.board.send = send
    return await r.outcome('VEHICLE_START'), await stop[0], sent, r.watching()
  start, stop, sent, _ = asyncio.run(go(1))
  assert start[0] == 'failed' and '끄기' in start[1] and stop[0] == 'done' and sent == [1, 4]
  start, stop, sent, watching = asyncio.run(go(3))
  assert start[0] == 'done' and stop[0] == 'done' and sent == [1, 3, 4] and watching


LOCKS, STARTS = '[tx] LOCK OK bcm=yes id=0x1024E097', '[tx] RSON OK bcm=yes id=0x1024E097'
SILENT = '[tx] LOCK NO_REACTION id=0x1024E097'


@pytest.mark.parametrize('lock, start, locked, status, words, codes', [
  (LOCKS, STARTS, False, 'done', '걸었', [1, 3]),
  (SILENT, STARTS, True, 'done', '걸었', [1, 3]),                                # 이미 잠긴 차
  (SILENT, STARTS, False, 'failed', '잠겼는지', [1]),
  (SILENT, STARTS, None, 'failed', '잠겼는지', [1]),
  ('[tx] LOCK ABORTED reason=request_no_ack', STARTS, True, 'failed', '잠겼는지', [1]),
  ('[tx] LOCK REFUSED moving id=0x1024E097', STARTS, True, 'failed', '', [1]),
  (LOCKS, '[tx] RSON REFUSED door_open id=0x1024E097', False, 'failed', '문이 열려 있어 보내지 않았습니다 (문은 잠갔습니다)', [1, 3]),
  (LOCKS, '[tx] RSON NO_REACTION id=0x1024E097', False, 'unknown', '(문은 잠갔습니다)', [1, 3])])
def test_app_start_locks_the_doors_first(tmp_path, lock, start, locked, status, words, codes):
  r, sent = trail(tmp_path)
  for command in ('VEHICLE_START', 'VEHICLE_STOP'):
    r.verified.add('CHEVROLET_TRAILBLAZER', command)
  slept = []

  async def send(op, body=b''):
    sent.append(body[-1])
    r.reply(op, 0, '[tx] ARMED 15s' if op == b1.CAR else {1: lock, 3: start}[body[1]])

  async def sleep(seconds):
    slept.append((seconds, list(sent)))
  r.board.send, r.sleep, r.locked = send, sleep, lambda: locked
  beat(r)
  told = asyncio.run(r.outcome('VEHICLE_START'))
  assert told[0] == status and words in told[1]
  assert [c for c in sent if c != 0x80] == codes
  assert codes == [1] or (b1.LOCK_TO_START_S, [0x80, 1]) in slept                 # 보드가 쉬는 3초를 넘긴 뒤에 시동을 보낸다


@pytest.mark.parametrize('name', ['trunk_open', 'trunk_close'])
def test_trunk_is_not_sent_to_a_board_that_does_not_know_it(tmp_path, name):
  r, sent = trail(tmp_path)
  status, message = asyncio.run(r.bench(name))
  assert status == 'failed' and 'rx28' in message and sent == []


def test_bench_comfort_goes_the_way_of_the_app(tmp_path):
  r, c = seats(tmp_path)
  assert asyncio.run(r.bench('driver_heat'))[0] == 'done' and c.levels == [1, 0]
  assert r.confirm('driver_heat')[0] == 'failed'


@pytest.mark.parametrize('text', ['', '[]', '{"CHEVROLET_TRAILBLAZER": 3}', '{"CHEVROLET_TRAILBLAZER": ["TRUNK", "DOOR_LOCK", "REFRESH"]}'])
def test_a_strange_record_opens_nothing(tmp_path, text):
  (tmp_path / 'verified.json').write_text(text)
  assert b1.Verified(tmp_path / 'verified.json').commands('CHEVROLET_TRAILBLAZER') == set()


def test_bench_command_line_asks_before_and_after(monkeypatch):
  from openpilot.selfdrive.carrot import b1_bench
  sent = []
  monkeypatch.setattr(b1_bench, 'send', lambda payload, path=None: sent.append(payload) or {'status': 'done', 'message': 'ok'})
  says = iter(['window_open', 'y'])
  assert b1_bench.main(['x', 'window_open'], read=lambda _: next(says)) == 0
  assert sent == [{'ask': 'bench', 'name': 'window_open'}, {'ask': 'bench_confirm', 'name': 'window_open'}]
  del sent[:]
  assert b1_bench.main(['x', 'window_open'], read=lambda _: 'n') == 1 and sent == []
  assert b1_bench.main(['x', 'horn'], read=lambda _: 'n') == 0 and sent == [{'ask': 'bench', 'name': 'horn'}]


def test_the_whole_bench_over_the_socket(tmp_path):
  import shutil
  import tempfile
  from openpilot.selfdrive.carrot import b1_bench
  short = tempfile.mkdtemp(dir='/tmp')

  async def go():
    r, _ = trail(tmp_path, '[tx] RSOFF OK bcm=yes id=0x1024E097 len=3 sent=2')
    server = await r.serve(short + '/s')
    assert await asyncio.to_thread(b1_bench.main, ['x', 'stop'], lambda _: 'y', short + '/s') == 0
    assert r.allowed('VEHICLE_STOP')
    assert await asyncio.to_thread(b1_bench.main, ['x', 'close'], lambda _: 'y', short + '/s') == 0
    assert not r.allowed('VEHICLE_STOP')
    server.close()
  try:
    asyncio.run(go())
  finally:
    shutil.rmtree(short)
