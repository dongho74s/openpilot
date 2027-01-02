"""The chosen phone walking up to the parked car unlocks it once; a false opening is locked again."""
import asyncio
import errno
import json
import struct
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_near as near, b1_near_link as link

PLACES = {d: i for i, d in enumerate(near.OPENINGS)}
MAC = 'AA:BB:CC:DD:EE:FF'


def feed(approach, *steps):
  return [approach.take(line, t) for t, line in steps]


def gone(start=0, until=200):
  return [(t, 'away') for t in range(start, until, 9)]


def test_a_phone_that_left_and_comes_close_opens_once():
  a = near.Approach(-20)
  assert not any(feed(a, *gone()))
  assert feed(a, *[(210 + i, f'rssi {v}') for i, v in enumerate((-28, -19, -15, -3, -3, -3, -3, -3))]) == [False] * 4 + [True] + [False] * 3


def test_a_missed_reading_does_not_hide_that_the_phone_left():
  a = near.Approach(-20)
  feed(a, *[(t, 'error [Errno 115] Operation now in progress' if t % 90 == 81 else 'away') for t in range(0, 200, 9)])
  assert a.armed


@pytest.mark.parametrize("before", [
  [],                                                   # the phone was at the car when this started
  gone(until=20),                                       # one or two missed calls
  gone(until=110),                                      # the flat above the car, 2027-01-01 19:08 and 21:00
  [(0, 'away'), (9, 'away'), (200, 'away')],            # nothing was measured in between
  [*gone(until=100), (150, 'error x'), (200, 'away')],  # a Bluetooth fault is not absence
  [*gone(until=100), (105, 'error [Errno 111] Connection refused'), *gone(110, 200)],   # it answered, so it is here
  [*gone(until=100), (105, 'error [Errno 103] Software caused connection abort'), *gone(110, 200)],
])
def test_a_phone_that_did_not_leave_does_not_open(before):
  a = near.Approach(-20)
  feed(a, *before)
  assert not any(feed(a, *[(270 + i, 'rssi 0') for i in range(9)]))


def test_one_jump_is_not_enough():
  a = near.Approach(-20)
  feed(a, *gone())
  assert a.armed
  assert not any(feed(a, *[(210 + i, f'rssi {v}') for i, v in enumerate((-28, -5, -5, -28, -28, -5, -5, -5, -28))]))


# 2027-01-02 22:29 실측: 차 앞에서 25~30m 떨어진 3층 집까지 걸어간 1초마다의 세기 (값, 몇 번)
WALK = [(-6, 4), (-8, 2), (-6, 8), (-8, 5), (-18, 1), (-23, 3), (-17, 3), (-15, 2), (-16, 4), (-15, 2), (-24, 2), (-27, 2), (-25, 3), (-27, 2),
        (-20, 3), (-19, 3), (-20, 3), (-17, 4), (-25, 2), (-21, 2), (-15, 2), (-17, 2), (-19, 4), (-28, 3), (-32, 3), (-33, 2), (-34, 3),
        (-33, 2), (-31, 2), (-28, 2), (-27, 2), (-26, 2), (-33, 2), (-34, 2), (-38, 2), (-34, 3), (-25, 2), (-21, 2), (-15, 2), (-28, 6),
        (-29, 3), (-20, 2), (-25, 2), (-29, 2), (-27, 3), (-29, 1), (-20, 2), (-27, 2), (-30, 3), (-32, 5), (-34, 1), (-32, 2), (-35, 3),
        (-33, 2), (-32, 4), (-36, 3), (-32, 2), (-36, 5), (-35, 3), (-34, 1), (-32, 2), (-33, 3), (-34, 2), (-31, 3), (-34, 2)]


def walk(pairs, start=0):
  return [(start + i, f'rssi {v}') for i, v in enumerate(v for v, n in pairs for _ in range(n))]


def test_walking_from_the_car_to_the_flat_and_staying_there_opens_nothing():
  a = near.Approach(near.LEVELS['mid'])
  assert not any(feed(a, *walk(WALK), *walk(WALK[46:] * 20, 1000)))
  assert a.armed                                        # the link never broke, yet the phone left


def test_coming_back_from_the_flat_opens_once_at_the_car():
  a = near.Approach(near.LEVELS['mid'])
  feed(a, *walk(WALK[46:] * 6))
  assert a.armed
  back = walk(WALK[::-1], 1000)
  opened = [i for i, x in enumerate(feed(a, *back)) if x]
  assert len(opened) == 1 and len(back) - opened[0] <= 19   # within the last seconds, at the door


class Car:
  def __init__(self, locked=True, opens_at=None, stale_open=False, unlock='done'):
    self.now, self.sent, self.notes, self.onroad = 100., [], [], False
    self.was, self.opens_at, self.stale_open, self.unlock, self.on = locked, opens_at, stale_open, unlock, True
    self.car = self
    self.near = near.Near(self, lambda s: None, PLACES, clock=self.clock, sleep=self.sleep, journal=self.notes.append)

  @property
  def seen(self):
    return dict.fromkeys(PLACES.values(), (50. if self.stale_open else self.now, b''))

  def flag(self, name):
    return name == 'doorFrontLeft' and (self.stale_open or self.opens_at is not None and self.now >= self.opens_at)

  def clock(self):
    return self.now

  async def sleep(self, s):
    self.now += s

  def phone(self):
    return self.on

  def locked(self):
    return self.was

  def asks(self, command, who):
    assert who == 'near'

  def begin(self, work):
    return work

  async def outcome(self, command):
    self.sent.append(command)
    return (self.unlock if command == 'DOOR_UNLOCK' else 'done'), ''

  def come(self, mode='open'):
    a = near.Approach(-20)
    a.armed = True

    async def go():
      for line in ('rssi -5',) * near.HOLD:
        await self.near.heard(line, a, mode)
    asyncio.run(go())


def test_someone_gets_in():
  c = Car(opens_at=110)
  c.come()
  assert c.sent == ['DOOR_UNLOCK']


@pytest.mark.parametrize("stale", [False, True])
def test_nobody_gets_in(stale):
  c = Car(stale_open=stale)
  c.come()
  assert c.sent == ['DOOR_UNLOCK', 'DOOR_LOCK']
  assert c.now >= 100 + near.RELOCK_S


def test_a_car_left_unlocked_is_not_locked():
  c = Car(locked=False)
  c.come()
  assert c.sent == ['DOOR_UNLOCK']


def test_an_unsent_unlock_is_not_followed_by_a_lock():
  c = Car(unlock='failed')
  c.come()
  assert c.sent == ['DOOR_UNLOCK']


def test_log_mode_and_switched_off_state_send_nothing():
  c = Car()
  c.come('log')
  c.on = False
  c.come()
  assert c.sent == []


def test_rests_after_three_false_openings():
  c = Car()
  for _ in range(5):
    c.come()
  assert c.sent == ['DOOR_UNLOCK', 'DOOR_LOCK'] * near.GHOSTS


def test_follow_stops_when_the_engine_starts(monkeypatch):
  c = Car(opens_at=100)
  config = (MAC, 'open', -20)
  c.near.config = lambda: config
  c.updater = None
  asked = []

  async def made(*args, **kw):
    asked.append(args)
    out = asyncio.StreamReader()
    out.feed_data(b'rssi -5\nrssi -5\n')

    def close():
      asked.append('closed')

    async def wait():
      return 0
    return NS(stdout=out, stdin=NS(close=close), wait=wait)
  monkeypatch.setattr(near.asyncio, 'create_subprocess_exec', made)

  async def go():
    task = asyncio.create_task(c.near.follow(config))
    await asyncio.sleep(.1)
    c.onroad = True
    await asyncio.wait_for(task, 3)
  asyncio.run(go())
  assert asked[0][:2] == ('sudo', '-n') and asked[0][-1] == MAC and asked[-1] == 'closed'
  assert c.sent == []   # it was at the car all along


def test_settings(tmp_path, monkeypatch, capsys):
  monkeypatch.setattr(near, 'CONFIG', str(tmp_path / 'near.json'))
  monkeypatch.setattr(near, 'JOURNAL', str(tmp_path / 'near.log'))
  monkeypatch.setattr(near, 'NAVI_PHONE', str(tmp_path / 'phone.json'))
  listed = f'Device {MAC} My S24 Ultra\nDevice 11:22:33:44:55:66 My S21 Ultra\n'
  monkeypatch.setattr(near.phones, '__defaults__', (lambda *a, **k: NS(stdout=listed),))
  (tmp_path / 'phone.json').write_text('{"peer": "11:22:33:44:55:66"}')
  assert near.load() is None
  assert near.main(['on', 'Ultra']) == 1 and near.main(['on', 's21']) == 1 and near.load() is None
  assert near.main(['log', 'S24']) == 0 and near.load() == (MAC, 'log', -14)
  assert near.main(['on', 'S24', 'near']) == 0 and near.load() == (MAC, 'open', -10)
  near.note('x')
  assert near.main([]) == 0 and ' x' in capsys.readouterr().out
  assert near.main(['off']) == 0 and near.load() is None
  (tmp_path / 'near.json').write_text(json.dumps({'phone': '; reboot', 'mode': 'open', 'level': 'mid'}))
  assert near.load() is None


def reply(value=-12, status=0, event=1, op=link.GET_CONN_INFO):
  return struct.pack('<HHHHB', event, 0, 13, op, status) + link.raw(MAC) + b'\0' + struct.pack('bbb', value, 4, 4)


def test_reading_the_kernel_reply():
  assert link.conn_info(reply()) == (True, -12)
  assert link.conn_info(reply(127)) == link.conn_info(reply(status=2)) == (True, None)
  assert link.conn_info(reply(op=5)) == link.conn_info(b'\x0b\0') == (False, None)


@pytest.mark.parametrize("info,ok", [(' Paired: yes\n', True), (' Paired: yes\n Bonded: no\n', False), (' Paired: no\n', False), ('', False)])
def test_only_a_bonded_phone_is_called(info, ok):
  assert link.bonded(info) is ok


def test_only_an_unanswered_call_means_away():
  said, steps = [], [OSError(errno.EHOSTDOWN, 'x'), OSError(errno.EHOSTUNREACH, 'no radio'), PermissionError('not bonded')]

  def connect():
    raise steps.pop(0)
  link.watch(NS(connect=connect), said.append, lambda s: bool(steps))
  assert said[0] == 'away' and all(s.startswith('error') for s in said[1:]) and len(said) == 3
