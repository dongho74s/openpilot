"""b1_parked: 어두울 때 트렁크를 열면 켜는 후진등과, 열쇠 잠금 단추 두 번. 켜지면 안 되는 때와 꼭 꺼져야 하는 때를 주로 본다."""
import asyncio
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import b1_parked as pk, b1_remote as b1, obd_control as oc
from openpilot.selfdrive.carrot.b1_remote import Dongle, NotSent
from openpilot.selfdrive.carrot.tests.test_b1_remote import dongle, frame, make

NIGHT, DAY = '0000000401', '0008000801'   # 12/23 02:15 트렁크를 열고 3초 뒤, 12/22 13:33 낮
ON, BACK = Dongle.LOAD, Dongle.LAMPS_BACK


# ── 언제 켜나 ──
def light(tmp_path, on=True):
  now = [1000.]
  w = pk.LoadLight(lambda: on, lambda: now[0], str(tmp_path / 'ask'), lambda: now[0])
  return w, now


def test_only_a_trunk_opened_in_the_dark(tmp_path):
  w, now = light(tmp_path)
  w.see((1000, 0), (1000, 1))
  assert not w.wanted()
  w.see((1000, 1), (1000, 1))
  assert w.wanted()
  now[0] += pk.LOAD_LIGHT_S - 1
  assert w.wanted()
  now[0] += 1
  assert not w.wanted()                       # 열어 둔 채여도 5분 뒤에는 끈다
  w.see((now[0], 1), (now[0], 1))
  assert not w.wanted()                       # 닫았다 다시 열어야 켠다
  w.see((now[0], 0), (now[0], 1))
  w.see((now[0], 1), (now[0], 1))
  assert w.wanted()


def test_five_minutes_even_when_the_clock_is_set_back(tmp_path):
  wall, mono = [1000.], [50.]
  w = pk.LoadLight(lambda: True, lambda: wall[0], str(tmp_path / 'ask'), lambda: mono[0])
  w.see((1000, 0), (1000, 1))
  w.see((1000, 1), (1000, 1))
  wall[0], mono[0] = -9e5, 50 + pk.LOAD_LIGHT_S - 1
  assert w.wanted()
  mono[0] += 1
  assert not w.wanted()


def test_not_by_day_not_when_off_and_not_on_an_old_value(tmp_path):
  for on, dark in ((True, (1000, 2)), (False, (1000, 1)), (True, None), (True, (980, 1))):
    w, _ = light(tmp_path, on)
    w.see((1000, 0), dark)
    w.see((1000, 1), dark)
    assert not w.wanted(), (on, dark)


def test_the_light_value_may_come_after_the_trunk(tmp_path):
  w, now = light(tmp_path)
  w.see((1000, 0), (100, 1))                  # 오래 자던 차. 앞 값은 몇 시간 전 것이다
  w.see((1000, 1), (100, 1))
  assert not w.wanted()
  now[0] += 3
  w.see((1000, 1), (1003, 1))
  assert w.wanted()
  w.see((1000, 1), (1006, 2))                 # 지나가는 차의 불빛
  assert w.wanted()


def test_a_trunk_already_open_when_first_heard(tmp_path):
  w, _ = light(tmp_path)
  w.see((1000, 1), (1000, 1))
  assert not w.wanted()                       # 언제 연 것인지 모른다
  w, now = light(tmp_path)
  w.see((1000, 0), (1000, 1))
  now[0] += 3600
  w.see((1001, 1), (now[0], 1))               # 보드에 다시 붙어 들은 한 시간 전의 열림
  assert not w.wanted()
  w.see(None, None)
  assert not w.wanted()


def test_asks_the_lamp_control_only_with_the_ignition_on(tmp_path):
  w, now = light(tmp_path)
  ask = tmp_path / 'ask'
  w.see((1000, 0), (1000, 1))
  w.see((1000, 1), (1000, 1))
  w.ask(False)
  assert not ask.exists()
  w.ask(True)
  assert pk.fresh(ask, 5, lambda: 1004) and not pk.fresh(ask, 5, lambda: 1006) and not pk.fresh(ask, 5, lambda: 999)
  w.see((1000, 0), (1000, 1))
  w.ask(True)
  assert not ask.exists()


# ── 열쇠 단추 ──
def press(k, *times, data='0102', onroad=False, snapshot=False):
  for ms in times:
    k.take([frame(0x718000, data, ms)], snapshot, onroad)


@pytest.mark.parametrize('times, asked', [
  ((0,), 0), ((0, 1200), 1), ((0, 3000), 1), ((0, 3100), 0), ((0, 100), 0), ((0, 100, 1200), 1),
  ((0, 1000, 2000), 1), ((0, 1000, 2000, 3000), 2), ((5000, 200), 0), ((5000, 200, 1200), 1)])   # 뒤로 간 시계는 보드가 다시 켜진 것
def test_lock_twice(tmp_path, times, asked):
  path, said = tmp_path / 'photo', []
  k = pk.KeyPresses(lambda: True, said.append, str(path), lambda: 50.)
  press(k, *times)
  assert path.exists() == bool(asked) and sum('두 번' in s for s in said) == asked


def test_what_is_not_two_lock_presses(tmp_path):
  path = tmp_path / 'photo'
  k = pk.KeyPresses(lambda: True, path=str(path))
  press(k, 0, 1000, data='0106')              # 열림 두 번
  press(k, 5000)
  press(k, 5500, data='0106')
  press(k, 6000)                              # 잠금, 열림, 잠금
  press(k, 10000, 11000, onroad=True)
  press(k, 20000, 21000, snapshot=True)       # 보드가 기억하던 값
  press(k, 30000)
  press(k, 31000, data='0082')                # 다른 열쇠
  assert not path.exists()
  off = pk.KeyPresses(lambda: False, path=str(path))
  press(off, 0, 1000)
  assert not path.exists()


def test_a_photo_ask_is_taken_once_and_not_late(tmp_path):
  path = tmp_path / 'photo'
  pk.write(str(path), {'mono': 100})
  assert pk.take_photo_ask(path, lambda: 130) and not pk.take_photo_ask(path, lambda: 131)
  pk.write(str(path), {'mono': 100})
  assert not pk.take_photo_ask(path, lambda: 161) and not path.exists()
  path.write_text('broken')
  assert not pk.take_photo_ask(path, lambda: 1)


# ── 동글 ──
def test_the_lamp_is_kept_lit_and_handed_back():
  d, p = dongle(**{ON: 'EE2A', BACK: 'EE00'})
  assert d.light(lambda: p.sent.count(ON) < 3)
  assert p.sent.count(ON) == 3 and p.sent.count('3E') == 2 and d.lamps_back() and p.sent[-1] == BACK


def test_a_module_that_refuses_is_left_alone():
  d, p = dongle(**{ON: '7FAE22'})
  assert d.light(lambda: True) is False and p.sent.count(ON) == 3
  d, p = dongle(**{ON: ['7FAE78'] * 5 + ['EE2A'] * 50})
  assert d.light(lambda: p.sent.count(ON) < 8)
  d, p = dongle(**{BACK: '7FAE22'})
  assert not d.lamps_back() and p.sent.count(BACK) == 3


def test_the_same_frames_as_the_lamp_control():
  assert ON == oc.REVERSE_ON and BACK == oc.END_CONTROL


# ── 시동 꺼진 차 전체 ──
class Night:
  """세워 둔 차. 트렁크를 열고 닫는 것과 동글이 받은 것을 본다."""
  def __init__(self, tmp_path, monkeypatch, dongles=1, says=None, onroad=False, on=True):
    monkeypatch.setattr(b1, 'LAMPS', str(tmp_path / 'lamps'))
    self.left = []
    monkeypatch.setattr(b1, 'leave_release', lambda: self.left.append(1))
    made = [dongle(**{ON: 'EE2A', BACK: 'EE00', **(says or {})}) if x else (OSError(), None) for x in ([1] * dongles if isinstance(dongles, int) else dongles)]
    self.ports = [p for _, p in made if p]
    self.r = make(tmp_path, dongles=[d for d, _ in made], onroad=onroad)
    self.r.load.on, self.r.load.path, self.r.clock = lambda: on, str(tmp_path / 'ask'), self.clock
    self.r.load.clock = self.r.load.mono = self.clock
    self.t, self.mark = 5000., tmp_path / 'load-light'
    self.r.sleep = self.nap
    self.say(0x6AA000, '00')

  def clock(self):
    return self.t

  async def nap(self, s):
    self.t += s
    await asyncio.sleep(.001)

  def say(self, ident, data):
    self.r.frames([frame(ident, data)], False)

  def open(self, light=NIGHT):
    self.say(0x20C000, light)
    self.say(0x6AA000, '01')

  async def until(self, what, seconds=3):
    for _ in range(int(seconds * 500)):
      if what():
        return True
      await asyncio.sleep(.002)
    return False

  def sent(self, frame):
    return sum(p.sent.count(frame) for p in self.ports)


def run(work):
  return asyncio.run(asyncio.wait_for(work, 20))


def test_opened_in_the_dark_and_closed(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch)

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON)) and n.mark.exists()
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert n.ports[0].sent[-2:] == [BACK, 'close'] and not n.mark.exists() and not n.left and not n.r.busy


@pytest.mark.parametrize('kw, light', [({}, DAY), ({'on': False}, NIGHT), ({'onroad': True}, NIGHT)])
def test_nothing_goes_out_by_day_when_off_or_with_the_ignition_on(tmp_path, monkeypatch, kw, light):
  n = Night(tmp_path, monkeypatch, **kw)

  async def go():
    n.open(light)
    await asyncio.sleep(.05)
  run(go())
  assert n.r.loading is None and not n.sent(ON) and not n.sent('ATZ') - 1


def test_the_ignition_ends_it(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch)

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    n.r.set_onroad(True)
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert n.ports[0].sent[-2:] == [BACK, 'close']


def test_left_open_it_goes_out_by_itself(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch)

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    n.t += pk.LOAD_LIGHT_S
    assert await n.until(lambda: n.r.loading is None)
    n.say(0x6AA000, '01')                     # 차는 열려 있다고 계속 알린다
    await asyncio.sleep(.02)
  run(go())
  assert n.r.loading is None and n.ports[0].sent[-2:] == [BACK, 'close']


def test_a_sleeping_dongle_is_tried_again_and_then_given_up(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, dongles=[0, 0, 0, 1])

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert not n.mark.exists()
  n = Night(tmp_path, monkeypatch, dongles=0)

  async def none():
    n.open()
    assert await n.until(lambda: n.r.loading is None)
  run(none())
  assert 40 < n.t - 5000 < 60 and not n.left


def test_no_registered_dongle(tmp_path, monkeypatch):
  n, tries = Night(tmp_path, monkeypatch, dongles=0), []

  def none():
    tries.append(1)
    raise NotSent('등록된 OBD 동글이 없어 보내지 않았습니다')
  n.r.open_dongle = none

  async def go():
    n.open()
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert len(tries) == 1


def test_an_app_command_gets_the_dongle_and_the_light_comes_back(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, dongles=3, says={'AE3B0F02020202': 'EE3B'})

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    assert (await n.r.outcome('WINDOW_CLOSE'))[0] == 'done'
    assert await n.until(lambda: n.ports[2].sent.count(ON))
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  first, window, again = n.ports
  assert first.sent[-2:] == [BACK, 'close'] and window.sent.count('AE3B0F02020202') == 1 and ON not in window.sent
  assert again.sent[-2:] == [BACK, 'close'] and n.r.waiting == 0


def test_a_lost_link_is_joined_again_to_put_it_out(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, dongles=2)
  n.ports[0].says.update({'3E': None, BACK: None})

  async def go():
    n.open()
    assert await n.until(lambda: BACK in n.ports[1].sent)
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert not n.left and not n.mark.exists()


def test_what_cannot_be_put_out_is_left_to_the_lamp_control(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, says={BACK: '7FAE22'})

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())
  assert n.left == [1] and not n.mark.exists()


def test_without_the_board_it_goes_out_and_comes_back_with_it(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, dongles=2)

  async def go():
    n.open()
    assert await n.until(lambda: n.sent(ON))
    n.r.board.state = 'searching'                    # 이제 트렁크를 닫아도 모른다
    assert await n.until(lambda: n.sent(BACK) == 0 and n.r.loading is None, .02) is False
    n.t += b1.LOAD_DEAF_S
    assert await n.until(lambda: n.r.loading is None) and n.ports[0].sent[-2:] == [BACK, 'close']
    n.r.follow_trunk()
    assert n.r.loading is None
    n.r.board.state = 'connected'
    n.r.follow_trunk()
    assert await n.until(lambda: ON in n.ports[1].sent)
    n.say(0x6AA000, '00')
    assert await n.until(lambda: n.r.loading is None)
  run(go())


def test_a_refusing_car_is_not_asked_again_until_the_next_opening(tmp_path, monkeypatch):
  n = Night(tmp_path, monkeypatch, dongles=2, says={ON: '7FAE22'})

  async def go():
    n.open()
    assert await n.until(lambda: n.r.loading is None and n.sent(ON))
    n.say(0x6AA000, '01')
    await asyncio.sleep(.02)
    assert n.r.loading is None and n.sent(ON) == 3
  run(go())


def test_lit_when_the_comma_went_down(tmp_path, monkeypatch):
  (tmp_path / 'load-light').write_text('1')
  n = Night(tmp_path, monkeypatch)
  assert n.left == [1] and not n.mark.exists()


# ── 듣기 ──
def watch(r, turns=4):
  n = []

  async def sleep(s):
    n.append(s)
    if len(n) > turns:
      raise asyncio.CancelledError
  r.sleep = sleep
  with pytest.raises(asyncio.CancelledError):
    asyncio.run(r.watch())
  return [x for x in r.board.sent if x[0] in (b1.STREAM, b1.SNAPSHOT)]


@pytest.mark.parametrize('load, key, onroad, sent', [
  (True, False, False, [(b1.STREAM, 1)]), (False, True, False, [(b1.STREAM, 1)]), (False, False, False, []),
  (False, True, True, []), (True, False, True, [(b1.SNAPSHOT, None)])])
def test_with_the_phone_app_off_it_still_listens_for_these(tmp_path, load, key, onroad, sent):
  r = make(tmp_path, onroad=onroad)
  r.phone, r.load.on, r.keys.on = lambda: False, lambda: load, lambda: key
  assert watch(r) == sent and not r.cloud.posts


@pytest.mark.parametrize('on, gear, light, every', [
  (True, '1', NIGHT, b1.LOAD_READ_S), (True, '1', DAY, b1.DRIVE_READ_S), (True, '2', NIGHT, b1.DRIVE_READ_S), (False, '1', NIGHT, b1.DRIVE_READ_S)])
def test_in_park_at_night_the_board_is_read_more_often(tmp_path, on, gear, light, every):
  r = make(tmp_path, onroad=True, **{'0x2ca000': f'0000000000000{gear}00', '0x20c000': light})
  r.load.on = lambda: on
  assert r.read_every() == every


# ── 시동을 켠 P: obd_control ──
def rig(tmp_path, **params):
  from openpilot.selfdrive.carrot.tests.test_obd_control import Rig, car, model
  r = Rig(tmp_path, IsOnroad=True, **{'ObdTrunkLight': True, **params})
  parked = lambda: car(gear='park', standstill=True)  # noqa: E731

  def go(seconds, asked=True, cs=parked, dt=.1):
    for _ in range(round(seconds / dt)):
      if asked:
        oc._write_file(r.load_path, json.dumps({'mono': r.t}))
      r.step(dt, model(), cs())
    return [p for p in r.sent if p.startswith('AE')]
  return r, go, car


def test_in_park_the_lamp_control_lights_it_while_asked(tmp_path):
  r, go, _ = rig(tmp_path)
  assert go(2, asked=False) == [] and len(r.connects) == 1      # 동글은 미리 쥐고 있다
  assert set(go(4)) == {oc.REVERSE_ON}
  sent = go(oc.LOAD_FRESH_S + 3, asked=False)                   # 소식이 끊기면 스스로 끈다
  assert sent[-1] == oc.END_CONTROL and not r.ctl.rev_lit
  n = len(sent)
  assert len(go(3, asked=False)) == n


def test_out_of_park_it_goes_out_at_once(tmp_path):
  r, go, car = rig(tmp_path)
  go(3)
  assert r.ctl.rev_lit
  for cs in (lambda: car(gear='reverse', standstill=True), lambda: car(gear='drive'), lambda: None):
    assert go(1.5, cs=cs)[-1] == oc.END_CONTROL and not r.ctl.rev_lit
    go(3)
    assert r.ctl.rev_lit


def test_the_setting_and_the_master_switch(tmp_path):
  r, go, _ = rig(tmp_path / 'a', ObdTrunkLight=False)
  assert go(3) == [] and not r.connects
  r, go, _ = rig(tmp_path / 'b', ObdControl=False)
  assert go(3) == [] and not r.connects
  r, go, _ = rig(tmp_path / 'c')
  go(3)
  r.params.v['ObdTrunkLight'] = False
  assert go(3)[-1] == oc.END_CONTROL


def test_the_reverse_lamp_button_keeps_its_own_way(tmp_path):
  r, go, _ = rig(tmp_path, ObdReverseLamp=True)
  go(3)
  sent = go(oc.LOAD_FRESH_S + 3, asked=False)
  assert oc.END_CONTROL not in sent and r.ctl.rev_lit


def test_the_lamp_control_runs_for_this_setting_alone():
  from openpilot.selfdrive.carrot.tests.test_obd_control import FakeParams
  from openpilot.system.manager import process_config as pc
  gm, other = NS(carFingerprint='CHEVROLET_TRAVERSE'), NS(carFingerprint='HYUNDAI_SONATA')
  assert pc.obd_control(True, FakeParams(ObdTrunkLight=True), gm) and not pc.obd_control(True, FakeParams(ObdTrunkLight=True), other)
  assert not pc.obd_control(False, FakeParams(ObdTrunkLight=True), gm)


