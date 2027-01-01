import asyncio
import threading
from types import SimpleNamespace as NS

from openpilot.selfdrive.carrot import b1_capture as cap


def test_shows_what_appeared_between_the_press_and_the_start():
  said = []
  cap.show([(1, 0x10242040, '00'), (2, 0x1022A040, 'aa'), (20, 0x10718040, '0002'), (20.1, 0x1028C080, 'dead'), (21, 0x10AAA0F1, '11'),
            (21.5, 0x1022A040, 'aa'), (26, 0x10242040, '02'), (40, 0x10000040, 'cc')], say=said.append)
  text = '\n'.join(said)
  new = text.split('== 그때')[1]
  assert '리모컨 20, 전원이나 원격시동 바뀜 26' in text
  assert '10718040 0002' in new and '10AAA0F1 11' in new and '(가림)' in new
  assert 'dead' not in text and '1022A040' not in new and '10000040' not in new


def test_a_repeated_value_is_not_the_press():
  said = []
  cap.show([(1, 0x10718040, '00'), (16, 0x10718040, '00'), (21, 0x10718040, '02'), (26, 0x10242040, '00')], say=said.append)
  assert '리모컨 21,' in '\n'.join(said)


def test_nothing_heard():
  cap.show([], say=lambda s: None)


class Listener(cap.Ear):
  def __init__(self, ages, alive=True):
    self.ages, self.alive = ages, alive

  def age(self):
    return self.ages.pop(0) if len(self.ages) > 1 else self.ages[0]

  def broken(self):
    return not self.alive


def test_waits_until_the_car_is_heard():
  def quiet(*a, **k):
    pass
  slept = []
  assert cap.wait_for_signal(Listener([None, 200, 1]), slept.append, quiet) and len(slept) == 2
  assert not cap.wait_for_signal(Listener([200]), slept.append, quiet) and len(slept) == 2 + cap.WAIT_S
  assert not cap.wait_for_signal(Listener([None], alive=False), slept.append, quiet) and len(slept) == 2 + cap.WAIT_S


class Board:
  """전부 받기를 켜면 신호를 내고, 끄면 못 보낸 개수를 말하는 보드."""
  state = 'connected'

  def __init__(self, remote, firmware, breaks=False):
    self.remote, self.firmware, self.sent, self.breaks = remote, firmware, [], breaks

  async def send(self, op, body=b''):
    self.sent.append((op, body))
    if body == b'\2':
      self.task = asyncio.ensure_future(self.talk())
    elif body == b'\1' and self.sent.count((op, body)) == 1:
      self.task.cancel()
      self.remote.reply(op, 0, '[all] dropped=3')

  async def talk(self):
    frame = lambda i, d, ms: NS(address=i, data=d, board_ms=ms)  # noqa: E731
    for n in range(1000):
      self.remote.frames([frame(0x10718040, b'\0\2', 1000 * n), frame(0x10AAA0F1, bytes([n & 255]), 1000 * n + 40)], False)
      self.remote.frames([frame(0x10BBB0F1, b'\x77', 1)], True)   # 전체 읽기로 온 옛 값은 섞지 않는다
      if self.breaks and n == 3:
        self.remote.lost()
      await asyncio.sleep(.02)


def run(tmp_path, firmware, breaks=False):
  """진짜 소켓으로 도구와 b1_remote를 잇는다. (도구의 결과, 보드, remote)"""
  from openpilot.selfdrive.carrot.b1_remote import Remote
  path, out = str(tmp_path / 's'), {}

  async def go():
    r = Remote(lambda s: None, object(), lambda: None, tmp_path, car_name=lambda: '')
    r.attach(Board(r, firmware, breaks))
    r.status(NS(uptime=100, rate=100))
    r.car.take = r.handle.take = lambda *a: None
    r.mirrors.take = lambda *a: False
    server = await r.serve(path)
    t = threading.Thread(target=lambda: out.update(code=cap.main(path, lambda s: cap.time.sleep(.15))))
    t.start()
    while t.is_alive():  # noqa: ASYNC110  (다른 스레드라 Event가 없다)
      await asyncio.sleep(.02)
    await asyncio.sleep(.1)
    server.close()
    return r
  r = asyncio.run(go())
  return out['code'], r.board, r


def test_hears_everything_over_bluetooth(tmp_path, capsys, monkeypatch):
  monkeypatch.setattr(cap, 'QUIET_S', 0)
  code, board, r = run(tmp_path, 'rx26-20270101')
  said = capsys.readouterr().out
  assert code == 0 and '못 보낸 신호: 3개' in said and '>>> 지금' in said and '10AAA0F1' in said and '10BBB0F1' not in said
  assert board.sent[0] == (1, b'\2') and board.sent[-1] == (1, b'\1') and {op for op, _ in board.sent} == {1}   # 차로 보내는 명령은 없다
  assert r.listening is None and r.streaming is None


def test_old_board_and_lost_link_never_ask_for_the_start(tmp_path, capsys):
  code, board, _ = run(tmp_path, 'rx25-20270101')
  assert code == 1 and board.sent == [] and 'rx26' in capsys.readouterr().out
  code, _, r = run(tmp_path, 'rx26-20270101', breaks=True)
  assert code == 1 and '>>> 지금' not in capsys.readouterr().out and r.listening is None
