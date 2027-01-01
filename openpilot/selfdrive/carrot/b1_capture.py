"""리모컨으로 원격시동을 거는 순간의 저속 CAN을 듣는다. 차에는 아무것도 보내지 않는다.

2027-01-01: 이 차의 원격시동은 순정이 아니라 멀티팩이 건다. 리모컨 잠금을 길게 누를 때 무엇이 지나가는지 보려고 만들었다.
사용법(콤마 터미널): python b1_capture.py
신호는 보드가 블루투스로 보낸다(rx26부터). 와이파이는 쓰지 않는다: 붙어 있으면서 몇 분씩 아무것도 못 보낼 때가 있었다.
키와 와이파이 암호로 알려진 신호는 화면에서 가린다. 파일로 남기지 않는다.
"""
import json
import socket
import sys
import threading
import time

SOCKET = '/dev/shm/b1-command.sock'
NAMES = {0x718000: '리모컨', 0x24E000: '온스타요청', 0x390000: '원격시동상태', 0x242000: '전원', 0x414000: '문잠금', 0x7A4000: '시트요청'}
SECRET = {0x792000, 0x28C000, 0x2C0000, 0x394000, 0xEC8000, 0xEC4000} | set(range(0x8E8000, 0x922000, 0x2000))
WAIT_S, QUIET_S, PRESS_S = 60, 15, 45   # 차 신호가 오기를 기다리는, 누르기 전, 누르는 동안


def kind(ident):
  return ident & 0x3FFE000


def show(rows, press_at=QUIET_S, say=print):
  """rows: [(초, id, hex)]"""
  rows = sorted(rows)
  gaps = sorted(((b[0] - a[0], a[0]) for a, b in zip(rows, rows[1:], strict=False)), reverse=True)[:3]
  say(f'전체 {len(rows)}개, 가장 긴 빈틈 ' + ', '.join(f'{at:.0f}초부터 {g:.1f}초' for g, at in gaps))
  say('== 중요한 신호 (바뀔 때만)')
  last, pressed, repeated, powered = {}, None, None, None   # repeated: 값이 그대로인 리모컨 신호. 보드가 5초마다 다시 보내는 것일 수 있다
  for at, i, d in rows:
    changed = last.get(i) != d
    if changed and kind(i) in NAMES:
      say(f'{at:6.2f}초 {i:08X} {NAMES[kind(i)]} {"" if kind(i) in SECRET else d}')
    if at >= press_at:
      if kind(i) == 0x718000:
        pressed, repeated = at if pressed is None and changed else pressed, at if repeated is None else repeated
      if powered is None and (kind(i) == 0x242000 and changed and i in last or kind(i) == 0x390000 and int(d[:2] or '0', 16) & 3):
        powered = at
    last[i] = d
  pressed = repeated if pressed is None else pressed
  say(f'== 리모컨 {pressed and round(pressed, 2)}, 전원이나 원격시동 바뀜 {powered and round(powered, 2)}')
  begin = min(x for x in (pressed, powered and powered - 8, press_at if powered is None and pressed is None else None) if x is not None)
  end = powered + 1 if powered is not None else begin + 12
  old, seen, shown = {(i, d) for at, i, d in rows if at < begin - .5}, {}, 0
  say('== 그때 새로 나온 신호')
  for at, i, d in rows:
    if begin - .5 <= at <= end and (i, d) not in old and seen.get(i, 0) < 3 and shown < 120:
      old.add((i, d))
      seen[i] = seen.get(i, 0) + 1
      shown += 1
      say(f'{at:6.2f} {i:08X} {"(가림)" if kind(i) in SECRET else d}')


class Ear:
  """보드가 듣는 신호를 받아 모은다. 받은 때에서 보드가 묶느라 늦은 만큼 뺀다."""
  def __init__(self, path=SOCKET, clock=time.monotonic):
    self.rows, self.last, self.end, self.clock = [], None, None, clock
    self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    self.socket.settimeout(20)
    self.socket.connect(path)
    self.socket.sendall(b'{"ask": "listen"}\n')
    self.lines = self.socket.makefile()
    answer = json.loads(self.lines.readline() or '{}')
    self.why = None if answer.get('status') == 'ok' else answer.get('message', '콤마 프로그램이 이 기능을 모릅니다. 콤마를 업데이트하고 재부팅하세요')
    self.socket.settimeout(None)
    self.thread = threading.Thread(target=self.hear, daemon=True)
    self.thread.start()

  def hear(self):
    try:
      for line in self.lines:
        got = json.loads(line)
        if isinstance(got, dict):
          self.end = got.get('end')
          return
        self.last = self.clock()
        self.rows.extend((self.last - late, i, d) for i, d, late in got)
    except (OSError, ValueError):
      self.end = 'lost'

  def age(self):
    return None if self.last is None else self.clock() - self.last

  def broken(self):
    return not self.thread.is_alive()

  def stop(self):
    try:
      self.socket.shutdown(socket.SHUT_WR)
    except OSError:
      pass
    self.thread.join(5)


def wait_for_signal(ear, sleep=time.sleep, say=print):
  """차 신호가 지금 오고 있으면 참. 안 오면 WAIT_S까지 기다린다."""
  for i in range(WAIT_S):
    age = ear.age()
    if age is not None and age < 2:
      return True
    if ear.broken():
      return False
    if i == 3:
      say('차 신호를 기다리는 중. 차문을 열었다 닫고 짧게 잠그세요', flush=True)
    sleep(1)
  return False


def main(path=SOCKET, sleep=time.sleep):
  try:
    ear = Ear(path)
  except (OSError, ValueError):
    print('보드 프로그램이 답하지 않아요. 시동을 걸지 마세요. 콤마가 켜진 지 2분이 안 됐으면 조금 있다 다시 하세요.')
    return 1
  if ear.why:
    print(ear.why, '시동을 걸지 마세요.')
    return 1
  try:
    if not wait_for_signal(ear, sleep):
      print('차 신호가 안 와요. 시동을 걸지 마세요.')
      return 1
    begin = ear.clock()
    print(f'듣는 중. {QUIET_S}초 기다리세요', flush=True)
    sleep(QUIET_S)
    age = ear.age()
    if ear.broken() or age is None or age > 8:
      print('차 신호가 끊겼어요. 시동을 걸지 말고 다시 실행하세요.')
      return 1
    print(f'>>> 지금 리모컨 잠금을 길게 눌러 원격시동을 거세요 ({PRESS_S - 10}초 안에)', flush=True)
    sleep(PRESS_S)
  finally:
    ear.stop()
  lost = '도중에 연결이 끊김' if ear.end == 'lost' else '모름' if ear.end is None else ear.end.removeprefix('dropped=') + '개'
  print(f'보드가 못 보낸 신호: {lost}')
  show([(at - begin, i, d) for at, i, d in ear.rows], QUIET_S)
  return 0


if __name__ == '__main__':
  sys.exit(main())
