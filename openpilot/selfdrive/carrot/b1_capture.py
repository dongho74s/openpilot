"""리모컨으로 원격시동을 거는 순간의 저속 CAN을 듣는다. 차에는 아무것도 보내지 않는다.

2027-01-01: 이 차의 원격시동은 순정이 아니라 멀티팩이 건다. 리모컨 잠금을 길게 누를 때 무엇이 지나가는지 보려고 만들었다.
사용법(콤마 터미널): python b1_capture.py
키와 와이파이 암호로 알려진 신호는 화면에서 가린다. 원본 파일(LOG)은 가리지 않으니 어디에도 올리지 않는다.
"""
import json
import os
import sys
import time
import urllib.request

MARKER, LOG = '/data/b1-raw-record.on', '/data/b1-raw-capture.jsonl'
LIVE = 'http://127.0.0.1:7000/api/b1/frames'
NAMES = {0x718000: '리모컨', 0x24E000: '온스타요청', 0x390000: '원격시동상태', 0x242000: '전원', 0x414000: '문잠금', 0x7A4000: '시트요청'}
SECRET = {0x792000, 0x28C000, 0x2C0000, 0x394000, 0xEC8000, 0xEC4000} | set(range(0x8E8000, 0x922000, 0x2000))
QUIET_S, PRESS_S, LATE_S = 15, 45, 15   # 누르기 전, 누르는 동안, 늦게 오는 신호를 기다리는 시간
WAIT_S = 120       # 차 신호가 오기를 기다리는 시간


def kind(ident):
  return ident & 0x3FFE000


def show(rows, press_at=QUIET_S, say=print):
  """rows: [(초, id, hex)]"""
  rows = sorted(rows)
  gaps = sorted(((b[0] - a[0], a[0]) for a, b in zip(rows, rows[1:], strict=False)), reverse=True)[:3]
  say(f'전체 {len(rows)}개, 가장 긴 빈틈 ' + ', '.join(f'{at:.0f}초부터 {g:.1f}초' for g, at in gaps))
  say('== 중요한 신호 (바뀔 때만)')
  last, pressed, powered = {}, None, None
  for at, i, d in rows:
    changed = last.get(i) != d
    if changed and kind(i) in NAMES:
      say(f'{at:6.2f}초 {i:08X} {NAMES[kind(i)]} {"" if kind(i) in SECRET else d}')
    if at >= press_at:
      if pressed is None and kind(i) == 0x718000:
        pressed = at
      if powered is None and (kind(i) == 0x242000 and changed and i in last or kind(i) == 0x390000 and int(d[:2] or '0', 16) & 3):
        powered = at
    last[i] = d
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


def read(begin, size, path=LOG):
  rows = []
  with open(path) as f:
    f.seek(size)
    for line in f:
      try:
        r = json.loads(line)
        rows.append((r['wall'] - begin, r['id'], bytes(r['data']).hex()))
      except (ValueError, KeyError, TypeError):
        continue
  return rows


def live():
  """마지막 신호가 몇 초 전인지. 모르면 None."""
  try:
    with urllib.request.urlopen(LIVE, timeout=3) as r:
      return min((f['age'] for f in json.load(r)['frames']), default=None)
  except (OSError, ValueError, KeyError):
    return None


def wait_for_signal(ask=live, sleep=time.sleep, say=print):
  """차 신호가 지금 오고 있으면 참. 안 오면 WAIT_S까지 기다린다."""
  for i in range(WAIT_S // 2):
    age = ask()
    if age is not None and age < 3:
      return True
    if i == 0:
      say('차 신호를 기다리는 중. 차문을 열었다 닫고 짧게 잠그세요', flush=True)
    sleep(2)
  return False


def main():
  if not wait_for_signal():
    print('차 신호가 안 와요. 시동을 걸지 마세요.')
    return 1
  had = os.path.exists(MARKER)
  with open(MARKER, 'a'):
    pass
  size, begin = os.path.getsize(LOG) if os.path.exists(LOG) else 0, time.time()  # noqa: TID251  (로그가 벽시계로 적힌다)
  try:
    print(f'듣는 중. {QUIET_S}초 기다리세요', flush=True)
    time.sleep(QUIET_S)
    age = live()
    if age is None or age > 8:
      print('차 신호가 끊겼어요. 시동을 걸지 말고 다시 실행하세요.', '' if age is None else f'(마지막 {age:.0f}초 전)')
      return 1
    print(f'>>> 지금 리모컨 잠금을 길게 눌러 원격시동을 거세요 ({PRESS_S - 10}초 안에)', flush=True)
    time.sleep(PRESS_S)
    print('늦게 오는 신호를 기다리는 중', flush=True)
    time.sleep(LATE_S)
  finally:
    if not had:
      os.remove(MARKER)
  show(read(begin, size) if os.path.exists(LOG) else [])
  return 0


if __name__ == '__main__':
  sys.exit(main())
