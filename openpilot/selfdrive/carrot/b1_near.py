"""폰 근접 열림: 세워 둔 차에 고른 폰이 다가오면 문 잠금을 푼다. 버튼은 누르지 않는다(차 주인 지시, 2027-01-01).

- 처음에는 꺼져 있다. 켜고 끄는 것은 콤마 터미널에서만 한다: python b1_near.py on S24 | log S24 | off | 그냥 부르면 지금 상태
- 3분 넘게 안 잡히거나 약하게만 잡히던 폰이 4초 내내 기준보다 셀 때 한 번만 연다. 차 곁이나 차 안에 계속 있는 폰으로는 열지 않는다.
- 45초 안에 문도 트렁크도 안 열리면 다시 잠근다. 세 번 잇따라 그러면 차를 쓸 때까지 쉰다.
- 세기로는 거리를 정확히 모른다. 2027-01-01 이 차에서 주머니 속 1m가 -16, 손에 든 10m가 -17이었다.
  2027-01-02에는 차 앞 -1~-10, 7걸음 -15, 14걸음 -20, 25~30m 떨어진 3층 집 안 -25~-36(창문을 열면 잠깐 -15)이었다.
  집에서도 연결이 끊기지 않으므로, 안 잡히는 것만 떠난 것으로 보면 집에서 나와도 열리지 않는다.
- 실제 송신은 b1_remote가 한다. 허용 목록과 차량 명령 스위치(LowCanCommands)를 똑같이 거친다.
"""
import asyncio
from contextlib import suppress
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

CONFIG, JOURNAL = '/data/carrot-b1/near.json', '/data/carrot-b1/near.log'
NAVI_PHONE = '/data/navdy/phone.json'   # 차에 두는 내비 폰. 열쇠로 고르지 못하게 한다
LEVELS = {'near': -10, 'mid': -14, 'far': -20}
WEAK, HOLD = -24, 4   # 이보다 약하면 멀리 있는 것으로 친다. 세기는 2초쯤 같은 값이 나오므로 네 번(4초)은 이어져야 믿는다
TELL_S = 1800         # 기준을 맞출 수 있게 이만큼마다 들은 세기를 적는다
AWAY_S = 180      # 이만큼 안 잡혀야 떠난 것으로 본다. 30초일 때는 차 바로 위 3층 집에서 70초·100초 끊긴 것을 다가온 것으로 알았다(2027-01-01)
AWAY_GAP_S = 40   # '없음' 사이가 이보다 벌어지면 그동안은 모르는 것이다. 못 잰 때가 한 번 끼어도 이어진다
HERE = ('[Errno 111]', '[Errno 103]')   # 폰이 거절했거나 붙어 있다 끊긴 것. 폰은 곁에 있다
RELOCK_S = 45
GHOSTS = 3        # 아무도 안 탄 열림이 이만큼 잇따르면 쉰다
OPENINGS = ('doorFrontLeft', 'doorFrontRight', 'doorRearLeft', 'doorRearRight', 'trunk')
ADDRESS = re.compile(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}')


def load(path=None):
  """(주소, 방식, 기준 세기). 꺼져 있거나 파일이 이상하면 None."""
  try:
    d = json.loads(Path(path or CONFIG).read_text())
    if d['mode'] in ('open', 'log') and ADDRESS.fullmatch(d['phone']):
      return d['phone'], d['mode'], LEVELS[d['level']]
  except (OSError, ValueError, KeyError, TypeError):
    pass
  return None


def note(text, path=None):
  path = Path(path or JOURNAL)
  with suppress(OSError):
    lines = path.read_text().splitlines()[-299:] if path.exists() else []
    tmp = Path(f'{path}.tmp')
    tmp.write_text('\n'.join([*lines, time.strftime('%m-%d %H:%M:%S ') + text]) + '\n')
    os.replace(tmp, path)


class Approach:
  """떠났던 폰이 다가왔나."""

  def __init__(self, floor):
    self.floor, self.armed, self.gone, self.last, self.recent = floor, False, None, None, []

  def take(self, line, now):
    """이제 열 때면 참."""
    word, _, rest = line.partition(' ')
    if word == 'away' or word == 'rssi' and int(rest) <= WEAK:
      if self.last is None or now - self.last > AWAY_GAP_S:
        self.gone = now
      self.last, self.recent = now, []
      if now - self.gone >= AWAY_S:
        self.armed = True
      return False
    if word != 'rssi':   # 못 잰 것은 있는 것도 없는 것도 아니다. 길어지면 AWAY_GAP_S가 거른다
      if any(x in line for x in HERE):
        self.gone = self.last = None
      return False
    self.recent = [*self.recent, int(rest)][-HOLD:]
    if len(self.recent) < HOLD:   # 잠깐 튄 값은 온 것도 아니고 떠난 것을 지우지도 않는다
      return False
    self.gone = self.last = None
    if self.armed and min(self.recent) >= self.floor:
      self.armed = False
      return True
    return False


class Near:
  def __init__(self, remote, log, places, clock=time.monotonic, sleep=asyncio.sleep, config=load, journal=note):
    """places: 문·트렁크 이름마다 그 소식의 ID(b1_remote.FIELDS)."""
    self.remote, self.log, self.clock, self.sleep, self.config, self.journal = remote, log, clock, sleep, config, journal
    self.places, self.ghosts, self.rested, self.trouble = places, 0, 0., None
    self.heard_since, self.levels = None, []

  def say(self, text):
    self.log(f'b1_near: {text}')
    self.journal(text)

  def opened(self, since):
    """그때부터 들은 소식으로 문이나 트렁크가 열려 있나. 자기 전의 옛 값은 믿지 않는다."""
    car = self.remote.car
    return any(car.flag(d) and car.seen[self.places[d]][0] >= since for d in OPENINGS)

  async def unlock(self):
    """풀고, 아무도 안 타면 다시 잠근다."""
    r = self.remote
    if not r.phone():   # 꺼져 있으면 문이 열렸는지 들을 수 없어 다시 잠글 때를 모른다
      self.say('휴대폰 앱 설정(LowCanPhone)이 꺼져 있어 열지 않음')
      return
    was, began = r.locked(), r.clock()
    r.asks('DOOR_UNLOCK', 'near')
    status, message = await r.begin(r.outcome('DOOR_UNLOCK'))
    self.say(f'열림 시도: {status} · {message}')
    if status == 'failed':
      return
    if was is False:   # 이미 풀려 있던 차. 일부러 풀어 두었을 수 있어 잠그지 않는다
      self.say('이미 풀려 있던 차라 다시 잠그지 않음')
      return
    end = self.clock() + RELOCK_S
    while self.clock() < end:
      if self.opened(began) or r.onroad is not False:
        self.ghosts = 0
        self.say('문이 열림')
        return
      await self.sleep(.5)
    self.ghosts, self.rested = self.ghosts + 1, r.clock()
    r.asks('DOOR_LOCK', 'near')
    status, message = await r.begin(r.outcome('DOOR_LOCK'))
    self.say(f'{RELOCK_S}초 동안 아무도 안 타 다시 잠금: {status} · {message}')
    if self.ghosts >= GHOSTS:
      self.say(f'{GHOSTS}번 잇따라 아무도 안 타 쉼. 문을 한 번 열면 다시 시작')

  async def heard(self, line, approach, mode):
    if line.startswith('error'):
      if line != self.trouble:
        self.say(f'폰을 못 잼: {line[6:]}')
      self.trouble = line
    else:
      self.trouble = None
    if line.startswith('rssi'):
      self.levels.append(int(line[5:]))
    if self.heard_since is None or self.clock() - self.heard_since >= TELL_S:
      if self.levels:
        levels = sorted(self.levels)
        self.say(f'지난 30분 세기: 보통 {levels[len(levels) // 2]}, 가장 셈 {levels[-1]}')
      self.heard_since, self.levels = self.clock(), []
    armed = approach.armed
    near = approach.take(line, self.clock())
    if approach.armed and not armed:
      self.say('폰이 떠남. 다음에 다가오면 엶')
    if not near:
      return
    self.say(f'폰이 다가옴 (세기 {approach.recent})')
    if self.ghosts >= GHOSTS:
      self.say('쉬는 중이라 열지 않음')
    elif mode == 'log':
      self.say('기록만: 켜져 있었으면 지금 열었음')
    else:
      await self.unlock()

  def updating(self):
    return bool(getattr(getattr(self.remote, 'updater', None), 'sending', False))

  async def follow(self, config):
    """세워 둔 동안 폰 하나를 지켜본다. 시동이 켜지거나 설정이 바뀌면 끝난다."""
    phone, mode, floor = config
    approach = Approach(floor)
    link = Path(__file__).with_name('b1_near_link.py')
    p = await asyncio.create_subprocess_exec('sudo', '-n', sys.executable, str(link), phone, stdin=asyncio.subprocess.PIPE,
                                             stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL)
    reading = None
    try:
      while self.remote.onroad is False and self.config() == config and not self.updating():
        if self.ghosts and self.opened(self.rested):
          self.ghosts = 0
        reading = reading or asyncio.ensure_future(p.stdout.readline())
        done, _ = await asyncio.wait({reading}, timeout=1)
        if done:
          line, reading = reading.result().decode('utf-8', 'replace').strip(), None
          if not line:
            self.say('신호 재는 프로그램이 꺼져 다시 켬')
            return
          await self.heard(line, approach, mode)
    finally:
      if reading:
        reading.cancel()
      p.stdin.close()   # 닫히면 스스로 끝난다
      with suppress(asyncio.TimeoutError, TimeoutError):
        await asyncio.wait_for(p.wait(), 15)

  async def watch(self):
    while True:
      try:
        config = self.config()
        if config and self.remote.onroad is False and not self.updating():
          await self.follow(config)
        elif self.remote.onroad:
          self.ghosts = 0
      except Exception as e:
        self.say(f'오류 {type(e).__name__}: {e}')
      await self.sleep(5)


# ── 콤마 터미널 ──
def phones(name, run=subprocess.run):
  """이름에 name이 든, 등록된 기기들 [(주소, 이름)]."""
  text = run(['bluetoothctl', 'devices'], capture_output=True, text=True, timeout=10).stdout
  return [(a, n) for a, n in re.findall(r'^Device ((?:[0-9A-F]{2}:){5}[0-9A-F]{2}) (.*)$', text, re.M) if name.lower() in n.lower()]


def main(args):
  path = Path(CONFIG)
  if args and args[0] == 'off':
    path.unlink(missing_ok=True)
    print('근접 열림을 껐어요.')
  elif args and args[0] in ('on', 'log') and len(args) in (2, 3) and (len(args) == 2 or args[2] in LEVELS):
    found = phones(args[1])
    if len(found) != 1:
      print('폰을 하나로 고르지 못했어요:', ', '.join(n for _, n in found) or '그런 이름이 없어요')
      return 1
    address, name = found[0]
    with suppress(OSError, ValueError, AttributeError):
      if str(json.loads(Path(NAVI_PHONE).read_text()).get('peer')).upper() == address:
        print(f'{name}은 차에 두는 내비 폰이라 열쇠로 쓸 수 없어요.')
        return 1
    level = args[2] if len(args) == 3 else 'mid'
    tmp = Path(f'{path}.tmp')
    tmp.write_text(json.dumps({'phone': address, 'name': name, 'mode': 'open' if args[0] == 'on' else 'log', 'level': level}))
    os.replace(tmp, path)
    print(f'{name}: ' + ('다가오면 문을 열어요' if args[0] == 'on' else '기록만 하고 문은 열지 않아요') + f' (기준 {level} {LEVELS[level]})')
  elif args:
    print('쓰는 법: b1_near.py on S24 [near|mid|far] / log S24 [near|mid|far] / off')
    return 2
  else:
    config = load()
    print('근접 열림: ' + ({'open': '켜짐', 'log': '기록만'}[config[1]] + f' (기준 세기 {config[2]})' if config else '꺼짐'))
    with suppress(OSError):
      print('\n'.join(Path(JOURNAL).read_text().splitlines()[-30:]))
  return 0


if __name__ == '__main__':
  sys.exit(main(sys.argv[1:]))
