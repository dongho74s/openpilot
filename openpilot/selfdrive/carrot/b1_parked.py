"""세워 둔 차에서 저속 CAN 신호를 보고 콤마가 스스로 하는 일 둘. b1_remote가 부른다.

- LoadLight: 어두울 때 트렁크를 열면 후진등을 켜 짐 싣는 자리를 비춘다(ObdTrunkLight).
  시동이 꺼져 있으면 b1_remote가 OBD 동글에 붙어 켜고, 시동을 켠 P에서는 동글을 쥔 obd_control이 ASK를 보고 켠다.
- KeyPresses: 차 열쇠의 잠금 단추를 두 번 누르면 주차 사진을 새로 찍는다(LowCanKeyPhoto). 사진은 wayon_cloud_uploader가 찍는다.

둘 다 차가 스스로 하는 일(문 잠금, 트렁크)은 그대로 두고 듣기만 한다. 저속 CAN에는 아무것도 보내지 않는다.
"""
import json
import os
import time
from contextlib import suppress
from pathlib import Path

ASK = '/dev/shm/b1-load-light.json'        # 시동을 켠 P에서 후진등을 켜 달라는 말. obd_control이 읽는다
ASK_FRESH_S = 5                            # 이보다 오래된 말은 끝난 것으로 친다. 보드나 이 프로그램이 멈춰도 불이 꺼진다
LOAD_LIGHT_S = 300                         # 트렁크를 연 채 두어도 이만큼 지나면 끈다. 배터리를 지킨다
OPENED_S = 60                              # 처음 붙어서 들은 '열림'이 이보다 오래됐으면 막 연 것이 아니다
DARK, DARK_BEFORE_S = 1, 10                # 바깥 밝기: 1 어두움, 2 밝음. 차가 깨어 있으면 3초마다 온다. 열기 전 값은 이만큼까지 믿는다

FOB_ID, FOB_LOCK = 0x718000, 1             # 열쇠 단추: 1 잠금, 3 열림(12/22~23 이 차에서 문이 따라 움직인 기록)
TWICE_S = 0.25, 3                          # 두 번으로 치는 사이. 더 짧으면 한 번 누른 것이 두 번 온 것이다
PHOTO = '/dev/shm/wayon-photo-now'
PHOTO_FRESH_S = 60


def write(path, value):
  with suppress(OSError):
    tmp = f'{path}.tmp'
    Path(tmp).write_text(json.dumps(value))
    os.replace(tmp, path)


def fresh(path, seconds, mono=time.monotonic):
  """seconds 안에 적힌 말이 있나."""
  try:
    return 0 <= mono() - float(json.loads(Path(path).read_text())['mono']) <= seconds
  except (OSError, ValueError, KeyError, TypeError):
    return False


class LoadLight:
  def __init__(self, on=lambda: False, clock=time.time, path=ASK, mono=time.monotonic):   # noqa: TID251 - 차 상태가 날짜 시계로 적힌다
    self.on, self.clock, self.path, self.mono = on, clock, path, mono
    self.open, self.since, self.dark, self.asked = None, None, False, False   # since: 트렁크를 연 때(날짜 시계)
    self.began = 0   # 같은 때를 뒤로 가지 않는 시계로. 콤마가 시각을 맞추느라 날짜 시계가 뒤로 가도 5분이면 꺼진다
    with suppress(OSError):
      os.unlink(path)

  def see(self, trunk, light):
    """trunk, light: 차가 마지막으로 알린 (받은 때, 값). 들은 적이 없으면 None."""
    if trunk is None:
      return
    at, is_open = trunk[0], bool(trunk[1])
    if not is_open:
      self.since, self.dark = None, False
    elif self.open is False and self.clock() - at <= OPENED_S:
      self.since, self.dark, self.began = at, False, self.mono()
    self.open = is_open
    # 한 번 어두웠으면 닫을 때까지 어두운 것이다. 지나가는 차의 불빛에 꺼졌다 켜지지 않는다
    if self.since is not None and light is not None and light[1] == DARK and light[0] >= self.since - DARK_BEFORE_S:
      self.dark = True

  def wanted(self):
    return self.since is not None and self.dark and self.lasted() < LOAD_LIGHT_S and self.on()

  def lasted(self):
    return self.mono() - self.began

  def stop(self):
    """이번에 연 동안에는 다시 켜지 않는다."""
    self.since = None

  def ask(self, onroad):
    """시동이 켜져 있으면 obd_control에 알린다. 부를 때마다 새로 적고, 끝나면 지운다."""
    if onroad and self.wanted():
      self.asked = True
      write(self.path, {'mono': self.mono()})
    elif self.asked:
      self.asked = False
      with suppress(OSError):
        os.unlink(self.path)


class KeyPresses:
  def __init__(self, on=lambda: False, log=lambda text: None, path=PHOTO, mono=time.monotonic):
    self.on, self.log, self.path, self.mono, self.last = on, log, path, mono, None   # last: (보드 시계 ms, 열쇠 번호)

  def take(self, frames, snapshot, onroad):
    """실시간으로 온 것만 센다. 보드가 기억하던 값은 언제 누른 것인지 모른다."""
    for f in frames:
      if snapshot or not f.extended or f.remote or f.address & 0x03FFFF00 != FOB_ID or len(f.data) != 2:
        continue
      value = int.from_bytes(f.data, 'big')
      key, button, before = value >> 7 & 7, value >> 1 & 0x3F, self.last
      if button != FOB_LOCK or onroad is not False:
        self.last = None
        continue
      gap = (f.board_ms - before[0]) / 1000 if before and before[1] == key else None
      if gap is not None and 0 <= gap < TWICE_S[0]:
        continue
      twice = gap is not None and gap <= TWICE_S[1] and gap >= 0
      self.last = None if twice else (f.board_ms, key)
      if self.on():
        self.log('b1_remote: 열쇠 잠금 단추' + (f' 두 번({gap:.1f}초 사이) · 주차 사진을 새로 찍음' if twice else ''))
        if twice:
          write(self.path, {'mono': self.mono()})


def take_photo_ask(path=PHOTO, mono=time.monotonic):
  """주차 사진을 지금 찍어 달라는 말이 있었나. 한 번 읽으면 지운다."""
  asked = fresh(path, PHOTO_FRESH_S, mono)
  with suppress(OSError):
    os.unlink(path)
  return asked
