#!/usr/bin/env python3
"""앱 원격시동 비밀번호를 정한다. 콤마 터미널에서 차 주인이 부른다.

  python /data/openpilot/openpilot/selfdrive/carrot/b1_pin.py        새로 정하기·바꾸기
  python /data/openpilot/openpilot/selfdrive/carrot/b1_pin.py off    지우기(앱 원격시동이 닫힌다)

당근웹에는 로그인이 없어 같은 와이파이의 누구나 요청을 보낼 수 있다. 그래서 시동만은 이 비밀번호가 맞아야 한다.
정하지 않으면 닫혀 있다. 다섯 번 틀리면 10분 동안 받지 않는다. 시동 끄기는 비밀번호 없이 된다.
"""
import getpass
import hmac
import os
import sys
import time

HOME = '/data/carrot-b1'
TRIES, CLOSED_S = 5, 600


def path(home=HOME):
  return os.path.join(str(home), 'start.pin')


def good(pin):
  return isinstance(pin, str) and pin.isascii() and pin.isdigit() and 6 <= len(pin) <= 12 and len(set(pin)) > 1


def read(home=HOME):
  try:
    with open(path(home)) as f:
      pin = f.read().strip()
  except OSError:
    return None
  return pin if good(pin) else None


def save(pin, home=HOME):
  os.makedirs(home, exist_ok=True)
  new = path(home) + '.new'
  with os.fdopen(os.open(new, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), 'w') as f:
    f.write(pin)
  os.replace(new, path(home))


class Gate:
  """틀린 횟수를 세어 막는다. check는 막을 까닭('pin_unset' | 'pin_wait' | 'pin'), 맞으면 None."""
  def __init__(self, clock=time.monotonic):
    self.clock, self.wrong, self.until = clock, 0, 0.

  def check(self, pin, home=HOME):
    if (saved := read(home)) is None:
      return 'pin_unset'
    if self.clock() < self.until:
      return 'pin_wait'
    if isinstance(pin, str) and hmac.compare_digest(pin.encode(), saved.encode()):
      self.wrong = 0
      return None
    self.wrong += 1
    if self.wrong >= TRIES:
      self.wrong, self.until = 0, self.clock() + CLOSED_S
    return 'pin'


def main(argv, ask=getpass.getpass, home=HOME):
  if argv[1:] == ['off']:
    if os.path.exists(path(home)):
      os.remove(path(home))
    print('비밀번호를 지웠습니다. 앱 원격시동은 닫혔습니다')
    return 0
  if argv[1:]:
    print(__doc__)
    return 2
  pin = ask('앱 원격시동 비밀번호 (숫자 6~12자리, 화면에 안 보입니다): ').strip()
  if not good(pin):
    print('숫자 6~12자리로 정하세요. 같은 숫자만 쓸 수는 없습니다')
    return 1
  if ask('한 번 더: ').strip() != pin:
    print('두 번이 달라 저장하지 않았습니다')
    return 1
  save(pin, home)
  print('저장했습니다. 앱에서 원격시동을 누르면 처음 한 번 물어봅니다')
  return 0


if __name__ == '__main__':
  sys.exit(main(sys.argv))
