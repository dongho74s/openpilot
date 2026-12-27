#!/usr/bin/env python3
"""트레일블레이저 문 잠금·원격시동 신호의 주차 시험. 콤마 터미널에서 사람이 차 옆에 서서 하나씩 부른다.

  python -m openpilot.selfdrive.carrot.b1_bench lock     잠금 (먼저 문을 풀어 둔다. 이것부터 한다)
  python -m openpilot.selfdrive.carrot.b1_bench unlock   잠금 해제
  python -m openpilot.selfdrive.carrot.b1_bench stop     원격시동 끄기
  python -m openpilot.selfdrive.carrot.b1_bench start    원격시동 (바깥에서만. 차고·지하에서는 하지 않는다)

보드 펌웨어 rx18부터. 한 번 부르면 한 번만 보낸다. 자는 차는 깨우지 않으므로 열쇠로 문을 푼 바로 뒤에 한다.
"""
import json
import socket
import sys

from openpilot.selfdrive.carrot.b1_remote import BENCH, SOCKET


def ask(name, path=SOCKET):
  with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
    s.settimeout(90)
    s.connect(path)
    s.sendall((json.dumps({'ask': 'bench', 'name': name}) + '\n').encode())
    return json.loads(s.makefile().readline())


def main(argv, read=input, path=SOCKET):
  if len(argv) != 2 or argv[1] not in BENCH:
    print(__doc__)
    return 2
  if argv[1] == 'start' and read('엔진이 켜집니다. 바깥이고, P에 있고, 차 안과 앞뒤에 사람이 없으면 start 라고 치세요: ').strip() != 'start':
    print('보내지 않았습니다')
    return 1
  try:
    answer = ask(argv[1], path)
  except (OSError, ValueError):
    print('보드 프로그램이 답하지 않습니다. 보내졌는지 모르니 차를 확인하세요')
    return 1
  print(f"{answer['status']}: {answer['message']}")
  return 0 if answer['status'] == 'done' else 1


if __name__ == '__main__':
  sys.exit(main(sys.argv))
