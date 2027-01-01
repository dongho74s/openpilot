#!/usr/bin/env python3
"""트레일블레이저 차량 명령의 주차 시험. 콤마 터미널에서 사람이 차 옆에 서서 하나씩 부른다.

  python -m openpilot.selfdrive.carrot.b1_bench <이름>

시동을 끄고:
  lock · unlock                         문 잠금 · 해제
  start · stop                          원격시동 · 끄기 (바깥에서만. 차고·지하에서는 하지 않는다)
                                        start 바로 앞에 lock을 부른다. 잠근 바로 뒤라야 시동이 걸렸다(2027-01-01)
  start_long                            원격시동 요청을 4초 동안 이어 보내기 (보드 펌웨어 rx22부터. start가 안 들을 때)
  horn                                  경적 짧게 (OBD 동글)
  window_open · window_close            창문 1.5초 (OBD 동글)
  roof_open · roof_close · roof_tilt    썬루프 1.5초 (OBD 동글)
  trunk_open · trunk_close              트렁크 (보드 펌웨어 rx28부터. rx27까지는 보내지 않는다)
시동을 켜고 P에서:
  driver_heat · driver_vent · driver_off · passenger_heat · passenger_vent · passenger_off
  front_defrost · front_defrost_off · rear_defrost · rear_defrost_off
  close                                 주차 시험으로 앱에 연 기능을 모두 다시 닫는다

한 번 부르면 한 번만 보낸다. 시험한 것이 차에서 그대로 됐으면 y를 친다. 그 기능만 이 콤마의 앱에 열린다.
창문·썬루프·경적 값은 트래버스에서 확인한 것이다. 다른 것이 움직이면 y를 치지 않는다.
자는 차는 깨우지 않는 것이 많으니 열쇠로 문을 푼 바로 뒤에 한다.
"""
import json
import socket
import sys

from openpilot.selfdrive.carrot.b1_remote import BENCH, BENCH_COMFORT, BENCH_LONG, BENCH_MOVES, CONFIRMABLE, SOCKET

NAMES = (*BENCH, BENCH_LONG, *BENCH_MOVES, *BENCH_COMFORT)
SAFE = '창문·썬루프·트렁크 둘레에 손이나 사람, 물건이 없으면'
WARN = {**dict.fromkeys(('start', BENCH_LONG), '엔진이 켜집니다. 바깥이고, P에 있고, 차 안과 앞뒤에 사람이 없으면'),
        **{name: SAFE for name in (*BENCH_MOVES, 'trunk_open', 'trunk_close') if name != 'horn'}}


def send(payload, path=SOCKET):
  with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
    s.settimeout(90)
    s.connect(path)
    s.sendall((json.dumps(payload) + '\n').encode())
    return json.loads(s.makefile().readline())


def ask(name, path=SOCKET):
  return send({'ask': 'bench', 'name': name}, path)


def main(argv, read=input, path=SOCKET):
  if len(argv) != 2 or argv[1] not in (*NAMES, 'close'):
    print(__doc__)
    return 2
  name = argv[1]
  if name in WARN and read(f'{WARN[name]} {name} 라고 치세요: ').strip() != name:
    print('보내지 않았습니다')
    return 1
  try:
    answer = send({'ask': 'bench_close'}, path) if name == 'close' else ask(name, path)
    print(f"{answer['status']}: {answer['message']}")
    if name in CONFIRMABLE and answer['status'] != 'failed':
      if read(f'차에서 {name} 그대로만 됐나요? 됐으면 y: ').strip().lower() != 'y':
        print('앱에 열지 않았습니다')
        return 0 if answer['status'] == 'done' else 1
      answer = send({'ask': 'bench_confirm', 'name': name}, path)
      print(f"{answer['status']}: {answer['message']}")
  except (OSError, ValueError):
    print('보드 프로그램이 답하지 않습니다. 보내졌는지 모르니 차를 확인하세요')
    return 1
  return 0 if answer['status'] == 'done' else 1


if __name__ == '__main__':
  sys.exit(main(sys.argv))
