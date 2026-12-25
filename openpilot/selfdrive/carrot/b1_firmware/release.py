#!/usr/bin/env python3
"""보드 펌웨어를 이 폴더에 넣는다. 사용법: release.py <펌웨어.bin> <이름>

이름은 tx24-20261224 / rx15-20261226처럼 계열과 번호가 들어간다.
tx는 board.bin/board.json, rx는 rx.bin/rx.json으로 넣고 이름·빌드·해시를 같이 적는다.
공개 저장소라 핫스팟 이름·암호나 만든 컴퓨터의 경로가 든 파일은 넣지 않는다.
콤마 쪽 검사(b1_update.image)와 같은 조건으로 확인한 것만 넣는다.
"""
import hashlib
import json
import re
import sys
from pathlib import Path

HERE = Path(__file__).parent
FILES = {'tx': ('board.json', 'board.bin'), 'rx': ('rx.json', 'rx.bin')}
# 공개하면 안 되는 흔적: 만든 컴퓨터 경로, 핫스팟 자격 증명으로 보이는 문자열
FORBIDDEN = (b'/home/', b'/Users/', b'C:\\Users')


def check(data, name):
  if not re.fullmatch(r'(tx|rx)\d+-\d{8}', name):
    raise SystemExit(f'이름이 이상하다: {name} (예: rx15-20261226)')
  if not 300_000 < len(data) <= 0x140000 or data[0] != 0xE9 or data[12] != 9 or data[32:36] != b'\x32\x54\xcd\xab':
    raise SystemExit('보드 펌웨어 파일이 아니다')
  if data[23] != 1 or hashlib.sha256(data[:-32]).digest() != data[-32:]:
    raise SystemExit('파일이 온전하지 않다')
  if name.encode() not in data or b'can-ble=1' not in data:
    raise SystemExit('이름이나 can-ble=1 표시가 파일 안에 없다')
  for bad in FORBIDDEN:
    if bad in data:
      raise SystemExit(f'공개하면 안 되는 흔적이 들어 있다: {bad!r}')
  return data[176:180].hex()


def main(argv):
  if len(argv) != 3:
    raise SystemExit(__doc__)
  data, name = Path(argv[1]).read_bytes(), argv[2]
  build = check(data, name)
  meta_name, bin_name = FILES[name[:2]]
  (HERE / bin_name).write_bytes(data)
  told = {'name': name, 'build': build, 'sha256': hashlib.sha256(data).hexdigest()}
  (HERE / meta_name).write_text(json.dumps(told, indent=2) + '\n')
  print(f"{name} 빌드 {build} → {bin_name}/{meta_name}")


if __name__ == '__main__':
  main(sys.argv)
