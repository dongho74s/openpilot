"""폰 근접 열림(b1_near.py)의 신호 재기. 관리자 권한이 있어야 해서 b1_near.py가 sudo로 따로 띄운다.

등록된 폰 하나에 블루투스로 붙어 신호 세기를 한 줄씩 낸다. 폰의 정보 창구(SDP)에 붙기만 하고 아무것도 묻지 않는다.
등록할 때 만든 열쇠로 암호를 건 연결만 쓴다. 주소만 흉내 낸 기기는 여기서 걸린다.

내는 줄: `rssi -12`, `away`(폰이 답하지 않음), `error 까닭`(폰이 없다는 뜻이 아니다). 표준 입력이 닫히면 끝난다.
"""
import ctypes
import errno
import os
import re
import select
import struct
import subprocess
import sys
import time

SOL_SOCKET, SO_SNDTIMEO, SOL_BLUETOOTH, BT_SECURITY, MEDIUM = 1, 21, 274, 4, 2
GET_CONN_INFO = 0x31
CONNECT_S = 8      # 폰이 없으면 커널이 약 5초 뒤에 포기한다
AGAIN_S = 4        # 폰이 없을 때 다시 부르기까지. 그동안 보드의 블루투스가 숨을 쉰다
SAMPLE_S = 1
STALE_READS = 3    # 세기를 이만큼 잇따라 못 읽으면 연결을 새로 한다


def raw(address):
  return bytes.fromhex(address.replace(':', ''))[::-1]


def bonded(info):
  """열쇠가 있는 폰인가. 없는 기기에 암호를 걸어 붙으면 새 등록이 시작되므로 붙기 전에 늘 본다."""
  return bool(re.search(r'^\s*Paired: yes\s*$', info, re.M)) and not re.search(r'^\s*Bonded: no\s*$', info, re.M)


def conn_info(reply):
  """커널의 답에서 (끝났나, 세기). 다른 소식이면 (False, None)."""
  if len(reply) < 9 or reply[:2] not in (b'\1\0', b'\2\0') or struct.unpack_from('<H', reply, 6)[0] != GET_CONN_INFO:
    return False, None
  if reply[:2] == b'\2\0' or reply[8] or len(reply) < 17:
    return True, None
  value = struct.unpack_from('b', reply, 16)[0]
  return True, None if value == 127 else value   # 127 = 모름


class Phone:
  def __init__(self, address):
    self.address, self.libc = address, ctypes.CDLL(None, use_errno=True)

  def _check(self, result):
    if result < 0:
      e = ctypes.get_errno()
      raise OSError(e, os.strerror(e))
    return result

  def connect(self):
    info = subprocess.run(['bluetoothctl', 'info', self.address], capture_output=True, text=True, timeout=5).stdout
    if not bonded(info):
      raise PermissionError('등록된 폰이 아님')
    fd = self._check(self.libc.socket(31, 5 | os.O_CLOEXEC, 0))   # AF_BLUETOOTH, SOCK_SEQPACKET, L2CAP
    try:
      self._check(self.libc.setsockopt(fd, SOL_BLUETOOTH, BT_SECURITY, bytes([MEDIUM, 0]), 2))
      self._check(self.libc.setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, struct.pack('ll', CONNECT_S, 0), struct.calcsize('ll')))
      where = struct.pack('<HH6sHBx', 31, 1, raw(self.address), 0, 0)   # PSM 1
      self._check(self.libc.connect(fd, where, len(where)))
      return fd
    except BaseException:
      os.close(fd)
      raise

  def rssi(self):
    fd = self._check(self.libc.socket(31, 3 | os.O_CLOEXEC, 1))
    try:
      self._check(self.libc.bind(fd, struct.pack('<HHH', 31, 0xffff, 3), 6))
      os.write(fd, struct.pack('<HHH', GET_CONN_INFO, 0, 7) + raw(self.address) + b'\0')
      end = time.monotonic() + 3
      while (left := end - time.monotonic()) > 0 and select.select([fd], [], [], left)[0]:
        done, value = conn_info(os.read(fd, 512))
        if done:
          return value
      return None
    finally:
      os.close(fd)


def watch(phone, say, rest):
  """rest(초)는 쉬고, 이제 그만이면 False."""
  fd, missed = None, 0
  try:
    while True:
      pause = SAMPLE_S
      try:
        if fd is None:
          fd, missed = phone.connect(), 0
        value = phone.rssi()
        if value is None:
          missed += 1
        else:
          missed = 0
          say(f'rssi {value}')
        if missed >= STALE_READS or select.select([fd], [], [], 0)[0]:   # 폰 쪽에서 끊으면 읽을 것이 생긴다
          os.close(fd)
          fd = None
      except (OSError, subprocess.SubprocessError) as e:
        if fd is not None:
          os.close(fd)
          fd = None
        pause = AGAIN_S
        # 폰이 대답하지 않은 것만 '없음'이다. 블루투스가 꺼졌거나 바빠서 못 붙은 것을 없음으로 치면 곁에 있는 폰이 새로 온 것이 된다.
        say('away' if getattr(e, 'errno', None) == errno.EHOSTDOWN else f'error {e}'.replace('\n', ' '))
      if not rest(pause):
        return
  finally:
    if fd is not None:
      os.close(fd)


def main():
  if not re.fullmatch(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}', sys.argv[1]):
    return 2

  def rest(seconds):
    return not select.select([sys.stdin], [], [], seconds)[0]
  try:
    watch(Phone(sys.argv[1]), lambda line: print(line, flush=True), rest)
  except BrokenPipeError:
    pass
  return 0


if __name__ == '__main__':
  sys.exit(main())
