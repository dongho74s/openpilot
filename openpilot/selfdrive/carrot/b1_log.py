"""Carrot-B1 보드가 받은 저속 CAN을 주행 로그(rlog)에 같이 남기고, 받은 로그에서 다시 꺼낸다 (차 주인 요청, 2026-12-27).

콤마가 직접 듣는 것은 고속 CAN뿐이라, 계기판 표시처럼 저속 CAN에만 있는 것은 로그를 받아도 볼 수 없었다.
- 남기는 것은 시동이 켜진 동안뿐이다. 보드에 새로 묻거나 차에 보내는 것은 없다. 듣기만 한다.
- rlog의 customReservedRawData2에 넣는다. qlog에는 들어가지 않는다.
- 보드가 받은 것을 거르지 않고 모두 남긴다(차 주인 결정). 그래서 로그에 차 와이파이 이름과 암호, 스마트키·이모빌라이저 신호, 차대번호,
  위치도 들어 있다. 받은 로그를 남에게 넘기거나 공개하지 말 것. 보내는 사람에게는 설명서(dashcam-log-sharing)에 적어 두었다.
- 보드는 자기가 보낸 프레임을 듣지 못한다. 그래서 여기에도 없다.

꺼내기: python -m openpilot.selfdrive.carrot.b1_log rlog.zst [rlog.zst …] > lowcan.csv
맥 앱 Carrot CAN이 남기는 CSV와 같은 칸이다. 시각은 보드가 받은 때이고, detail이 snapshot인 줄은 보드가 기억하던 마지막 값이다.
"""
import csv
import struct
import sys
import time

from openpilot.selfdrive.carrot.b1_can import Frame

SERVICE = 'customReservedRawData2'
HEAD, RECORD = struct.Struct('<4sBIH'), struct.Struct('<IIB')   # 이름, 전체 읽기인가, 첫 순번, 개수 / 번호(비트31 확장, 비트30 RTR), 보드 시각 ms, 길이
MAGIC = b'LCN1'


def pack(frames, snapshot):
  return HEAD.pack(MAGIC, bool(snapshot), frames[0].seq, len(frames)) + b''.join(
    RECORD.pack(f.address | f.extended << 31 | f.remote << 30, f.board_ms & 0xFFFFFFFF, len(f.data)) + bytes(f.data) for f in frames)


def unpack(payload):
  """(전체 읽기인가, [Frame]). 저속 CAN이 아니거나 깨졌으면 None."""
  if len(payload) < HEAD.size or payload[:4] != MAGIC:
    return None
  _, snapshot, seq, count = HEAD.unpack_from(payload)
  at, out = HEAD.size, []
  for i in range(count):
    if at + RECORD.size > len(payload):
      return None
    ident, ms, size = RECORD.unpack_from(payload, at)
    data = payload[at + RECORD.size:at + RECORD.size + size]
    if len(data) != size:
      return None
    out.append(Frame(ident & 0x1FFFFFFF, data, bool(ident >> 31), bool(ident >> 30 & 1), 0 if snapshot else seq + i, ms))
    at += RECORD.size + size
  return bool(snapshot), out


class Tape:
  """받은 프레임을 rlog로 보낸다. 여기서 무엇이 잘못되어도 보드 연결과 차량 명령에는 영향이 없다."""
  def __init__(self, log=lambda s: None, send=None):
    self.log, self.send, self.broken = log, send, False

  def take(self, frames, snapshot):
    if self.broken or not frames:
      return
    try:
      if self.send is None:   # 처음 쓸 때 연다. 시동을 켜지 않는 동안에는 아무것도 만들지 않는다
        self.send = publisher()
      self.send(pack(frames, snapshot))
    except Exception as e:
      self.broken = True
      self.log(f'b1_log: 저속 CAN 기록을 그만둠 {type(e).__name__}')


def publisher():
  from openpilot.cereal import messaging
  pm = messaging.PubMaster([SERVICE])

  def send(payload):
    msg = messaging.new_message(SERVICE, size=len(payload), valid=True)
    setattr(msg, SERVICE, payload)
    pm.send(SERVICE, msg)
  return send


def rows(events):
  """rlog 이벤트들에서 (콤마 시계 초, 전체 읽기인가, Frame). 묶어 온 것은 보드 시각만큼 앞으로 되돌린다."""
  for e in events:
    if e.which() == SERVICE and (got := unpack(bytes(getattr(e, SERVICE)))):
      snapshot, frames = got
      for f in frames:
        late = 0 if snapshot else (frames[-1].board_ms - f.board_ms & 0xFFFFFFFF) / 1000
        yield e.logMonoTime / 1e9 - late, snapshot, f


def main(paths):
  import zstandard

  from openpilot.cereal import log
  out = csv.writer(sys.stdout)
  out.writerow('mac_time direction format id dlc data_hex result esp_us seq_or_token detail'.split())
  total = 0
  for path in paths:
    with open(path, 'rb') as f:
      raw = f.read()
    if raw[:4] == b'\x28\xb5\x2f\xfd':
      raw = zstandard.ZstdDecompressor().decompressobj().decompress(raw)
    events = list(log.Event.read_multiple_bytes(raw))
    wall = next((e.clocks.wallTimeNanos / 1e9 - e.logMonoTime / 1e9 for e in events if e.which() == 'clocks'), 0)
    for at, snapshot, f in rows(events):
      t = at + wall
      stamp = time.strftime('%H:%M:%S', time.localtime(t)) + f'.{int(t % 1 * 1000):03d}'
      total += 1
      kind, address = ('EXT', f'0x{f.address:08X}') if f.extended else ('STD', f'0x{f.address:03X}')
      out.writerow([stamp, 'RX', kind, address, len(f.data), f.data.hex(' ').upper(), '', f.board_ms * 1000, f.seq or '', 'snapshot' if snapshot else ''])
  print(f'저속 CAN {total}줄' if total else '이 로그에는 저속 CAN이 없습니다(보드가 없거나, 이 기능이 들어가기 전 로그)', file=sys.stderr)


if __name__ == '__main__':
  main(sys.argv[1:])
