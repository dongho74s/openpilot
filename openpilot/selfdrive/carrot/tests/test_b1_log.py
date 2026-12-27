"""b1_log: 보드가 받은 저속 CAN이 주행 로그에 그대로 들어갔다 나오는지."""
import io
import sys

from openpilot.cereal import log
from openpilot.cereal.services import SERVICE_LIST
from openpilot.selfdrive.carrot import b1_log
from openpilot.selfdrive.carrot.b1_can import Frame


def frame(address, data='00', ms=0, seq=0, extended=True, remote=False):
  return Frame(address, bytes.fromhex(data), extended, remote, seq, ms)


def event(payload, mono):
  e = log.Event.new_message(logMonoTime=mono, valid=True)
  setattr(e, b1_log.SERVICE, payload)
  return e


LIGHT = frame(0x1020C040, '2040242409', 5000, 7)


def test_frames_come_back_as_they_were():
  frames = [LIGHT, frame(0x10210040, '0011223344556677', 5020, 8), frame(0x13FFE040, '', 5040, 9)]
  snapshot, got = b1_log.unpack(b1_log.pack(frames, False))
  assert snapshot is False and got == frames
  assert b1_log.unpack(b1_log.pack([LIGHT], True))[0] is True


def test_everything_the_board_heard_is_kept():
  """차 주인 결정(2026-12-27): 거르지 않는다. 진단에 쓰는 11비트 번호와 데이터 없는 요청까지 받은 대로 남는다."""
  frames = [frame(0x10900080, '4142434445464748', 10, 1), frame(0x102AA080, '0102030405060708', 11, 2), frame(0x641, '075A9041', 12, 3, extended=False),
            frame(0x1020C040, '', 13, 4, remote=True)]
  assert b1_log.unpack(b1_log.pack(frames, False)) == (False, frames)


def test_broken_or_other_payloads_are_ignored():
  good = b1_log.pack([LIGHT], False)
  assert [b1_log.unpack(p) for p in (b'', b'{"type":1}', good[:-1], good[:12])] == [None] * 4


def test_the_place_in_the_log_is_saved_and_empty():
  """loggerd가 저장하는 자리이고, 다른 프로그램이 쓰는 두 자리(xiaoge)가 아니다."""
  assert SERVICE_LIST[b1_log.SERVICE].should_log and b1_log.SERVICE == 'customReservedRawData2'


def test_a_failure_stops_the_log_only():
  said, sent = [], []

  def send(payload):
    sent.append(payload)
    raise OSError
  tape = b1_log.Tape(said.append, send)
  tape.take([LIGHT], False)
  tape.take([LIGHT], False)
  assert tape.broken and len(sent) == 1 and len(said) == 1


def test_an_empty_packet_is_not_sent():
  sent = []
  tape = b1_log.Tape(send=sent.append)
  tape.take([], False)
  assert not sent and not tape.broken


def test_a_log_file_becomes_the_csv_of_the_mac_app(tmp_path, monkeypatch):
  clocks = log.Event.new_message(logMonoTime=10 ** 9)
  clocks.init('clocks').wallTimeNanos = 1_766_800_001 * 10 ** 9
  events = [clocks, event(b1_log.pack([LIGHT, frame(0x10210040, '01', 5040, 8)], False), 3 * 10 ** 9), event(b'{}', 4 * 10 ** 9),
            event(b1_log.pack([LIGHT], True), 5 * 10 ** 9)]
  path = tmp_path / 'rlog'
  path.write_bytes(b''.join(e.to_bytes() for e in events))
  out = io.StringIO()
  monkeypatch.setattr(sys, 'stdout', out)
  b1_log.main([str(path)])
  lines = [x.split(',') for x in out.getvalue().splitlines()]
  assert lines[0] == 'mac_time direction format id dlc data_hex result esp_us seq_or_token detail'.split(' ') and len(lines) == 4
  assert lines[1][1:] == ['RX', 'EXT', '0x1020C040', '5', '20 40 24 24 09', '', '5000000', '7', ''] and lines[3][-1] == 'snapshot'
  assert lines[1][0].endswith(':42.960') and lines[2][0].endswith(':43.000')   # 묶어 온 앞의 것은 그만큼 먼저 받은 것이다
