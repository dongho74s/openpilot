"""보드에 붙기 전에 빠른 블루투스 간격을 알리는지."""
import asyncio

import pytest

from openpilot.selfdrive.carrot import b1_can, b1_link

ADDRESS = '02:00:00:00:00:09'


def test_packet_asks_for_10_to_15_ms_and_a_4_second_timeout():
  assert b1_link.packet(ADDRESS).hex() == '3500' + '0000' + '1100' + '0100' + '090000000002' + '01' + '0800' + '0c00' + '0000' + '9001'


class Quiet(b1_can.Board):
  """D-Bus 없이 찾기와 붙기의 차례만 적는다."""
  def __init__(self, did, connected=False):
    super().__init__(b'\0' * 32)
    self.did, self.up = did, connected

  async def _find(self):
    self.found = ADDRESS
    return 'hci0', 'board', dict.fromkeys((b1_can.META, b1_can.TX, b1_can.RX), 'x') if self.up else {}

  async def _call(self, path, interface, method, *a, **k):
    self.did.append(method)
    self.up = True


def helper(did, fail=None):
  class P:
    async def wait(self):
      if fail == 'hang':
        raise asyncio.TimeoutError
      return 1 if fail == 'refused' else 0

  async def start(*command, **k):
    did.append(command)
    if fail == 'missing':
      raise FileNotFoundError
    return P()
  return start


@pytest.mark.parametrize('fail', [None, 'refused', 'hang', 'missing'])
def test_the_interval_is_told_before_connecting_and_never_blocks_it(monkeypatch, fail):
  did = []
  monkeypatch.setattr(b1_can.asyncio, 'create_subprocess_exec', helper(did, fail))
  asyncio.run(Quiet(did)._connect())
  assert did[1:] == ['Connect'] and did[0][:2] == ('sudo', '-n') and did[0][-2].endswith('b1_link.py') and did[0][-1] == ADDRESS


def test_a_board_already_connected_is_left_alone(monkeypatch):
  did = []
  monkeypatch.setattr(b1_can.asyncio, 'create_subprocess_exec', helper(did))
  asyncio.run(Quiet(did, connected=True)._connect())
  assert did == []


def test_a_board_is_found_by_name_or_address_not_only_by_service_uuid():
  # 광고에 서비스 UUID가 없으면 이름으로, 주소를 알면 그 보드만 본다. 옛 보드 기록에 속지 않는다.
  any_board = b1_can.Board(b'', address=None)
  assert any_board._is_board({'Name': 'Carrot-B1', 'RSSI': -60, 'Address': ADDRESS})
  assert any_board._is_board({'UUIDs': [b1_can.SERVICE], 'Connected': True, 'Address': ADDRESS})
  assert not any_board._is_board({'Name': 'Carrot-B1', 'Address': ADDRESS})   # 안 보이는 옛 기록
  assert not any_board._is_board({'Name': '다른기기', 'RSSI': -40, 'Address': ADDRESS})
  mine = b1_can.Board(b'', address=ADDRESS)
  assert mine._is_board({'Address': ADDRESS})   # 신호 세기가 지워져도 아는 주소는 붙어 본다
  assert not mine._is_board({'Name': 'Carrot-B1', 'RSSI': -40, 'Address': '02:00:00:00:00:08'})
