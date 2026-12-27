import base64
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import hud_protocol as p
from hud_camera import preview_nv12, WIDTH, HEIGHT


def test_preview_preserves_full_camera_field_and_uv_order():
  width, height, stride = WIDTH * 2, HEIGHT * 2, WIDTH * 2 + 16
  y = np.arange(height * stride, dtype=np.uint8).reshape(height, stride)
  uv = np.zeros((height // 2, stride), np.uint8)
  uv[:, 0::2] = 71
  uv[:, 1::2] = 183
  frame = SimpleNamespace(width=width, height=height, stride=stride, uv_offset=height * stride,
                          data=y.tobytes() + uv.tobytes() + b'padding beyond NV12 planes')
  out = np.frombuffer(preview_nv12(frame), np.uint8)
  np.testing.assert_array_equal(out[:WIDTH * HEIGHT].reshape(HEIGHT, WIDTH), y[::2, :width:2])
  assert np.all(out[WIDTH * HEIGHT::2] == 71)
  assert np.all(out[WIDTH * HEIGHT + 1::2] == 183)


def test_stale_and_oversized_display_data_are_not_shown(tmp_path, monkeypatch):
  path = tmp_path / 'hud'
  monkeypatch.setattr(p, 'HUD_PACKET', path)
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  for data in (p.HEADER.pack(9.) + b'{"version":1}', b'x' * (p.MAX_HUD_BYTES + 20), b'bad'):
    path.write_bytes(data)
    monkeypatch.setattr(p, '_next_snapshot_read', 0.)
    assert p.read_snapshot() is None
  path.write_bytes(p.HEADER.pack(9.9) + json.dumps({'version':1, 'params':{}}).encode())
  monkeypatch.setattr(p, '_next_snapshot_read', 0.)
  assert p.read_snapshot()[1]['version'] == 1


def test_publisher_does_not_replay_stale_or_duplicate_snapshots(tmp_path, monkeypatch):
  publisher = object.__new__(p.Publisher)
  publisher.path = tmp_path / 'publisher'
  publisher.last_sent = 0.
  monkeypatch.setattr(p.time, 'monotonic', lambda: 10.)
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.9) + b'latest')
  assert publisher.packet() == b'latest'
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(8.) + b'stale')
  assert publisher.packet() is None
  publisher.path.write_bytes(p.HEADER.pack(9.99) + b'x' * (96 * 1024 + 1))
  assert publisher.packet() is None


def test_drive_start_is_moved_to_the_clock_of_the_jetson(monkeypatch):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  event = log.Event.new_message(deviceState={'started': True, 'startedMonoTime': int(4990e9)})
  value = {'sent': 5000., 'valid': {'deviceState': True}, 'alive': {'deviceState': True}, 'received': {'deviceState': 5000.},
           'mono': {'deviceState': int(5000e9)}, 'events': {'deviceState': base64.b64encode(event.to_bytes()).decode()}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (1500., value))  # The Jetson booted 3500 s after the comma.
  sm = hud.RemoteSubMaster(['deviceState'])
  sm.update()
  assert sm['deviceState'].startedMonoTime == int(1490e9)
  assert sm.logMonoTime['deviceState'] == int(1500e9)
  assert p.clock.shift == -3500.  # the camera's pictures go by it (hud_road.py)


def test_the_front_cameras_objects_come_along(monkeypatch):
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  empty = {'valid': {}, 'alive': {}, 'received': {}, 'mono': {}, 'events': {}}
  snapshot = [(10., {'sent': 10., **empty,
                      'gm_camera': [[0x421, '00' * 7 + 'ff', 7], [1, 'zz', 7], [2, '00', 7], 3, [4, '00' * 8, 1e999], [True, '00' * 8, 7]]})]
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  sm = hud.RemoteSubMaster(['carState'])
  assert sm.gm_camera_frames() == []
  sm.update()
  assert sm.gm_camera_frames() == [(0x421, bytes(7) + b'\xff', 7)]
  for other in (None, (11., {'sent': None}), (12., {'sent': 12., **empty}), (13., {'sent': 13., **empty, 'gm_camera': 'no'})):
    sm.objects, snapshot[0] = [1], other
    sm.update()
    assert sm.gm_camera_frames() == []


def test_after_a_gap_only_what_the_comma_still_says_is_there(monkeypatch):
  from openpilot.cereal import log
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools

  def packet(received, **events):
    names = {'carState': 'carState' in events, 'carOutput': 'carOutput' in events}
    raw = {name: base64.b64encode(log.Event.new_message(**{name: value}).to_bytes()).decode() for name, value in events.items()}
    return received, {'sent': received, 'valid': names, 'alive': names, 'received': dict.fromkeys(events, received),
                      'mono': dict.fromkeys(events, int(7e9)), 'events': raw}
  told = packet(10., carState={'vEgo': 22.}, carOutput={'actuatorsOutput': {'torque': .5}})
  snapshot = [told]
  monkeypatch.setattr(hud, 'read_snapshot', lambda: snapshot[0])
  sm = hud.RemoteSubMaster(['carState', 'carOutput'])
  sm.update()
  assert sm['carOutput'].actuatorsOutput.torque == .5
  snapshot[0] = None
  sm.update()
  sm.forget()
  assert not any(sm.alive.values()) and sm['carOutput'].actuatorsOutput.torque == sm['carState'].vEgo == 0
  snapshot[0] = packet(12., carState={'vEgo': 15.})  # a new connection, which has not heard carOutput yet
  sm.update()
  assert sm['carState'].vEgo == 15 and sm.updated['carState'] and sm['carOutput'].actuatorsOutput.torque == 0
  sm.forget()
  snapshot[0] = told  # the same connection only late: its packet has the messages from before as well
  sm.update()
  assert sm['carState'].vEgo == 22 and sm['carOutput'].actuatorsOutput.torque == .5


def test_the_junctions_go_first_when_there_is_too_much_to_send(monkeypatch):
  """They are for the drawing alone; the car's data are not."""
  monkeypatch.setattr(p, 'SERVICES', ())
  monkeypatch.setitem(sys.modules, 'openpilot.common.jetlink_status', SimpleNamespace(badge=lambda: None))
  empty = SimpleNamespace(read=lambda: None, rhythm=lambda: None, address=lambda: '', encode=lambda media: None)
  sm = SimpleNamespace(update=lambda timeout: None, recv_time={}, logMonoTime={}, valid={}, alive={})

  class Builder(p.SnapshotBuilder):
    keys, limit, junctions, objects = (), 4000, 0, 0

    def __init__(self):
      self.sm, self.cached, self.settings, self.host_release = sm, {'navRoute': 'n' * 1000, 'carState': 'c' * 1000}, {}, None
      self.next_params = self.next_send = 0.
      self.network = self.phone_media = self.phone_encoder = self.lamps = self.rear = empty

    def camera_previews(self):
      return {'road': 'r' * 500}

    def extend(self, record):
      record['junctions'] = {'t': 1., 'at': [[50., [[1.57, 9., 2]], 0.]] * self.junctions}
      record['gm_camera'] = [[0x421, '00' * 8, 7]] * self.objects

  for junctions, objects, left in ((1, 1, (True, True)), (500, 1, (False, True)), (1, 500, (False, False))):
    builder = Builder()
    builder.junctions, builder.objects = junctions, objects
    record = json.loads(builder.packet())
    assert (bool(record['junctions']), bool(record['gm_camera'])) == left and set(record['events']) == {'navRoute', 'carState'} and record['cameras']


@pytest.mark.parametrize('broken', [{'sent': None}, {'sent': 'now'}, {'sent': 1e999}, {'valid': 3}, {'alive': None}, {'events': []}, {'mono': 'x'},
                                    {'received': [1.]}])
def test_a_broken_snapshot_is_none_of_the_cars(monkeypatch, capsys, broken):
  import time
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  value = {'sent': 1., 'valid': {'carState': True}, 'alive': {'carState': True}, 'received': {'carState': 1.}, 'mono': {'carState': 5}, 'events': {}}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (time.monotonic(), {**value, **broken}))
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=0., heard=lambda shift: None))
  sm = hud.RemoteSubMaster(['carState'])
  for _ in range(3):
    sm.update()
  assert not sm.alive['carState'] and not sm.valid['carState'] and capsys.readouterr().err.count('snapshot') == 1


@pytest.mark.parametrize('name, odd', [('received', 'x'), ('received', None), ('mono', 1e999), ('mono', [5])])
def test_a_broken_time_of_one_service_is_not_that_of_the_others(monkeypatch, name, odd):
  import time
  from tools.jetlink import hud  # noqa: TID251 - top-level JetLink tools
  both = {'carState': True, 'modelV2': True}
  value = {'sent': 1., 'valid': both, 'alive': both, 'received': {'carState': 1., 'modelV2': 1.}, 'mono': {'carState': 5, 'modelV2': 5}, 'events': {}}
  value[name] = {**value[name], 'modelV2': odd}
  monkeypatch.setattr(hud, 'read_snapshot', lambda: (time.monotonic(), value))
  monkeypatch.setattr(hud, 'clock', SimpleNamespace(shift=0., heard=lambda shift: None))
  sm = hud.RemoteSubMaster(['modelV2', 'carState'])
  sm.update()
  assert sm.alive['carState'] and sm.valid['carState'] and not sm.alive['modelV2'] and not sm.valid['modelV2']
