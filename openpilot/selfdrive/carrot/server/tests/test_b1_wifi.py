"""B1 WiFi endpoints: GET /api/b1/intent, POST /api/b1/bsm.

Minimal port of the carrot-nnff test. The full B1 Monitor
(bluetooth/b1_monitor.py + tools/jetlink blink subsystem) is not ported
yet, so the intent tests use a FakeMonitor and the no-monitor case
expects 503; the blind-spot POST path is fully live.

The features package __init__ pulls in carrot_navi (needs compiled
msgq, absent in this VM), so the feature module is loaded through a
stubbed parent package like test_fcw_warning_api.py does.
"""
import asyncio
import json
import sys
from pathlib import Path
from types import ModuleType

import pytest
from aiohttp import web
from aiohttp.test_utils import TestClient, TestServer

from openpilot.selfdrive.carrot.bluetooth import model as b1_model


@pytest.fixture
def b1_wifi(monkeypatch, tmp_path):
  root = Path(__file__).resolve().parents[4]
  package = ModuleType("openpilot.selfdrive.carrot.server.features")
  package.__path__ = [str(root / "selfdrive/carrot/server/features")]
  monkeypatch.setitem(sys.modules, package.__name__, package)
  from openpilot.selfdrive.carrot.server.features import b1_wifi
  monkeypatch.setattr(b1_wifi, 'B1_CAR_PATH', str(tmp_path / 'fixture-b1-car.json'))
  monkeypatch.setattr(b1_wifi, 'B1_TIRES_PATH', str(tmp_path / 'b1-tires-last.json'))
  for state in (b1_wifi._b1_frames, b1_wifi._b1_car, b1_wifi._b1_tires_saved):
    state.clear()
  return b1_wifi


class FakeMonitor:
  def __init__(self, result=None):
    self.result = result if result is not None else {'op': 0, 'seq': 1, 'ttl_ms': 350, 'stamp': 0.0}
    self.acks = []

  def wifi_intent(self, ack):
    self.acks.append(ack)
    return dict(self.result)


def _app(b1_wifi, monitor=None):
  app = web.Application()
  if monitor is not None:
    app[b1_wifi.B1] = monitor
  b1_wifi.register(app)
  return app


def test_bsm_post_writes_state(b1_wifi, monkeypatch, tmp_path):
  state_path = tmp_path / 'carrot-b1-bsm.json'
  monkeypatch.setattr(b1_model, 'B1_BSM_PATH', state_path)

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      response = await client.post('/api/b1/bsm', json={'left': True, 'right': False})
      assert response.status == 200
      assert (await response.json()) == {'ok': True}
      assert json.loads(state_path.read_text())['left'] is True
      assert json.loads(state_path.read_text())['right'] is False
  asyncio.run(run())


def test_bsm_post_rejects_bad_body(b1_wifi):
  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      assert (await client.post('/api/b1/bsm', json={'left': 1, 'right': False})).status == 400
      assert (await client.post('/api/b1/bsm', json={'left': True, 'right': False, 'left_raw': [16]})).status == 400
      assert (await client.post('/api/b1/bsm', json={'left': True, 'right': False, 'left_raw': [16, 256]})).status == 400
      assert (await client.post('/api/b1/bsm', json={'left': True, 'right': False, 'left_id': -1})).status == 400
      assert (await client.post('/api/b1/bsm', data='not json')).status == 400
      assert (await client.post('/api/b1/bsm', data='x' * 2000)).status == 413
  asyncio.run(run())


def test_bsm_freshness_window(monkeypatch, tmp_path):
  state_path = tmp_path / 'carrot-b1-bsm.json'
  monkeypatch.setattr(b1_model, 'B1_BSM_PATH', state_path)
  b1_model.write_b1_bsm(True, False, now=100.0)
  assert b1_model.read_b1_bsm(now=101.5) == (True, False)
  assert b1_model.read_b1_bsm(now=102.5) == (False, False)
  assert b1_model.read_b1_bsm(now=99.0) == (False, False)


def test_intent_returns_monitor_result_and_validates_ack(b1_wifi):
  monitor = FakeMonitor({'op': 1, 'seq': 9, 'ttl_ms': 200, 'stamp': 12.5})

  async def run():
    async with TestClient(TestServer(_app(b1_wifi, monitor))) as client:
      response = await client.get('/api/b1/intent?ack=7')
      assert response.status == 200
      assert (await response.json()) == {'op': 1, 'seq': 9, 'ttl_ms': 200, 'stamp': 12.5}
      assert monitor.acks == [7]
      response = await client.get('/api/b1/intent')
      assert response.status == 200
      assert monitor.acks == [7, 0]
      assert (await client.get('/api/b1/intent?ack=abc')).status == 400
      assert (await client.get('/api/b1/intent?ack=-1')).status == 400
      assert (await client.get('/api/b1/intent?ack=70000')).status == 400
  asyncio.run(run())


def test_intent_without_monitor_is_unavailable(b1_wifi):
  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      assert (await client.get('/api/b1/intent')).status == 503
  asyncio.run(run())


def test_bsm_post_records_raw_bytes(b1_wifi, monkeypatch, tmp_path):
  state_path = tmp_path / 'carrot-b1-bsm.json'
  log_path = tmp_path / 'b1_bsm_raw.jsonl'
  monkeypatch.setattr(b1_model, 'B1_BSM_PATH', state_path)
  monkeypatch.setattr(b1_model, 'B1_BSM_RAW_LOG_PATH', log_path)

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      response = await client.post('/api/b1/bsm', json={
        'left': True, 'right': False, 't': 12.5,
        'left_raw': [16, 42], 'right_raw': [0, 7],
        'left_id': 0x1072C0B9, 'right_id': 0x1073205B})
      assert response.status == 200
      state = json.loads(state_path.read_text())
      assert state['left_raw'] == [16, 42]
      assert state['right_raw'] == [0, 7]
      record = json.loads(log_path.read_text().strip())
      assert record['left_raw'] == [16, 42]
      assert record['left_id'] == 0x1072C0B9
      assert record['board_t'] == 12.5
  asyncio.run(run())


def test_frames_post_and_get(b1_wifi):
  b1_wifi._b1_frames.clear()

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      response = await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x102E0042, 't': 1.0, 'data': [0xE0, 75, 202, 120, 0, 0, 0, 0]},
        {'id': 0x10814001, 't': 1.0, 'data': [0x20, 128, 64, 0]},
      ]})
      assert response.status == 200
      body = await (await client.get('/api/b1/frames')).json()
      by_id = {f['id']: f for f in body['frames']}
      assert by_id[0x102E0042]['data'][3] == 120
      assert by_id[0x10814001]['age'] < 5
      # Same masked id replaces the previous sample (module byte ignored)
      await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x102E0099, 'data': [0xE0, 76, 202, 121, 0, 0, 0, 0]}]})
      body = await (await client.get('/api/b1/frames')).json()
      assert len(body['frames']) == 2
      # Validation
      assert (await client.post('/api/b1/frames', json={'frames': []})).status == 400
      assert (await client.post('/api/b1/frames', json={'frames': [
        {'id': -1, 'data': [0]}]})).status == 400
      assert (await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x102E0000, 'data': [256]}]})).status == 400
      assert (await client.post('/api/b1/frames', data='x' * 40000)).status == 413
      # rx18: a full 128-frame batch is accepted, 129 is not.
      batch = [{'id': 0x102E0000 + i, 't': 1.0, 'data': [1, 2, 3]} for i in range(128)]
      assert (await client.post('/api/b1/frames', json={'frames': batch, 'dropped': 7})).status == 200
      assert (await client.post('/api/b1/frames', json={'frames': batch + batch[:1]})).status == 400
      assert (await client.post('/api/b1/frames', json={'frames': batch[:1], 'dropped': -1})).status == 400

  asyncio.run(run())


def test_frames_post_writes_tpms_and_range_for_the_cluster(b1_wifi, monkeypatch, tmp_path):
  # Trailblazer 2026-12-25: TPMS 24 24 3e 3d 3e 3f -> FL248/RL244/FR248/RR252 kPa;
  # range low17/64 -> 224 km. The cluster reads /dev/shm/b1-car.json (here tmp).
  car_path = tmp_path / 'b1-car.json'
  monkeypatch.setattr(b1_wifi, 'B1_CAR_PATH', str(car_path))
  b1_wifi._b1_frames.clear()
  b1_wifi._b1_car.clear()

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      response = await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x103D4040, 'data': [0x24, 0x24, 0x3e, 0x3d, 0x3e, 0x3f]},
        {'id': 0x10448060, 'data': [0x00, 0x38, 0x00]},
      ]})
      assert response.status == 200
      body = await (await client.get('/api/b1/frames')).json()
      assert {f['id'] for f in body['frames']} == {0x103D4040, 0x10448060}  # frames path unchanged
      # Invalid bit (byte0 MSB) and all-zero frames keep the last reading.
      await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x103D4040, 'data': [0xa4, 0x24, 0x10, 0x10, 0x10, 0x10]},
        {'id': 0x10448060, 'data': [0, 0, 0]},
      ]})

  asyncio.run(run())
  car = json.loads(car_path.read_text())
  assert car['tiresKpa'] == {'fl': 248, 'fr': 248, 'rl': 244, 'rr': 252}
  assert car['rangeKm'] == 224.0
  assert car['mono'] == car['tiresKpaMono'] == car['rangeKmMono']


def test_frames_raw_recording_appends_every_frame(b1_wifi, monkeypatch, tmp_path):
  # Raw capture: with the marker present every POSTed frame is appended
  # (same id twice = two lines, no latest-only collapse, no polling).
  marker = tmp_path / 'b1-raw-record.on'
  log = tmp_path / 'b1-raw-capture.jsonl'
  monkeypatch.setattr(b1_wifi, 'B1_RAW_MARKER', str(marker))
  monkeypatch.setattr(b1_wifi, 'B1_RAW_LOG', str(log))
  b1_wifi._b1_frames.clear()

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      # No marker: nothing recorded.
      body = await (await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x10414040, 't': 1.0, 'data': [1]}]})).json()
      assert body['recorded'] == 0 and not log.exists()
      marker.touch()
      body = await (await client.post('/api/b1/frames', json={'dropped': 42, 'frames': [
        {'id': 0x10414040, 't': 2.0, 'data': [2]},
        {'id': 0x10414040, 't': 2.1, 'data': [0]},
      ]})).json()
      assert body['recorded'] == 2
      body = await (await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x10630040, 't': 3.0, 'data': [8]}]})).json()
      assert body['recorded'] == 1

  asyncio.run(run())
  lines = [json.loads(x) for x in log.read_text().splitlines()]
  assert [x['data'] for x in lines] == [[2], [0], [8]]
  assert [x['board_t'] for x in lines] == [2.0, 2.1, 3.0]
  assert [x['dropped'] for x in lines] == [42, 42, None]
  assert lines[0]['seq'] < lines[1]['seq'] < lines[2]['seq']


TIRES = {'id': 0x103D4040, 'data': [0x24, 0x24, 0x3e, 0x3d, 0x3e, 0x3f]}
RANGE = {'id': 0x10448060, 'data': [0x00, 0x38, 0x00]}


def _forget(b1_wifi):
  """What a reboot or a server restart loses."""
  for state in (b1_wifi._b1_frames, b1_wifi._b1_car, b1_wifi._b1_tires_saved):
    state.clear()
  Path(b1_wifi.B1_CAR_PATH).unlink(missing_ok=True)


def test_tires_survive_a_restart_and_the_range_frame_after_it(b1_wifi):
  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      await client.post('/api/b1/frames', json={'frames': [TIRES]})
    _forget(b1_wifi)
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      frames = (await (await client.get('/api/b1/frames')).json())['frames']
      assert [(f['id'], f['data'][2:]) for f in frames] == [(0x103D4000, TIRES['data'][2:])]
      # the first range frame rewrites the file: the pressures must still be in it
      await client.post('/api/b1/frames', json={'frames': [RANGE]})
      # and a waking car's empty frame does not push the good one out for the page
      await client.post('/api/b1/frames', json={'frames': [{'id': 0x103D4040, 'data': [0] * 6}]})
      frames = (await (await client.get('/api/b1/frames')).json())['frames']
      assert next(f for f in frames if f['id'] == 0x103D4000)['data'][2:] == TIRES['data'][2:]

  asyncio.run(run())
  car = json.loads(Path(b1_wifi.B1_CAR_PATH).read_text())
  assert car['tiresKpa'] == {'fl': 248, 'fr': 248, 'rl': 244, 'rr': 252} and car['rangeKm'] == 224.0


@pytest.mark.parametrize('content', [
  None, '', '[]', '{"wall": 1.0, "tiresKpa": {"fl": 248, "fr": 248, "rl": 244, "rr": 252}}',   # 1970: too old
  '{"wall": 9e12, "tiresKpa": {"fl": 248, "fr": 248, "rl": 244, "rr": 252}}',                 # from the future
  'BAD'])
def test_a_missing_old_or_broken_tires_file_is_ignored(b1_wifi, content):
  if content == 'BAD':
    content = json.dumps({'wall': b1_wifi.time.time(), 'tiresKpa': {'fl': 'x', 'fr': 1, 'rl': 1, 'rr': 1}})
  if content is not None:
    Path(b1_wifi.B1_TIRES_PATH).write_text(content)
  assert not b1_wifi.restore_tires()
  assert not b1_wifi._b1_car and not b1_wifi._b1_frames


def test_unchanged_tires_are_not_written_again_at_once(b1_wifi):
  b1_wifi._b1_car['tiresKpa'] = {'fl': 248, 'fr': 248, 'rl': 244, 'rr': 252}
  b1_wifi._save_tires(100.0)
  Path(b1_wifi.B1_TIRES_PATH).unlink()
  b1_wifi._save_tires(200.0)
  assert not Path(b1_wifi.B1_TIRES_PATH).exists()
  b1_wifi._save_tires(500.0)
  assert Path(b1_wifi.B1_TIRES_PATH).exists()


def test_frames_go_to_the_drive_log_only_while_onroad(b1_wifi, monkeypatch):
  got = []

  class Tape:
    broken = False
    def take(self, frames, snapshot):
      got.append(([(f.address, f.data, f.extended, f.board_ms) for f in frames], snapshot))

  monkeypatch.setattr(b1_wifi, '_tape', Tape())
  onroad = [False]
  monkeypatch.setattr(b1_wifi, '_onroad', lambda: onroad[0])

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      await client.post('/api/b1/frames', json={'frames': [{'id': 0x1020C040, 't': 1.5, 'data': [1, 2]}]})
      assert got == []   # parked: nothing taped
      onroad[0] = True
      await client.post('/api/b1/frames', json={'frames': [
        {'id': 0x1020C040, 't': 2.0, 'data': [3]},
        {'id': 0x123, 'data': [4]}]})
  asyncio.run(run())
  assert got == [([(0x1020C040, b'\x03', True, 2000), (0x123, b'\x04', False, got[0][0][1][3])], False)]


def test_late_and_repeated_batches(b1_wifi, monkeypatch, tmp_path):
  # rx24 sends again what did not get through: late frames keep their own time, a repeated batch counts once.
  (tmp_path / 'on').touch()
  log = tmp_path / 'log'
  monkeypatch.setattr(b1_wifi, 'B1_RAW_MARKER', str(tmp_path / 'on'))
  monkeypatch.setattr(b1_wifi, 'B1_RAW_LOG', str(log))
  monkeypatch.setattr(b1_wifi, '_b1_last_batch', None)
  b1_wifi._b1_frames.clear()
  sent = {'now': 100.0, 'batch': 'a-1', 'frames': [{'id': 0x10414040, 't': 80.0, 'data': [1]}, {'id': 0x10630040, 't': 99.0, 'data': [2]}]}

  async def run():
    async with TestClient(TestServer(_app(b1_wifi))) as client:
      before = b1_wifi.time.time()
      assert (await (await client.post('/api/b1/frames', json=sent)).json())['recorded'] == 2
      assert (await (await client.post('/api/b1/frames', json=sent)).json())['recorded'] == 0
      assert (await (await client.post('/api/b1/frames', json={**sent, 'batch': 'a-2'})).json())['recorded'] == 2
      lines = [json.loads(x) for x in log.read_text().splitlines()]
      assert len(lines) == 4
      assert -21 < lines[0]['wall'] - before < -19 and -2 < lines[1]['wall'] - before < 0
      live = (await (await client.get('/api/b1/frames')).json())['frames']
      assert [f['id'] for f in live] == [0x10630000] or [f['id'] for f in live] == [0x10630040]   # 20 s old is not now
  asyncio.run(run())
