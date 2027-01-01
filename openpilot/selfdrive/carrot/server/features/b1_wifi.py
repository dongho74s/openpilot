"""Carrot B1 WiFi endpoints: GET /api/b1/intent, POST /api/b1/bsm, /api/b1/frames.

The dual-transport B1 board (CarrotB1_Dual.ino) joins the comma hotspot
and polls /api/b1/intent every 100 ms for the lane-change intent, and
POSTs blind-spot state to /api/b1/bsm. See the board file's header for
the full contract (op values, the Monitor's shared seq counter, the
350 ms lease).

Trust model (same as the board header note): WiFi commands are NOT
HMAC-signed like BLE. Trust comes from the hotspot being private
(password-protected). Anyone on the hotspot could send intents — which
is no wider than the web UI already served on :7000 to the same
network. The port-80 listener below therefore binds ONLY to the
hotspot address (192.168.43.1), never 0.0.0.0: a board can only reach
it by joining the comma hotspot, and the endpoint is unreachable from
any other interface.
"""
import asyncio
import json
import os
import time

from aiohttp import web

from openpilot.selfdrive.carrot.bluetooth.model import write_b1_bsm
from openpilot.selfdrive.carrot.server.features.bluetooth import B1

# Must match openpilot/system/ui/lib/wifi_manager.py::TETHERING_IP_ADDRESS
# and the board's COMMA_IP in CarrotB1_Dual.ino (Android tether default).
# Kept as a literal here so this module stays importable without the
# NetworkManager/DBus stack wifi_manager pulls in.
HOTSPOT_IP = "192.168.43.1"
HOTSPOT_HTTP_PORT = 80
BSM_MAX_BYTES = 1024
# rx18 (2026-12-27): batches grow 32 -> 128 frames. The low-speed bus runs
# ~150 frames/s, so 32-frame batches needed ~5 POST/s over a modem-sleeping
# WiFi link with a 150 ms timeout; most POSTs timed out and the capture kept
# only ~4% of frames (one 32-frame batch every ~3 s). 128-frame batches need
# ~1.2 POST/s. Old boards sending <=32 still work unchanged.
FRAMES_MAX_COUNT = 128
FRAMES_MAX_BYTES = 32768
# r5-expand firmware forwards watched low-CAN frames raw (HVAC/audio/analog);
# latest sample per masked id (last byte = sender module) is kept in memory
# for the vehicle-state page. Display only: nothing here feeds control.
_b1_frames = {}

# Tire pressures and distance-to-empty for the external cluster, which cannot
# poll HTTP: frames_post decodes those two low-CAN frames (same fields as
# b1_remote.FIELDS: id masked with 0x03FFFF00, an invalid bit, all-zero frames
# dropped so a waking car does not blank the last reading) and leaves the
# latest values in shared memory. The BLE path's car.json TPMS went stale
# while this WiFi path stayed fresh (Trailblazer, 2026-12-25), so the cluster
# reads this file. Display only.
B1_CAR_PATH = "/dev/shm/b1-car.json"
TPMS_ID, RANGE_ID = 0x3D4000, 0x448000
TIRES_FRAME = 0x103D4000   # TPMS_ID as the page and _b1_frames key it
_b1_car = {}
# The car sends tire pressures only every 1.5-2.5 min, and both the values above and shared memory are empty after a
# reboot or a restart of this server. The last pressures are kept on disk with their wall time, so the display starts
# with them instead of a blank until the next frame.
B1_TIRES_PATH = "/data/b1-tires-last.json"
B1_TIRES_KEEP_S = 12 * 3600.0
B1_TIRES_SAVE_S = 300.0
_b1_tires_saved = {}

# Raw capture (2026-12-26): the polling recorder missed short command
# pulses (door lock / mirror / remote start). When the marker file
# exists, every frame the board POSTs is appended frame-by-frame to a
# jsonl log instead of only keeping the latest sample per id. Touch
# the marker to start, remove it to stop; nothing is recorded by
# default so the disk does not fill during normal driving.
B1_RAW_MARKER = "/data/b1-raw-record.on"
B1_RAW_LOG = "/data/b1-raw-capture.jsonl"
_b1_raw_seq = 0
# rx24 keeps frames while the link stalls and sends a failed batch again: "now" (board clock) tells how old each frame
# is, "batch" names the batch so one whose answer got lost is not counted twice. Older boards send neither.
LATE_MAX_S, LIVE_MAX_S = 60, 5   # older than LIVE_MAX_S is recorded, but is not the car's state now
_b1_last_batch = None
_b1_board = {}

# Drive log (2026-12-27, from leehyuk1108): while the ignition is on, every
# frame the board POSTs also goes into the rlog (b1_log.Tape), unfiltered.
# The rx board sends all frames only over this WiFi path (BLE carries a
# watched subset), so this is where the full low-speed CAN is taped; the
# BLE side tapes only for tx boards (b1_remote.drive_stream). The log then
# contains the car Wi-Fi password and smart-key signals: do not share it
# (docs/user/ko/dashcam-log-sharing.md).
_tape = None
_b1_log_seq = 0
_params = None


def _onroad():
  global _params
  try:
    if _params is None:
      from openpilot.common.params import Params
      _params = Params()
    return bool(_params.get_bool("IsOnroad"))
  except Exception:
    return False


def _tape_frames(frames, now):
  global _tape, _b1_log_seq
  if not _onroad():
    return 0
  try:
    if _tape is None:
      from openpilot.selfdrive.carrot.b1_log import Tape
      _tape = Tape()
    from openpilot.selfdrive.carrot.b1_can import Frame
    out = []
    for f in frames:
      _b1_log_seq += 1
      t = f.get('t')
      out.append(Frame(f['id'], bytes(f['data']), f['id'] > 0x7FF, False,
                       _b1_log_seq, int(t * 1000) if t is not None else int(now * 1000)))
    _tape.take(out, False)
    return len(out)
  except Exception:
    return 0   # logging must never break frame reception


def _record_raw_frames(frames, now, dropped=None):
  global _b1_raw_seq
  if not os.path.exists(B1_RAW_MARKER):
    return 0
  lines = []
  for f in frames:
    wall, at = time.time() - f.get('age', 0), now - f.get('age', 0)
    _b1_raw_seq += 1
    # 'dropped' is the board's cumulative queue-overflow counter at POST
    # time; recording it per frame makes capture gaps attributable after
    # the fact instead of silently looking like a quiet bus.
    lines.append(json.dumps({'seq': _b1_raw_seq, 'wall': round(wall, 3),
                             'mono': round(at, 3), 'id': f['id'],
                             'board_t': f.get('t'), 'data': f['data'],
                             'dropped': dropped}))
  try:
    with open(B1_RAW_LOG, 'a') as fh:
      fh.write('\n'.join(lines) + '\n')
  except OSError:
    return 0
  return len(lines)


def _decode_b1_car(fid, data):
  """{'tiresKpa': {...}} or {'rangeKm': km} for the two frames, else None."""
  ident = fid & 0x03FFFF00
  if not any(data):
    return None
  if ident == TPMS_ID:
    # 6 bytes; byte0 MSB is the invalid bit, bytes 2..5 are FL/RL/FR/RR x4 kPa.
    if len(data) != 6 or data[0] & 0x80:
      return None
    return {'tiresKpa': {'fl': data[2] * 4, 'fr': data[4] * 4, 'rl': data[3] * 4, 'rr': data[5] * 4}}
  if ident == RANGE_ID:
    raw = int.from_bytes(bytes(data), 'big')
    if raw & (1 << 17):
      return None
    return {'rangeKm': round((raw & 0x1FFFF) / 64.0, 1)}
  return None


def _write_b1_car(now):
  tmp = B1_CAR_PATH + '.tmp'
  with open(tmp, 'w') as f:
    json.dump({'mono': now, **_b1_car}, f)
  os.replace(tmp, B1_CAR_PATH)


def _save_tires(now):
  """Keep the newest pressures on disk: when they change, else every B1_TIRES_SAVE_S."""
  tires = _b1_car['tiresKpa']
  if _b1_tires_saved.get('tires') == tires and now - _b1_tires_saved['mono'] < B1_TIRES_SAVE_S:
    return
  tmp = B1_TIRES_PATH + '.tmp'
  with open(tmp, 'w') as f:
    json.dump({'wall': time.time(), 'tiresKpa': tires}, f)
  os.replace(tmp, B1_TIRES_PATH)
  _b1_tires_saved.update(tires=dict(tires), mono=now)


def restore_tires():
  """Start with the last pressures at their real age; a missing, broken or too old file changes nothing."""
  if 'tiresKpa' in _b1_car:
    return False
  try:
    with open(B1_TIRES_PATH) as f:
      saved = json.load(f)
    age, tires = time.time() - saved['wall'], saved['tiresKpa']
    if not 0.0 <= age <= B1_TIRES_KEEP_S:
      return False
    tires = {key: tires[key] for key in ('fl', 'fr', 'rl', 'rr')}
    if not all(type(value) is int and 0 <= value <= 1020 for value in tires.values()):
      return False
    now = time.monotonic()
    _b1_car.update(tiresKpa=tires, tiresKpaMono=now - age)   # negative right after a boot: older than the clock
    _b1_frames[TIRES_FRAME] = {'id': TIRES_FRAME, 'at': now - age,   # for the vehicle-state page
                               'data': [0, 0, *(tires[key] // 4 for key in ('fl', 'rl', 'fr', 'rr'))]}
    _write_b1_car(now)
  except (OSError, ValueError, KeyError, TypeError):
    return False
  return True


def _monitor(request):
  monitor = request.app.get(B1)
  if monitor is None:
    raise web.HTTPServiceUnavailable(text='b1 monitor not running')
  return monitor


async def intent(request):
  raw_ack = request.query.get('ack', '0')
  try:
    ack = int(raw_ack)
  except ValueError:
    raise web.HTTPBadRequest(text='ack must be an integer') from None
  if not 0 <= ack <= 65535:
    raise web.HTTPBadRequest(text='ack out of range') from None
  return web.json_response(_monitor(request).wifi_intent(ack))


async def bsm(request):
  if request.content_length is not None and request.content_length > BSM_MAX_BYTES:
    raise web.HTTPRequestEntityTooLarge(max_size=BSM_MAX_BYTES, actual_size=request.content_length)
  raw = await request.content.read(BSM_MAX_BYTES + 1)
  if len(raw) > BSM_MAX_BYTES:
    raise web.HTTPRequestEntityTooLarge(max_size=BSM_MAX_BYTES, actual_size=len(raw))
  try:
    body = json.loads(raw)
  except (ValueError, UnicodeDecodeError):
    raise web.HTTPBadRequest(text='invalid JSON') from None
  if not isinstance(body, dict) or type(body.get('left')) is not bool or type(body.get('right')) is not bool:
    raise web.HTTPBadRequest(text='left/right must be booleans') from None
  for key in ('left_raw', 'right_raw'):
    value = body.get(key)
    if value is not None and not (isinstance(value, list) and len(value) == 2 and
                                  all(type(b) is int and 0 <= b <= 255 for b in value)):
      raise web.HTTPBadRequest(text=f'{key} must be [byte, byte] or null') from None
  for key in ('left_id', 'right_id'):
    value = body.get(key)
    if value is not None and not (type(value) is int and 0 <= value <= 0x1FFFFFFF):
      raise web.HTTPBadRequest(text=f'{key} must be a CAN id or null') from None
  board_t = body.get('t')
  if board_t is not None and type(board_t) not in (int, float):
    raise web.HTTPBadRequest(text='t must be a number') from None
  write_b1_bsm(body['left'], body['right'], left_raw=body.get('left_raw'),
               right_raw=body.get('right_raw'), left_id=body.get('left_id'),
               right_id=body.get('right_id'), board_t=board_t)
  return web.json_response({'ok': True})


async def frames_post(request):
  if request.content_length is not None and request.content_length > FRAMES_MAX_BYTES:
    raise web.HTTPRequestEntityTooLarge(max_size=FRAMES_MAX_BYTES, actual_size=request.content_length)
  raw = await request.content.read(FRAMES_MAX_BYTES + 1)
  if len(raw) > FRAMES_MAX_BYTES:
    raise web.HTTPRequestEntityTooLarge(max_size=FRAMES_MAX_BYTES, actual_size=len(raw))
  try:
    body = json.loads(raw)
  except (ValueError, UnicodeDecodeError):
    raise web.HTTPBadRequest(text='invalid JSON') from None
  frames = body.get('frames') if isinstance(body, dict) else None
  if not isinstance(frames, list) or not 1 <= len(frames) <= FRAMES_MAX_COUNT:
    raise web.HTTPBadRequest(text=f'frames must be a list of 1..{FRAMES_MAX_COUNT}') from None
  dropped = body.get('dropped')
  if dropped is not None and not (type(dropped) is int and dropped >= 0):
    raise web.HTTPBadRequest(text='dropped must be a non-negative integer') from None
  now, board_now, batch = time.monotonic(), body.get('now'), body.get('batch')
  for f in frames:
    if not isinstance(f, dict):
      raise web.HTTPBadRequest(text='frame must be an object') from None
    fid, data = f.get('id'), f.get('data')
    if type(fid) is not int or not 0 <= fid <= 0x1FFFFFFF:
      raise web.HTTPBadRequest(text='id must be a CAN id') from None
    if not (isinstance(data, list) and 1 <= len(data) <= 8 and
            all(type(b) is int and 0 <= b <= 255 for b in data)):
      raise web.HTTPBadRequest(text='data must be 1..8 bytes') from None
    if f.get('t') is not None and type(f['t']) not in (int, float):
      raise web.HTTPBadRequest(text='t must be a number') from None
  global _b1_last_batch
  if type(batch) is str and batch == _b1_last_batch:
    return web.json_response({'ok': True, 'stored': 0, 'recorded': 0, 'repeated': True})
  _b1_last_batch = batch if type(batch) is str else None
  _b1_board.update({'at': now, 'dropped': dropped, 'vbat': body.get('vbat'),
                    'heap': body.get('heap'), 'wifi_restarts': body.get('wifi_restarts')})
  for f in frames:
    late = board_now - f['t'] if type(board_now) in (int, float) and f.get('t') is not None else 0
    f['age'] = late if 0 <= late <= LATE_MAX_S else 0
    if f['age'] > LIVE_MAX_S:
      continue
    fid, data = f['id'], f['data']
    decoded = _decode_b1_car(fid, data)
    # an empty or invalid pressure frame (the car waking up) must not push the last good one out
    if decoded is not None or fid & 0x03FFFF00 != TPMS_ID or fid & ~0xFF not in _b1_frames:
      _b1_frames[fid & ~0xFF] = {'id': fid, 'data': data, 'at': now}
    if decoded is not None:
      _b1_car.update(decoded)
      # Each value's own stamp: a fresh range frame must not make old tire
      # pressures look fresh (they only arrive every 1.5-2.5 min).
      for key in decoded:
        _b1_car[key + 'Mono'] = now
      try:
        _write_b1_car(now)
      except OSError:
        pass  # the cluster just keeps its last reading; frames still stored
      if 'tiresKpa' in decoded:
        try:
          _save_tires(now)
        except OSError:
          pass
  recorded = _record_raw_frames(frames, now, dropped=dropped)
  _tape_frames(frames, now)
  return web.json_response({'ok': True, 'stored': len(frames), 'recorded': recorded})


async def frames_get(request):
  now = time.monotonic()
  return web.json_response({'frames': [
    {'id': f['id'], 'data': f['data'], 'age': round(now - f['at'], 3)}
    for f in _b1_frames.values()],
    'board': {**_b1_board, 'at': None, 'age': round(now - _b1_board['at'], 3)} if _b1_board else None})


def create_port80_app(monitor):
  """Minimal app for the hotspot-only :80 listener: B1 routes only.

  No static files, no other /api routes — a client on :80 can only poll
  intents and post blind-spot state. The app binds to HOTSPOT_IP only
  (see serve_port80); binding anything else would widen the trust zone.
  """
  app = web.Application()
  app[B1] = monitor
  app.router.add_get('/api/b1/intent', intent)
  app.router.add_post('/api/b1/bsm', bsm)
  app.router.add_post('/api/b1/frames', frames_post)
  app.router.add_get('/api/b1/frames', frames_get)
  return app


async def serve_port80(monitor):
  """Bind the B1-only app to the hotspot address, retrying until it sticks.

  The hotspot may come up after the server starts, so a failed bind is
  not fatal: log and retry. A bind failure never takes the :7000 web UI
  down — the board simply keeps working over BLE until WiFi is up.
  """
  while True:
    runner = web.AppRunner(create_port80_app(monitor))
    try:
      await runner.setup()
      await web.TCPSite(runner, HOTSPOT_IP, HOTSPOT_HTTP_PORT).start()
    except OSError as exc:
      await runner.cleanup()
      print(f"[b1_wifi] port {HOTSPOT_HTTP_PORT} on {HOTSPOT_IP} unavailable ({exc}); B1 WiFi disabled, retrying")
      await asyncio.sleep(30)
      continue
    print(f"[b1_wifi] serving /api/b1 on {HOTSPOT_IP}:{HOTSPOT_HTTP_PORT}")
    try:
      await asyncio.Event().wait()
    finally:
      await runner.cleanup()


def register(app):
  # Same routes on the main :7000 server (handy for debugging from a
  # phone on the hotspot); the board itself uses :80 (see serve_port80).
  app.router.add_get('/api/b1/intent', intent)
  app.router.add_post('/api/b1/bsm', bsm)
  app.router.add_post('/api/b1/frames', frames_post)
  app.router.add_get('/api/b1/frames', frames_get)

  async def _restore_tires(_app):
    restore_tires()

  async def _start_port80(app):
    monitor = app.get(B1)
    if monitor is None:
      return
    app['b1_port80_task'] = asyncio.create_task(serve_port80(monitor))

  async def _stop_port80(app):
    task = app.get('b1_port80_task')
    if task is not None:
      task.cancel()
      await asyncio.gather(task, return_exceptions=True)

  app.on_startup.append(_restore_tires)
  app.on_startup.append(_start_port80)
  app.on_cleanup.append(_stop_port80)
