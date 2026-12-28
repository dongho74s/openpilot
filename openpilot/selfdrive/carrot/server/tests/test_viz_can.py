from __future__ import annotations

import asyncio
import gc
import struct
import time
import weakref

from openpilot.cereal import log
from openpilot.selfdrive.carrot.server.features import viz_can
from openpilot.selfdrive.carrot.server.features.viz_can import (CAN_NAME, OPT_IN_SERVICES, SERVICE_INTERVALS, WANTED, VizHub, extract, mux,
                                                            pack_raw, pack_raw_fast, pack_records)


def _unpack(payload: bytes):
  assert payload[:3] == b'VC\x02'
  count = struct.unpack_from('<H', payload, 3)[0]
  assert len(payload) == 5 + 14 * count
  out = []
  for i in range(count):
    bus, addr, age, n = struct.unpack_from('<BHHB', payload, 5 + 14 * i)
    data = payload[5 + 14 * i + 6:5 + 14 * i + 14]
    assert data[n:] == b'\0' * (8 - n)
    out.append((bus, addr, age, data[:n]))
  return out


def _can_event(mono, frames):
  msg = log.Event.new_message(logMonoTime=mono, valid=True)
  msg.init('can', len(frames))
  for i, (addr, src, dat) in enumerate(frames):
    msg.can[i].address = addr; msg.can[i].src = src; msg.can[i].dat = dat
  return msg.to_bytes()


def test_records_keep_wanted_frames_with_age():
  now = 10_000_000_000
  batches = [
    (now - 30_000_000, [(0x421, b'\x01' * 8, 1), (0x421, b'\x02' * 8, 0), (0x184, b'\x00' * 8, 1)]),
    (now - 5_000_000, [(0x510, b'\x03' * 3, 2), (0x3FC, b'\x04' * 8, 0), (0x461, b'\x05' * 8, 129), (0x135, b'\x06' * 12, 1)]),
  ]
  assert _unpack(pack_records(batches, now)) == [(1, 0x421, 30, b'\x01' * 8), (2, 0x510, 5, b'\x03' * 3), (0, 0x3FC, 5, b'\x04' * 8)]
  assert pack_records([(0, [(0x184, b'\x00' * 8, 1)])], 0) is None


def test_fast_path_matches_pycapnp_path():
  raws = [
    _can_event(1_000_000, [(0x421, 1, b'\x11' * 8), (0x184, 1, b'\x22' * 8), (0x510, 2, b'\x33' * 3), (0x427, 0, b'\x44' * 8)]),
    _can_event(2_000_000, []),
    _can_event(3_000_000, [(0x135, 1, b''), (0x3FC, 0, b'\x55' * 8), (0x352, 1, b'\x66' * 12), (0x461, 129, b'\x77' * 8)]),
  ]
  now = 9_000_000
  ok, fast = pack_raw_fast(raws, now)
  assert ok
  slow = pack_records(extract(raws, log), now)
  assert fast == slow
  assert _unpack(fast) == [(1, 0x421, 8, b'\x11' * 8), (2, 0x510, 8, b'\x33' * 3), (1, 0x135, 6, b''), (0, 0x3FC, 6, b'\x55' * 8)]


def test_unexpected_layout_falls_back():
  raw = _can_event(5, [(0x421, 1, b'\x01' * 8)])
  ok, _ = pack_raw_fast([raw[:-8]], 10)                 # truncated message
  assert not ok
  assert pack_raw([raw], log, 5) == pack_records(extract([raw], log), 5)


def test_wanted_sets_cover_live_view_inputs():
  assert {0x420, 0x421, 0x426, 0x427, 0x441, 0x446, 0x350, 0x352, 0x354, 0x355, 0x135, 0x461, 0x474} <= WANTED[1]
  assert 0x3FC in WANTED[0] and 0x510 in WANTED[2]


class _Sock:
  def __init__(self, name, feed):
    self.name, self.feed, self.reads = name, feed, 0
  def receive(self, non_blocking=True):     # like msgq SubSocket: no close() method
    self.reads += 1
    return self.feed(self.name)


class _Messaging:
  def __init__(self, feed, can_raws):
    self.feed, self.can_raws, self.socks, self.drains = feed, can_raws, {}, 0
  def sub_sock(self, name, conflate=False):
    self.socks[name] = _Sock(name, self.feed)
    return self.socks[name]
  def drain_sock_raw(self, sock):
    self.drains += 1
    out, self.can_raws[:] = list(self.can_raws), []
    return out


class _WS:
  def __init__(self):
    self.closed, self.sent = False, []
  async def send_bytes(self, data):
    self.sent.append(data)


def _demux(frame):
  n = frame[0]
  return frame[1:1 + n].decode(), frame[1 + n:]


def test_viz_hub_multiplexes_services_and_can_at_fixed_cadence():
  can = [_can_event(1_000_000, [(0x421, 1, b'\x11' * 8)])]
  fake = _Messaging(lambda name: None if name == 'radarState' else name.encode(), can)   # radarState silent
  hub, viz, raw_can, viz_navi = VizHub(fake, log), _WS(), _WS(), _WS()

  async def run():
    await hub.register(viz, 'viz'); await hub.register(raw_can, 'can'); await hub.register(viz_navi, 'viz+navi')
    await asyncio.sleep(0.45)
    hub.unregister(viz); hub.unregister(raw_can); hub.unregister(viz_navi)
    await asyncio.wait_for(hub.task, 1.0)
  asyncio.run(run())

  names = [_demux(f)[0] for f in viz.sent]
  assert names.count(CAN_NAME) == 1 and raw_can.sent == [_demux(viz.sent[names.index(CAN_NAME)])[1]]
  assert 'radarState' not in names and 4 <= names.count('carState') <= 6 and 1 <= names.count('selfdriveState') <= 2
  # a silent service is still read only at its own cadence (no fast retry loop)
  assert fake.socks['radarState'].reads <= 0.45 / SERVICE_INTERVALS['radarState'] + 1
  assert 1 <= names.count('carrotMan') <= 0.45 / SERVICE_INTERVALS['carrotMan'] + 1
  # carrotNavi carries the whole route polyline: once a second, and only to a client that asked for it (?navi=1)
  navi_names = [_demux(f)[0] for f in viz_navi.sent]
  assert 'carrotNavi' not in names and SERVICE_INTERVALS['carrotNavi'] >= 1.0 and navi_names.count('carrotNavi') == 1
  assert 'navInstructionCarrot' not in names and navi_names.count('navInstructionCarrot') == names.count('carrotMan')
  # what is painted on the road and the plan's light: only for the pretty mode too
  assert not {'roadMarks', 'longitudinalPlan'} & set(names)
  assert navi_names.count('roadMarks') == names.count('carState')
  assert {_demux(f)[1] for f in viz_navi.sent if _demux(f)[0] == 'roadMarks'} == {b'roadMarks'}   # the event untouched
  assert 1 <= navi_names.count('longitudinalPlan') <= 0.45 / SERVICE_INTERVALS['longitudinalPlan'] + 1
  assert [n for n in navi_names if n not in OPT_IN_SERVICES] == names
  assert mux('carState', b'xy') == b'\x08carStatexy'


def test_viz_hub_slows_down_when_the_car_is_off():
  fake = _Messaging(lambda name: None, [])                 # nothing published, no CAN
  hub, viz = VizHub(fake, log), _WS()

  async def run():
    await hub.register(viz, 'viz')
    await asyncio.sleep(3.6)
    hub.unregister(viz)
    await asyncio.wait_for(hub.task, 1.0)
  asyncio.run(run())

  # ~2 s at 10 Hz, then 2 Hz: far fewer reads than 3.6 s at 10 Hz (36); CAN is not read at all once idle
  assert viz.sent == [] and fake.socks['carState'].reads <= 26
  assert fake.drains <= 22 and fake.socks['modelV2'].reads <= 22


def test_viz_hub_says_that_the_road_marks_are_looked_at(tmp_path, monkeypatch):
  touched = []

  class Wanted:
    def touch(self):
      touched.append(1)
      raise PermissionError                               # whatever happens, the stream goes on

  async def run(kinds, messaging, seconds):
    hub, clients = VizHub(messaging, log), [_WS() for _ in kinds]
    for ws, kind in zip(clients, kinds, strict=True):
      await hub.register(ws, kind)
    await asyncio.sleep(seconds)
    for ws in clients:
      hub.unregister(ws)
    await asyncio.wait_for(hub.task, 1.0)
    return clients

  def on():
    return _Messaging(lambda name: name.encode(), [])

  wanted = tmp_path / 'road-marks-wanted'
  monkeypatch.setattr(viz_can, 'MARKS_WANTED', wanted)
  asyncio.run(run(['viz', 'can'], on(), 0.25))
  assert not wanted.exists()                              # the 3D view and the phone app do not draw them
  asyncio.run(run(['viz+navi'], _Messaging(lambda name: None, []), 0.25))
  assert not wanted.exists()                              # the car is off
  asyncio.run(run(['viz', 'viz+navi'], on(), 0.25))
  assert wanted.exists()                                  # and it stays there: its reader looks at its age
  monkeypatch.setattr(viz_can, 'MARKS_WANTED', tmp_path / 'nowhere' / 'road-marks-wanted')
  assert asyncio.run(run(['viz+navi'], on(), 0.25))[0].sent
  monkeypatch.setattr(viz_can, 'MARKS_WANTED', Wanted())
  assert len(asyncio.run(run(['viz+navi'], on(), 1.35))[0].sent) > 20
  assert len(touched) == 2                                # once a second


def test_ws_viz_sends_carrot_navi_only_when_asked():
  from aiohttp import web
  from aiohttp.test_utils import TestClient, TestServer

  async def run():
    app = web.Application()
    viz_can.register(app)
    app['viz_hub'] = VizHub(_Messaging(lambda name: name.encode(), []), log)
    async with TestClient(TestServer(app)) as client:
      async def frames(path):
        ws = await client.ws_connect(path)
        hello = await ws.receive_json()
        names, end = [], asyncio.get_running_loop().time() + 0.45      # frames keep coming: collect for a fixed window
        try:
          while (left := end - asyncio.get_running_loop().time()) > 0:
            msg = await asyncio.wait_for(ws.receive(), left)
            if msg.type != web.WSMsgType.BINARY:
              break
            names.append(_demux(msg.data)[0])
        except asyncio.TimeoutError:
          pass
        await ws.close()
        return hello, names
      plain_hello, plain = await frames('/ws/viz')
      navi_hello, navi = await frames('/ws/viz?navi=1')
    return plain_hello, plain, navi_hello, navi

  plain_hello, plain, navi_hello, navi = asyncio.run(run())
  assert 'carrotNavi' not in plain_hello['services'] and 'carrotNavi' not in plain and 'carState' in plain
  assert navi_hello['services']['carrotNavi'] == SERVICE_INTERVALS['carrotNavi'] and navi.count('carrotNavi') == 1
  assert 'navInstructionCarrot' not in plain_hello['services'] and 'navInstructionCarrot' not in plain
  assert navi_hello['services']['navInstructionCarrot'] == SERVICE_INTERVALS['carrotMan']
  assert navi.count('navInstructionCarrot') == navi.count('carrotMan') >= 1
  for name in ('roadMarks', 'longitudinalPlan'):
    assert name not in plain_hello['services'] and name not in plain
    assert navi_hello['services'][name] == SERVICE_INTERVALS[name] and name in navi


def _names(ws):
  return [_demux(f)[0] for f in ws.sent]


def test_a_web_service_that_cannot_be_read_rests_and_the_phone_goes_on(monkeypatch):
  monkeypatch.setattr(viz_can, 'RETRY_S', 0.3)

  class Broken(_Messaging):
    tries, broken = 0, True
    def sub_sock(self, name, conflate=False):
      if name == 'roadMarks':
        self.tries += 1
        if self.broken:
          raise RuntimeError('no such service')
      return super().sub_sock(name, conflate)

  def feed(name):
    if name == 'longitudinalPlan' and fake.broken:
      raise RuntimeError('cannot be read')
    return name.encode()

  fake = Broken(feed, [])
  hub, phone, page = VizHub(fake, log), _WS(), _WS()

  async def run():
    await hub.register(phone, 'viz'); await hub.register(page, 'viz+navi')
    await asyncio.sleep(0.75)
    assert not hub.task.done()
    before = list(_names(page)), fake.tries
    fake.broken = False
    await asyncio.sleep(0.75)
    hub.unregister(phone); hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
    return before
  (names, tries) = asyncio.run(run())
  assert 13 <= _names(phone).count('carState') <= 16
  assert names.count('carState') >= 6 and not {'roadMarks', 'longitudinalPlan'} & set(names)
  assert 2 <= tries <= 3                                  # not every tick
  assert _names(page).count('roadMarks') >= 3 and 'longitudinalPlan' in _names(page)


def test_a_slow_web_page_gets_the_newest_and_the_phone_does_not_wait_for_it():
  count: dict[str, int] = {}

  def feed(name):
    count[name] = count.get(name, 0) + 1
    return f'{name} {count[name]}'.encode()

  class Slow(_WS):
    async def send_bytes(self, data):
      if _demux(data)[0] == 'roadMarks':
        await gate.wait()
      await super().send_bytes(data)

  can = [_can_event(1_000_000, [(0x421, 1, b'\x11' * 8)])]
  hub, phone, page = VizHub(_Messaging(feed, can), log), _WS(), Slow()

  async def run():
    global gate
    gate = asyncio.Event()
    await hub.register(page, 'viz+navi'); await hub.register(phone, 'viz')
    await asyncio.sleep(0.75)
    during = _names(phone).count('carState'), len(page.sent), len(hub.outboxes[page].waiting)
    gate.set()
    await asyncio.sleep(0.02)
    after = [_demux(f)[1].decode() for f in page.sent if _demux(f)[0] in ('roadMarks', 'modelV2')]
    hub.unregister(phone); hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
    return during, after
  (seen, sent, waiting), after = asyncio.run(run())
  assert 7 <= seen <= 9 and CAN_NAME in _names(phone)
  assert sent < 12 and waiting <= len(SERVICE_INTERVALS) + 1      # nothing piles up
  marks, models = [[int(a.split()[1]) for a in after if a.startswith(name)] for name in ('roadMarks', 'modelV2')]
  assert marks[0] == 1 and marks[1] >= 7 and models[0] == 1 and models[1] >= 7      # then the newest at once
  assert not hub.clients and not hub.outboxes


def test_a_socket_that_cannot_be_read_is_let_go_of_at_once(monkeypatch):
  monkeypatch.setattr(viz_can, 'RETRY_S', 0.15)
  made = []

  class Watched(_Messaging):
    def sub_sock(self, name, conflate=False):
      sock = _Sock(name, self.feed)                         # msgq frees one with its last reference: nobody but the hub has it here
      if name == 'roadMarks':
        made.append(weakref.ref(sock))
      return sock

  def feed(name):
    if name == 'roadMarks' and len(made) == 1:
      raise RuntimeError('cannot be read')
    return name.encode()

  hub, phone, page = VizHub(Watched(feed, []), log), _WS(), _WS()

  async def run():
    await hub.register(phone, 'viz'); await hub.register(page, 'viz+navi')
    await asyncio.sleep(0.45)
    gc.collect()
    alive = [ref() is not None for ref in made]
    hub.unregister(phone); hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
    return alive
  assert asyncio.run(run()) == [False, True] and 'roadMarks' in _names(page)


def test_the_time_a_can_batch_waits_for_a_slow_web_page_makes_its_frames_older():
  class Slow(_WS):
    async def send_bytes(self, data):
      if _demux(data)[0] == 'carState':
        await gate.wait()
      await super().send_bytes(data)

  can, frame = [], bytes.fromhex('1108000000000000')
  hub, phone, page = VizHub(_Messaging(lambda name: name.encode(), can), log), _WS(), Slow()

  async def run():
    global gate
    gate = asyncio.Event()
    await hub.register(phone, 'viz'); await hub.register(page, 'viz+navi')
    now = time.monotonic_ns()
    can.extend(_can_event(now - ms * 1_000_000, [(0x421, 1, frame)]) for ms in (90, 50, 10))
    await asyncio.sleep(0.5)
    assert CAN_NAME in _names(phone) and CAN_NAME not in _names(page)
    gate.set()
    await asyncio.sleep(0.02)
    can.append(_can_event(time.monotonic_ns(), [(0x421, 1, frame)]))
    await asyncio.sleep(0.15)
    hub.unregister(phone); hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
  asyncio.run(run())
  (own, own2), (late, prompt) = ([_unpack(_demux(f)[1]) for f in ws.sent if _demux(f)[0] == CAN_NAME] for ws in (phone, page))
  assert [r[:2] + r[3:] for r in late] == [r[:2] + r[3:] for r in own] == [(1, 0x421, frame)] * 3      # only their age is another one
  waited = [a[2] - b[2] for a, b in zip(late, own, strict=True)]
  assert len(set(waited)) == 1 and 400 <= waited[0] <= 1500 and own[0][2] - own[2][2] == 80
  assert 0 <= prompt[0][2] - own2[0][2] <= 50
  batch = mux(CAN_NAME, pack_records([(0, [(0x421, frame, 1)])], 65_530_000_000))
  assert viz_can._older(batch, 0) is batch and _unpack(_demux(viz_can._older(batch, 2000))[1])[0][2] == 65535


def test_a_web_page_that_is_gone_is_forgotten_and_the_order_is_the_loops():
  class Gone(_WS):
    async def send_bytes(self, data):
      raise ConnectionResetError

  hub, gone, page, phone = VizHub(_Messaging(lambda name: name.encode(), []), log), Gone(), _WS(), _WS()

  async def run():
    for ws, kind in ((gone, 'viz+navi'), (page, 'viz+navi'), (phone, 'viz')):
      await hub.register(ws, kind)
    await asyncio.sleep(0.25)
    left = set(hub.clients)
    page.closed = True
    await asyncio.sleep(0.15)
    now = set(hub.clients), dict(hub.outboxes)
    hub.unregister(phone)
    await asyncio.wait_for(hub.task, 1.0)
    return left, now
  left, (clients, outboxes) = asyncio.run(run())
  assert left == {page, phone} and clients == {phone} and not outboxes
  assert _names(page)[:len(SERVICE_INTERVALS)] == list(SERVICE_INTERVALS)


def test_a_page_that_says_what_it_has_got_is_sent_no_more_than_gets_there():
  """a connection for 25 KB/s with room for a minute of it on the way: what comes out of there is new, and the big ones are compressed"""
  size = {'modelV2': 8800, 'roadMarks': 2500}

  class Pipe(_WS):
    way, squeezed = [], 0

    async def send_bytes(self, data, compress=None):       # it takes everything at once, as the kernel does
      self.squeezed += compress == 15
      self.way.append((data, len(data) // 2 if compress else len(data)))

  def feed(name):
    return f'{time.monotonic()} '.encode().ljust(size.get(name, 500), b'.')

  hub, page, late = VizHub(_Messaging(feed, []), log), Pipe(), []

  async def arrive(says):
    for count in range(1, 10_000):
      while not page.way:
        await asyncio.sleep(.002)
      data, much = page.way.pop(0)
      await asyncio.sleep(much / 25_000)
      late.append(time.monotonic() - float(_demux(data)[1].split()[0]))
      if says:
        hub.heard(page, f'got {count}')

  async def run(says):
    late.clear(); page.way.clear()
    await hub.register(page, 'viz+navi', 15)
    if says:
      hub.heard(page, 'got 0')
    there = asyncio.create_task(arrive(says))
    await asyncio.sleep(4)
    there.cancel(); hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
    return late[-10:]
  assert min(asyncio.run(run(False))) > 2 and not page.squeezed      # an older page: as before
  assert max(asyncio.run(run(True))) < 1.2 and page.squeezed > 5


def test_nothing_else_from_a_page_counts():
  hub, page = VizHub(_Messaging(lambda name: None, []), log), _WS()

  async def run():
    await hub.register(page, 'viz+navi')
    for text in ('', 'got', 'got x', 'got -1', 'hello 3', 'got \u0663'):
      hub.heard(page, text)
    hub.heard(_WS(), 'got 3')                                # nobody we know
    told = hub.outboxes[page].told
    hub.unregister(page)
    await asyncio.wait_for(hub.task, 1.0)
    return told
  assert asyncio.run(run()) is False
