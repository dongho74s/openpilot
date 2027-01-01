from __future__ import annotations

import asyncio
import json
import os

from openpilot.cereal import log
from openpilot.selfdrive.carrot.server.features import around_cars, viz_can

S = 1_000_000_000


def _event(service, **lead):
  msg = log.Event.new_message(logMonoTime=1, valid=True)
  if service == 'carState':
    msg.init('carState').vEgo = lead['v']
  else:
    msg.init('radarState').leadOne = lead
  return msg.to_bytes()


class _Drive:
  """Writes the detector's file and asks for the message, at a clock of its own."""
  def __init__(self, path, v):
    self.path, self.now, self.v, self.n = path, 100 * S, v, 0
    self.around = around_cars.AroundCars(str(path), lambda: self.now)
    self.around.reader.mono = lambda: self.now / S

  def picture(self, *cars, after=1.0, lead=None):
    self.now += int(after * S)
    self.n += 1
    self.path.write_text(json.dumps({'mode': 'display_only', 'recorded_monotonic_ns': self.now, 'timestamp_eof': self.now, 'camera': 'road',
      'detections': [{'id': i, 'voted_kind': kind, 'conf': 0.8, 'cx': 0.5, 'w': 0.1, 'forward': x, 'lateral': y} for i, kind, x, y in cars]}))
    os.utime(self.path, ns=(self.n, self.n))
    self.around.hear('carState', _event('carState', v=self.v), log)
    self.around.hear('radarState', _event('radarState', **(lead or {'status': False})), log)
    return self.read()

  def read(self):
    data = self.around.message()
    return json.loads(data) if data else None


def test_cars_are_told_from_the_camera_with_their_speed(tmp_path):
  d = _Drive(tmp_path / 'latest.json', 10.0)
  assert d.picture((1, 'car', 30.0, 3.5), (2, 'truck', 40.0, -3.5)) == {'cars': [], 'lead': None}     # seen once only
  told = d.picture((1, 'car', 30.0, 3.5), (2, 'truck', 20.0, -3.5))
  cars = {c['kind']: c for c in told['cars']}
  assert abs(cars['car']['x'] - 30) < 0.01 and abs(cars['car']['y'] - 3.5) < 0.01 and cars['car']['speed'] == 10.0 and cars['car']['faces'] == 1
  assert cars['truck']['speed'] < 5 and cars['truck']['y'] < 0


def test_the_lead_is_not_told_twice_and_one_from_nowhere_is_put_right(tmp_path):
  d = _Drive(tmp_path / 'latest.json', 10.0)
  lead = {'status': True, 'dRel': 28.5, 'yRel': 0.0, 'radar': False}
  d.picture((1, 'car', 30.0, 0.0), lead=lead)
  assert d.picture((1, 'car', 30.0, 0.0), lead=lead) == {'cars': [], 'lead': None}
  d = _Drive(tmp_path / 'latest.json', 0.0)
  lead = {'status': True, 'dRel': 14.0, 'yRel': 0.0, 'radar': False}
  d.picture((1, 'car', 7.0, 1.8), lead=lead)
  told = d.picture((1, 'car', 7.0, 1.8), lead=lead)
  assert told['cars'] == [] and abs(told['lead']['x'] - 7) < 0.1 and abs(told['lead']['y'] - 1.8) < 0.1
  d.around.hear('radarState', _event('radarState', **(lead | {'radar': True})), log)
  assert d.read()['lead'] is None                                                                     # a radar's stays


def test_silence_without_the_detector_or_the_car(tmp_path):
  d = _Drive(tmp_path / 'latest.json', 10.0)
  d.around.hear('carState', _event('carState', v=10.0), log)
  assert d.read() is None
  d.picture((1, 'car', 30.0, 3.5))
  assert d.picture((1, 'car', 30.0, 3.5))['cars']
  d.now += 2 * S
  assert d.read() is None


def test_only_a_page_that_asks_gets_them(monkeypatch):
  from openpilot.selfdrive.carrot.server.tests.test_viz_can import _Messaging
  asked = []

  class Fake:
    def hear(self, service, _payload, _log):
      asked.append(service)
      raise RuntimeError('unreadable')

    def message(self):
      return b'{"cars":[],"lead":null}'
  monkeypatch.setattr(viz_can, '_around_cars', Fake)

  class Ws:
    closed = False

    def __init__(self):
      self.names = []

    async def send_bytes(self, data):
      self.names.append(data[1:1 + data[0]].decode())

  async def run():
    hub, plain, wants = viz_can.VizHub(_Messaging(lambda name: name.encode(), []), log), Ws(), Ws()
    await hub.register(plain, 'viz+navi')
    await asyncio.sleep(0.15)
    assert not asked
    await hub.register(wants, 'viz+navi', True)
    await asyncio.sleep(0.5)
    hub.unregister(wants)
    hub.unregister(plain)
    await asyncio.wait_for(hub.task, 1.0)
    return hub, plain, wants
  hub, plain, wants = asyncio.run(run())
  assert viz_can.AROUND_NAME not in plain.names and wants.names.count(viz_can.AROUND_NAME) >= 2
  assert set(asked) <= {'carState', 'radarState'} and 'carState' in wants.names and not hub.around_clients


def test_the_light_goes_with_its_seconds(monkeypatch):
  import json
  def at(age, remain=5):
    monkeypatch.setattr(viz_can.time, 'monotonic', lambda: 100.0 + age)
    raw = viz_can.traffic_light_payload({'TrafficLight': json.dumps({'lamp': 'red', 'remain': remain, 'distance': 30, 'ts': 100.0})})
    return raw and json.loads(raw)
  assert at(2.25) == {'lamp': 'red', 'remain': 3, 'left': 2.75, 'age': 2.25, 'ts': 100.0, 'distance': 30, 'source': ''}
  assert at(5.9)['remain'] == 0 and at(6.1) is None
  assert at(9.0, 40)['remain'] == 31 and at(10.5, 40) is None


def test_another_lamp_without_seconds_takes_the_old_one_away():
  from types import SimpleNamespace
  from unittest.mock import Mock
  from openpilot.selfdrive.carrot.carrot_man import CarrotMan
  man = SimpleNamespace(params_memory=Mock())
  CarrotMan._put_traffic_light(man, 'red', 0)
  CarrotMan._put_traffic_light(man, 'red', 12)
  CarrotMan._put_traffic_light(man, 'red', 0)
  man.params_memory.remove.assert_not_called()
  CarrotMan._put_traffic_light(man, 'green', 0)
  CarrotMan._put_traffic_light(man, 'green', 0)
  man.params_memory.remove.assert_called_once_with('TrafficLight')


def test_the_rear_sensors_for_the_page(tmp_path):
  import json
  from openpilot.selfdrive.carrot.cluster.cluster_rear_park import RearParkReader
  now, path = [50.0], tmp_path / 'rear.json'
  reader = RearParkReader(str(path), lambda: now[0])
  assert viz_can.rear_park_payload(reader) is None
  path.write_text(json.dumps({'mono': 50.0, 'data': '10232000'}))
  now[0] = 50.1
  assert json.loads(viz_can.rear_park_payload(reader)) == {'cm': 35, 'zones': [0, 2, 0, 0]}
  now[0] = 51.5
  assert viz_can.rear_park_payload(reader) is None, 'the board is gone'
