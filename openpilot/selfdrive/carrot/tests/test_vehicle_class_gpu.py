"""The cars around us found on the comma's GPU: who may use it, and when it is given back."""
import json
import random
import sys
import time
import types

import pytest

from openpilot.selfdrive.carrot import vehicle_class_gpu as G
from openpilot.selfdrive.carrot.vehicle_class_shadow import KindTracker

MB = 1000


class Params:
  def __init__(self, **on):
    self.on = on

  def get_bool(self, key):
    return bool(self.on.get(key))


def turned_on(folder, compiled='a', tested='a', ok=True, dm=True):
  (folder / 'gpu_enabled').write_text('1')
  (folder / G.IDENTITY).write_text(json.dumps({'compiled_sha256': compiled}))
  (folder / G.CHECK).write_text(json.dumps({'ok': ok, 'dm': dm, 'compiled_sha256': tested}))


def test_off_unless_turned_on_after_a_passed_test_of_this_very_network(tmp_path):
  assert not G.wanted(tmp_path)
  turned_on(tmp_path)
  assert G.wanted(tmp_path)
  turned_on(tmp_path, compiled='b')
  assert not G.wanted(tmp_path)
  turned_on(tmp_path, ok=False)
  assert not G.wanted(tmp_path)
  turned_on(tmp_path)
  (tmp_path / 'gpu_enabled').write_text('0')
  assert not G.wanted(tmp_path)
  turned_on(tmp_path)
  (tmp_path / G.CHECK).write_text('[broken')
  assert not G.wanted(tmp_path)


def test_only_while_the_egpu_drives():
  assert G.may_use_gpu(Params(UsbGpuActive=True))
  assert not G.may_use_gpu(Params())
  for key in ('UsbGpuLoading', 'InternalModelSwitching', 'IsDriverViewEnabled'):
    assert not G.may_use_gpu(Params(UsbGpuActive=True, **{key: True}))


def test_missed_pictures():
  m = G.Missed()
  assert m.trouble(0.0) == 'modelV2 silent'
  for k in range(100):
    m.hear('modelV2', k, k / 20)
    m.hear('driverStateV2', 500 + k, k / 20)
  assert m.trouble(5.0) is None
  for k in range(100, 110):                 # driver monitoring does every other picture
    m.hear('modelV2', k, k / 20)
    m.hear('driverStateV2', 500 + 2 * k - 100, k / 20)
  assert m.trouble(5.5).startswith('driverStateV2 missed')
  for k in range(110, 125):
    m.hear('modelV2', k, k / 20)
  assert m.trouble(6.25) == 'driverStateV2 silent'


def test_cameras_started_again_are_no_trouble():
  m = G.Missed()
  for k in range(60):
    m.hear('modelV2', 9000 + k, k / 20)
  m.hear('modelV2', 3, 3.0)
  assert m.trouble(3.0) is None


def test_gpu_after_a_calm_while_and_back_at_once():
  j = G.Judge(dm_tested=True)
  ask = lambda now, on, allowed=True, trouble=None, memory=MB, dm=True, fault=None: j.choose(now, on, allowed, trouble, memory, dm, fault)  # noqa: E731
  assert ask(0, False) == 'cpu' and ask(9.9, False) == 'cpu' and ask(10.1, False) == 'gpu'
  assert ask(20, True) == 'gpu'
  assert ask(21, True, allowed=False) == 'cpu' and j.given_up is None, "the eGPU went: not its fault"
  assert ask(22, False) == 'cpu' and ask(32.1, False) == 'gpu'
  assert ask(33, True, trouble='driverStateV2 missed 4') == 'cpu'
  assert ask(99, False) == 'cpu' and ask(999, False) == 'cpu', "for the rest of the drive"


@pytest.mark.parametrize('why', [{'memory': 100}, {'fault': 'worker silent'}, {'dm': True, 'tested': False}])
def test_gives_up(why):
  j = G.Judge(why.get('tested', True))
  assert j.choose(0, True, True, None, why.get('memory', MB), why.get('dm', False), why.get('fault')) == 'cpu'
  assert j.given_up


def test_trouble_starts_the_calm_over():
  j = G.Judge(True)
  j.choose(0, False, True, None, MB, True)
  j.choose(8, False, True, 'modelV2 missed 3', MB, True)
  assert j.choose(12, False, True, None, MB, True) == 'cpu' and j.choose(22.1, False, True, None, MB, True) == 'gpu'
  assert G.Judge(False).choose(99, False, True, None, MB, True) == 'cpu', "never tested with driver monitoring"


def test_share_of_the_gpu():
  assert G.delay(0.05, 0.01, 0.03) == pytest.approx(0.15)
  gpu = 0.15
  assert gpu / (gpu + G.delay(0.17, 0.01, gpu)) <= G.GPU_SHARE + 0.01


def heard(name, count, every=1, took=0.01):
  return [(name, k * every, took) for k in range(count)]


def test_verdict():
  good = heard('modelV2', 600, took=0.037) + heard('driverStateV2', 600)
  base = G.summary(good)
  assert base['modelV2']['missed'] == 0 and G.verdict(base, G.summary(good), 4.8) == []
  assert G.verdict(base, G.summary(heard('modelV2', 600) + heard('driverStateV2', 300, every=2)), 4.8)
  assert G.verdict(base, G.summary(heard('modelV2', 600) + heard('driverStateV2', 600, took=0.045)), 4.8)
  assert G.verdict(base, G.summary(good), 1.0)
  assert G.verdict(base, G.summary(heard('modelV2', 600)), 4.8), "driver monitoring went away in between"
  assert G.verdict({}, {}, 4.8)


def test_supervisor_changes_the_worker_and_stops_it(tmp_path, monkeypatch):
  """The loop itself: CPU, GPU once calm, CPU for good when driver monitoring misses pictures, nothing left running."""
  clock, started, running = [0.0], [], []
  params = Params(UsbGpuActive=True)

  class Child:
    def __init__(self, target, _folder):
      assert not running, "never both"
      self.target, self.started = target, clock[0]
      started.append(target)
      running.append(self)
      self.process = types.SimpleNamespace(exitcode=None)

    def alive(self):
      return True

    def stop(self):
      running.remove(self)

  class Listener:
    def take(self):
      k = round(clock[0] * 10)
      yield 'modelV2', 2 * k, 0.0
      yield 'modelV2', 2 * k + 1, 0.0
      yield 'driverStateV2', 2 * k, 0.0
      if clock[0] < 30:
        yield 'driverStateV2', 2 * k + 1, 0.0
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', types.SimpleNamespace(Params=lambda: params))
  monkeypatch.setitem(sys.modules, 'openpilot.common.swaglog', types.SimpleNamespace(cloudlog=types.SimpleNamespace(event=lambda *a, **k: None)))
  monkeypatch.setattr(G, 'Child', Child)
  monkeypatch.setattr(G, 'Listener', Listener)
  monkeypatch.setattr(G, 'memory_mb', lambda: MB)
  monkeypatch.setattr(G, 'finding_since', lambda *_a: 0.1)
  monkeypatch.setattr(G, 'time', types.SimpleNamespace(monotonic=lambda: clock[0], sleep=lambda s: clock.__setitem__(0, clock[0] + s)))
  turned_on(tmp_path)
  (tmp_path / 'enabled').write_text('1')
  G.supervise(tmp_path, 60)
  assert started == [G._cpu_worker, G._worker, G._cpu_worker] and not running
  state = json.loads((tmp_path / G.STATE).read_text())
  assert state['mode'] == 'cpu' and 'driverStateV2' in state['given_up'] and state['monotonic_s'] < 31.5


def test_worker_process_is_gone_after_stop(tmp_path):
  child = G.Child(_sleeper, tmp_path)
  assert child.alive()
  child.stop()
  assert not child.process.is_alive()


def _sleeper(_folder):
  time.sleep(60)


def test_kinds_do_not_flicker_at_five_pictures_a_second():
  box = {'cx': 0.5, 'bottom': 0.6, 'w': 0.1, 'h': 0.1, 'conf': 0.9}
  t = KindTracker()
  for k in range(10):
    t.update([{**box, 'kind': 'car'}], k / 5)
  assert t.update([{**box, 'kind': 'truck'}], 2.0)[0]['voted_kind'] == 'car'
  assert t.update([{**box, 'kind': 'truck'}], 2.2)[0]['voted_kind'] == 'car'
  assert t.update([{**box, 'kind': 'truck'}], 2.41)[0]['voted_kind'] == 'truck'


def test_sightings_far_apart_tell_of_a_rider_also_at_five_a_second():
  box = {'cx': 0.5, 'bottom': 0.6, 'w': 0.1, 'h': 0.2, 'conf': 0.9}
  t = KindTracker()
  t.update([{**box, 'kind': 'ped'}], 0.0)
  for k in range(1, 6):
    out = t.update([{**box, 'kind': 'car'}], k / 5)
  assert out[0]['voted_kind'] == 'moto'


def follow(speed, start, ego, seconds, error=0.04, seed=3):
  """[(time, where it is, what the monitor draws)], a picture every 0.2 s with errors as the estimates have them."""
  sys.path.insert(0, str(__import__('pathlib').Path(__file__).resolve().parents[1] / 'cluster'))
  from cluster_camera_cars import CameraCars
  rng, cars, out = random.Random(seed), CameraCars(), []
  for k in range(int(seconds * 20)):
    t = k / 20
    x = start + (speed - ego) * t
    if k % 4 == 0:
      record = {'mode': 'display_only', 'timestamp_eof': int((100 + t) * 1e9), 'detections': [
        {'id': 1, 'voted_kind': 'car', 'conf': 0.8, 'forward': (x + 1.52) * (1 + rng.gauss(0, error)), 'lateral': -3.6}]}
    out.append((t, x, cars.update(record, int((100 + t) * 1e9), ego)))
  return out


@pytest.mark.parametrize('seed', range(40))
def test_an_oncoming_car_faces_us_before_it_is_gone(seed):
  drawn = follow(-50 / 3.6, 60, 50 / 3.6, 2.0, seed=seed)
  facing = [t for t, _x, cars in drawn if cars and cars[0].oncoming]
  assert next(t for t, _x, cars in drawn if cars) <= 0.25
  assert facing and facing[0] <= 1.45         # half of them by 0.8 s
  assert all(abs(cars[0].forward_m - x) < 8 for t, x, cars in drawn if cars and t > 0.8)


@pytest.mark.parametrize('seed', range(40))
@pytest.mark.parametrize('speed,ego', [(0.0, 0.0), (50 / 3.6, 50 / 3.6), (0.0, 30 / 3.6)])
def test_others_do_not(speed, ego, seed):
  drawn = follow(speed, 40, ego, 4.0, seed=seed)
  assert not any(cars and cars[0].oncoming for _t, _x, cars in drawn)


def test_one_missed_moment_does_not_make_it_blink():
  from cluster_camera_cars import CameraCars
  cars = CameraCars()
  tell = lambda t, *seen: {'mode': 'display_only', 'timestamp_eof': int(t * 1e9), 'detections': [  # noqa: E731
    {'id': i, 'voted_kind': 'car', 'conf': 0.8, 'forward': 20.0, 'lateral': 3.5} for i in seen]}
  for k in range(10):
    cars.update(tell(10 + k / 5, 1), int((10 + k / 5) * 1e9), 10)
  for k in (10, 11, 12):
    assert cars.update(tell(10 + k / 5), int((10 + k / 5) * 1e9), 10), "not seen for 0.6 s"
  for k in (13, 14):
    gone = cars.update(tell(10 + k / 5), int((10 + k / 5) * 1e9), 10)
  assert gone == ()


def bench(tmp_path, monkeypatch, dm_every=1, leaves_at=None):
  """The parked test with a stand-in car, worker and clock."""
  clock, children = [0.0], []
  fresh = lambda: leaves_at is None or clock[0] < leaves_at  # noqa: E731

  class Child:
    def __init__(self, target, folder):
      self.target, self.folder, self.started, self.stopped = target, folder, clock[0], False
      self.process = types.SimpleNamespace(exitcode=0)
      children.append(self)
      if target is G._prepare_worker:
        (tmp_path / G.COMPILED).write_bytes(b'net')
        (tmp_path / G.IDENTITY).write_text(json.dumps({'compiled_sha256': 'x'}))

    def alive(self):
      if self.target is G._prepare_worker:
        return clock[0] - self.started < 20
      k = int(clock[0] * 5)
      (self.folder if hasattr(self.folder, 'joinpath') else __import__('pathlib').Path(self.folder)).joinpath('latest.json').write_text(
        json.dumps({'frame_id': k, 'camera': 'road', 'gpu_ms': 30.0, 'recorded_monotonic_ns': int(clock[0] * 1e9) + 1}))
      return True

    def stop(self):
      self.stopped = True

  class Listener:
    last = -1

    def take(self):
      now = round(clock[0] * 20)
      busy = any(c.target is G._worker and not c.stopped for c in children)
      for k in range(Listener.last + 1, now + 1):
        yield 'modelV2', k, 0.037
        if not busy or k % dm_every == 0:
          yield 'driverStateV2', k, 0.01
      Listener.last = now
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', types.SimpleNamespace(Params=lambda: Params(UsbGpuActive=True)))
  monkeypatch.setitem(sys.modules, 'openpilot.system.manager.parked', types.SimpleNamespace(parked_fresh=fresh))
  monkeypatch.setattr(G, 'validate_artifact', lambda _d: None)
  monkeypatch.setattr(G, 'identity', lambda _d, _data: {'compiled_sha256': 'x'})
  monkeypatch.setattr(G, 'memory_mb', lambda: MB)
  monkeypatch.setattr(G, 'Child', Child)
  monkeypatch.setattr(G, 'Listener', Listener)
  monkeypatch.setattr(G, 'time', types.SimpleNamespace(monotonic=lambda: clock[0], sleep=lambda s: clock.__setitem__(0, clock[0] + s)))
  monkeypatch.setattr(G, 'DIRECTORY', tmp_path)
  return children


def test_the_parked_test_passes_and_can_be_turned_on(tmp_path, monkeypatch, capsys):
  children = bench(tmp_path, monkeypatch)
  with pytest.raises(SystemExit):
    G.main(['on'])
  result = G.test(tmp_path)
  assert result['ok'] and result['dm'] and result['hz'] == pytest.approx(5, abs=0.2)
  assert [c.target for c in children] == [G._prepare_worker, G._worker] and all(c.stopped for c in children)
  assert '합격이에요' in capsys.readouterr().out
  G.test(tmp_path)
  assert len(children) == 3, "prepared once"
  (tmp_path / 'gpu_enabled').write_text('1')
  assert G.wanted(tmp_path)


def test_the_parked_test_fails_when_driver_monitoring_halves(tmp_path, monkeypatch, capsys):
  bench(tmp_path, monkeypatch, dm_every=2)
  assert not G.test(tmp_path)['ok'] and '운전자 감시이' not in (said := capsys.readouterr().out) and '불합격' in said
  (tmp_path / 'gpu_enabled').write_text('1')
  assert not G.wanted(tmp_path)


@pytest.mark.parametrize('when', [5, 30, 50])
def test_leaving_p_ends_the_parked_test(tmp_path, monkeypatch, when):
  children = bench(tmp_path, monkeypatch, leaves_at=when)
  with pytest.raises(G.Moved):
    G.test(tmp_path)
  assert all(c.stopped for c in children) and not (tmp_path / G.CHECK).exists()
