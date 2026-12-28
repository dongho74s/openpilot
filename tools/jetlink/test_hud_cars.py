from pathlib import Path
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / part) for part in ('tools/jetlink', 'openpilot/selfdrive/carrot/cluster')]
from cluster_ar import FOCAL
import hud_cars as H


def picture(number=0, size=(1344, 760), stride=None, t=None):
  """bright on the left, blue on the right"""
  (w, h), line = size, stride or size[0] + 64
  y = np.zeros((h, line), np.uint8)
  y[:, :w // 2], y[:, w:] = 200, 99                          # what is beside the picture is not to be seen
  u, v = np.full((h // 2, line // 2), 128, np.uint8), np.full((h // 2, line // 2), 120, np.uint8)
  u[:, w // 4:] = 180
  return SimpleNamespace(frame_id=number, t=number / 20 if t is None else t, size=size, planes=[a.ravel() for a in (y, u, v)],
                         strides=(line, line // 2, line // 2))


@pytest.mark.parametrize('size, k, above, rows', [((1344, 760), 2, 0, 380), ((1928, 1208), 3, 18, 384)])
def test_every_camera_is_made_as_small_as_the_network_wants_it(size, k, above, rows):
  assert size in FOCAL
  out = np.full((3, H.HIGH, H.WIDE), 7, np.uint8)
  assert H.shrink(picture(size=size), out) == (k, above)
  wide = size[0] // k
  assert (out[0, :rows, :wide // 2 - 1] == 200).all() and (out[0, :rows, wide // 2 + 1:wide] == 0).all()
  assert (out[1, :rows, wide // 2 + 1:wide] == 180).all() and (out[2, :rows, :wide] == 120).all()
  assert (out[0, rows:] == 16).all() and (out[0, :, wide:] == 16).all() and (out[1:, rows:] == 128).all() and (out[1:, :, wide:] == 128).all()


def test_a_picture_that_is_none_is_refused():
  one = picture()
  one.strides = (one.strides[0], 100, 100)
  with pytest.raises(ValueError):
    H.shrink(one, np.zeros((3, H.HIGH, H.WIDE), np.uint8))


def said(*all_):
  """what the network says of boxes: (left, top, right, bottom, how sure, {class: how much}), in cells of 16"""
  small, middle = H.WIDE // 8 * (H.HIGH // 8), H.WIDE // 16
  found = np.zeros((small + middle * (H.HIGH // 16) + H.WIDE // 32 * (H.HIGH // 32), 11), np.float32)
  for left, top, right, bottom, sure, kinds in all_:
    x, y = (left + right) / 32, (top + bottom) / 32
    row = found[small + int(y) * middle + int(x)]
    while row[4]:                                             # the same cell: say it from the next one
      x, row = x + 1, found[small + int(y) * middle + int(x) + 1]
    row[:5] = (left + right) / 32 - int(x), y - int(y), np.log((right - left) / 16), np.log((bottom - top) / 16), sure
    for kind, much in kinds.items():
      row[5 + kind] = much
  return found


def test_boxes_come_out_as_they_went_in_and_each_one_once():
  told = H.boxes(said((100, 200, 160, 240, .9, {2: .9}), (103, 201, 161, 241, .7, {2: .9}), (300, 180, 420, 300, .9, {5: .5, 2: .4}),
                      (10, 10, 60, 60, .3, {2: .5})))
  assert [H.KINDS[int(one[0])] for one in told] == ['car', 'truck'] or [H.KINDS[int(one[0])] for one in told] == ['truck', 'car']
  car = next(one for one in told if H.KINDS[int(one[0])] == 'car')
  assert car[2:] == pytest.approx([100, 200, 160, 240], abs=.1) and car[1] == pytest.approx(.81, abs=.01)
  assert next(one for one in told if H.KINDS[int(one[0])] == 'truck')[1] == pytest.approx(.81, abs=.01)      # a van: one or the other, but there


def test_who_rides_is_no_person_of_his_own():
  told = H.boxes(said((200, 200, 240, 260, .9, {3: .9}), (205, 160, 235, 240, .9, {0: .9}), (400, 180, 420, 240, .9, {0: .9})))
  kinds = sorted(H.KINDS[int(one[0])] for one in told)
  assert kinds == ['moto', 'ped']
  assert next(one for one in told if H.KINDS[int(one[0])] == 'moto')[3] == pytest.approx(160, abs=.1)       # as high as the two of them


def test_a_rider_makes_only_the_motorcycle_he_sits_on_taller():
  """two behind each other: the one behind him ends above where the other begins"""
  all_ = H.boxes(said((300, 219, 340, 270, .9, {3: .9}), (305, 185, 335, 212, .9, {3: .9}), (308, 176, 332, 208, .9, {0: .9})))
  assert sorted((round(b[3]), round(b[5])) for b in all_) == [(176, 212), (219, 270)]


def test_nothing_that_is_no_number_comes_out():
  found = said((100, 200, 160, 240, .9, {2: .9}))
  found[5], found[6, 4:], found[7, :4] = np.nan, np.inf, 1e30
  with np.errstate(all='ignore'):
    told = H.boxes(found)
  assert np.isfinite(told).all() and len(told) <= 2
  for what in (np.inf, np.nan):
    endless = said((100, 200, 160, 240, .9, {2: what}), (300, 200, 360, 240, .9, {2: .9}), (400, 200, 460, 240, .9, {2: .9, 5: what}))
    with np.errstate(all='ignore'):
      assert [round(one[2]) for one in H.boxes(endless)] == [300]


PROGRAM = '''#!{python}
import mmap, os, pathlib, struct, sys, time
run, memory = pathlib.Path({run!r}), mmap.mmap(int(sys.argv[-1]), {size})
with open(run / "started", "a") as f: f.write("x")
how = (run / "how").read_text()
say = lambda raw: (sys.stdout.buffer.write(raw), sys.stdout.buffer.flush())
if how.startswith("exit"): sys.exit(int(how[4:]))
if how == "never": time.sleep(60)
if how == "slow": os.close(1); time.sleep(1.4); os._exit(0)
say(struct.pack("<i", -1))
while len(sys.stdin.buffer.read(8)) == 8:
  if how == "hang": time.sleep(60)
  if how == "half": say(struct.pack("<i", 1)); time.sleep(60)
  if how == "rubbish": say(struct.pack("<i", 9999)); continue
  one = struct.pack("<i6f", 1, 3, .9, 10, 20, 30, memory[0])
  say(one[:9]); time.sleep(.01); say(one[9:])
'''


@pytest.fixture
def eye(tmp_path, monkeypatch):
  """Stands in for the program: tells of one car whose lower edge is as bright as the first pixel."""
  python = tmp_path / 'python'
  python.write_text(PROGRAM.format(python=sys.executable, run=str(tmp_path), size=H.SIZE))
  python.chmod(0o755)
  made = H.Eye(str(python))
  made.run = tmp_path

  def go(how, seconds=5., until=None, step=1):
    (tmp_path / 'how').write_text(how)
    answers, end, number = [], time.monotonic() + seconds, 0
    while time.monotonic() < end and not (until or (lambda all_: all_))(answers):
      made.look(picture(number))
      if (one := made.found()) is not None:
        answers.append(one)
      number += step
      time.sleep(.002)
    return answers
  made.go = go
  yield made
  made.close()
  for process in made.ending:
    process.wait(5)


def test_it_tells_of_a_picture_in_the_cameras_own_pixels(eye):
  answers = eye.go('well', until=lambda all_: len(all_) > 2)
  t, size, ((kind, sure, *box),) = answers[0]
  assert size == (1344, 760) and kind == 'car' and sure == pytest.approx(.9) and box == [20, 40, 60, 400]
  numbers = [round(t * 20) for t, *_rest in answers]
  assert all(b - a >= H.APART for a, b in zip(numbers, numbers[1:], strict=False))      # every third picture at most
  assert (eye.run / 'started').read_text() == 'x'


@pytest.mark.parametrize('how, said', [('exit1', 'ended with 1'), ('exit75', ''), ('rubbish', '9999 boxes'),
                                       ('hang', 'no answer'), ('half', 'no answer'), ('never', 'no answer')])
def test_one_that_fails_is_tried_again_after_a_while_only(eye, monkeypatch, capsys, how, said):
  monkeypatch.setattr(H, 'SILENT', .3)
  monkeypatch.setattr(H, 'STARTS', .6)
  assert eye.go(how, seconds=8., until=lambda _all: eye.retry > 0) == []
  assert eye.process is None and eye.wait == 2 * H.AGAIN
  assert said in capsys.readouterr().err or not said
  assert eye.go('well', seconds=.3) == [] and (eye.run / 'started').read_text() == 'x'       # not at once
  eye.retry = 0.
  assert eye.go('well') and eye.wait == H.AGAIN                                              # and then as if nothing had been


def test_without_a_python_the_rest_goes_on(eye, capsys):
  eye.python = '/nowhere/python'
  assert eye.go('well', seconds=.2) == [] and eye.process is None and 'No such file' in capsys.readouterr().err


def test_a_broken_picture_stops_nobody_else(eye):
  assert eye.go('well')
  one = picture(1000)
  one.planes = [b'', b'', b'']
  while eye.asked:
    eye.found()
  eye.look(one)
  assert eye.process is None and eye.found() is None


def test_a_picture_without_a_size_or_no_memory_is_the_eyes_own_trouble(eye, monkeypatch):
  assert eye.go('well')
  while eye.asked:
    eye.found()
  eye.look(picture(1000, (0, 760), 64))
  assert eye.process is None
  eye.retry = 0.
  assert eye.go('well')
  monkeypatch.setattr(H, 'shrink', lambda *_: bytearray(1 << 62))
  while eye.asked:
    eye.found()
  eye.look(picture(2000))
  assert eye.process is None


def test_nobody_waits_for_one_that_ends_slowly(eye, monkeypatch):
  monkeypatch.setattr(H, 'STARTS', 9.)
  (eye.run / 'how').write_text('slow')
  slowest, end = 0., time.monotonic() + 5
  while eye.retry == 0 and time.monotonic() < end:
    began = time.monotonic()
    eye.look(picture(0))
    eye.found()
    if (eye.run / 'started').exists():
      slowest = max(slowest, time.monotonic() - began)
    time.sleep(.005)
  assert eye.retry > 0 and slowest < .3


def test_nobody_is_left_behind(eye):
  eye.go('well')
  process, file = eye.process, eye.file
  eye.close()
  assert process.wait(5) != 0 and file.closed and eye.found() is None
  eye.close()


def test_the_jetson_gets_the_network_with_its_licence():
  from tools.jetlink.build_host_bundle import PATHS  # noqa: TID251 - top-level JetLink tools
  engine, = H.ENGINES.glob('*.engine')
  assert engine.name == 'yolox_tiny.trt10.3.0.engine' and engine.read_bytes()[:4] == b'ftrt' and engine.stat().st_size > 15e6
  assert any(engine.relative_to(ROOT).is_relative_to(path) for path in PATHS)
  assert 'Apache License' in (H.ENGINES / 'LICENSE').read_text() and (H.ENGINES / 'README.md').is_file()


@pytest.mark.parametrize('busy, late', [(.026, .0), (.026, .02), (.030, .041), (.0, .0)])
def test_it_looks_while_the_driving_model_does_not(busy, late):
  """the driving model begins `late` after every picture is there and takes `busy`; a look takes 9 ms, longer when the two are at it"""
  turns, rng, held, number = H.Turns(), np.random.default_rng(3), [], 0
  for n in range(400):
    number += H.APART
    taken = 500. + number * .05
    now = 70. + number * .05 + .08 + abs(rng.normal(0, .004))      # another clock, and it comes unevenly
    start = turns.start(taken, now)
    assert now - 1e-9 <= start <= now + .05 + 1e-9
    begins = 70. + number * .05 + .08 + late
    phase = (start - begins) % .05                                  # into the driving model's round
    common = max(0, min(phase + .009, busy) - phase) + max(0, min(phase + .009 - .05, busy))
    turns.done(.009 + common + abs(rng.normal(0, .0005)))
    held.append(common)
  assert np.mean(np.array(held[40:]) > .001) < (.05 if busy else .01)        # only when it tries whether it is still so


@pytest.mark.parametrize('apart', [0., 1e-4, -1e-4])
def test_it_learns_only_once_however_late_the_pictures_are(apart):
  """two clocks that run apart by 0.1 ms a second, for ten minutes, and pictures that wait up to 40 ms for the one that takes them"""
  turns, rng, tried, held = H.Turns(), np.random.default_rng(2), 0, []
  for n in range(4000):
    due = n * .15
    now = 70. + due + .08 + rng.choice([0., .003, .02, .04])
    begin = turns.start(500. + due * (1 + apart), now)
    tried += n >= 16 and turns.count % turns.AGAIN == 0 and turns.count % turns.SELDOM > 0 and turns.part == turns.count // turns.AGAIN % 8
    phase = (begin - 70. - due - .08) % .05
    common = max(0, .031 - phase) + max(0, phase + .012 - .05)
    turns.done(.012 + min(common, .012))
    held.append(common > .002)
  assert np.mean(held[16:]) < .02 and sum(held[:40]) < 19


@pytest.mark.parametrize('unlucky', range(16))
def test_bad_luck_in_its_first_looks_is_not_for_ever(unlucky):
  """the driving model takes 30 ms and a look 13: only one part is free. The display holds up one of the first looks, maybe the one there"""
  turns, rng, held = H.Turns(), np.random.default_rng(3), []
  for n in range(1200):
    now = 70. + n * .15 + .08 + abs(rng.normal(0, .001))
    phase = (turns.start(500. + n * .15, now) - 70. - n * .15 - .08) % .05
    common = max(0, .030 - phase) + max(0, phase + .013 - .05)
    turns.done(.013 + min(common, .013) + abs(rng.normal(0, .0003)) + .008 * (n == unlucky))
    held.append(common > .001)
  assert np.mean(held[500:]) < .05


@pytest.mark.parametrize('part', range(8))
def test_bad_luck_in_both_first_looks_of_a_part_is_over_soon(part):
  """the display holds up both looks for a start that fall into one part, maybe the free one"""
  turns, rng, held = H.Turns(), np.random.default_rng(4), []
  for n in range(300):
    now = 70. + n * .15 + .08 + abs(rng.normal(0, .001))
    phase = (turns.start(500. + n * .15, now) - 70. - n * .15 - .08) % .05
    common = max(0, .030 - phase) + max(0, phase + .013 - .05)
    turns.done(.013 + min(common, .013) + abs(rng.normal(0, .0003)) + .008 * (n < 16 and turns.part == part))
    held.append(common > .001)
  assert np.mean(held[120:]) < .1


@pytest.mark.parametrize('jump, late, begins', [(8500., .023, 0), (0., 0., 300), (0., .0, 0)])
def test_it_finds_the_gap_again(jump, late, begins):
  """the comma's clock is set anew, or the driving model begins only later"""
  turns, held, rng = H.Turns(), [], np.random.default_rng(5)
  for n in range(600):
    taken, now = 500. + n * .15 + jump * (n >= 300), 70. + n * .15 + late * (n >= 300)
    if n == 0:
      now += .04                                                    # the first picture is late
    phase = (turns.start(taken, now + abs(rng.normal(0, .002))) - 70. - n * .15) % .05
    common = (max(0, .026 - phase) + max(0, phase + .009 - .05)) * (n >= begins)
    turns.done(.009 + min(common, .009))
    held.append(common > .001)
  assert np.mean(held[40:300]) < .05 and np.mean(held[340:]) < .05



def test_it_does_not_take_the_memory_a_driving_model_is_built_with(monkeypatch, tmp_path):
  gone = []
  monkeypatch.setattr(H.os, 'nice', lambda _n: 0)
  monkeypatch.setattr(H.os, '_exit', lambda code: gone.append(code) or sys.exit(code))
  monkeypatch.setattr(H, 'MODEL_BUILD', tmp_path)
  with pytest.raises(SystemExit):
    H.serve(0, None)
  monkeypatch.setattr(H, 'MODEL_BUILD', tmp_path / 'none')
  monkeypatch.setattr(H, 'free', lambda: H.RUNS - 1)
  with pytest.raises(SystemExit):
    H.serve(0, None)
  assert gone == [H.BUSY] * 2


TENSORRT = '''
import ctypes, os
import numpy as np
__version__ = "10.3.0"
class Logger:
  ERROR = 0
  def __init__(self, level): pass
class Runtime:
  def __init__(self, log): pass
  def deserialize_cuda_engine(self, raw):
    os.write(1, b"[12/28/2026-14:33:00] [TRT] [E] something is said where the boxes go\\n")
    if raw != b"good": raise RuntimeError("Failed to deserialize")
    return self
  num_io_tensors = 2
  def get_tensor_name(self, i): return ("yuv", "found")[i]
  def get_tensor_shape(self, name): return {"yuv": (1, 3, 384, 672), "found": (1, 5292, 11)}[name]
  def create_execution_context(self): self.at = {}; return self
  def set_tensor_address(self, name, at): self.at[name] = at
  def execute_async_v3(self, stream):
    seen = np.ctypeslib.as_array((ctypes.c_float * (3 * 384 * 672)).from_address(self.at["yuv"]))
    found = np.ctypeslib.as_array((ctypes.c_float * (5292 * 11)).from_address(self.at["found"])).reshape(5292, 11)
    found[:] = 0
    found[84 * 20 + 30] = [.5, .5, np.log(10), np.log(5), .9, 0, 0, seen[0] / 255, 0, 0, 0]  # a car as sure as the first pixel is bright
    os.write(1, b"[TRT] [W] and again\\n")
    return True
'''
CUDA = '''
import ctypes
class cudaMemcpyKind: cudaMemcpyHostToDevice, cudaMemcpyDeviceToHost = 1, 2
kept = []
def cudaMalloc(size): kept.append(ctypes.create_string_buffer(size)); return 0, ctypes.addressof(kept[-1])
def cudaStreamCreate(): return 0, 1
def cudaStreamSynchronize(stream): return 0,
def cudaMemcpyAsync(to, source, size, kind, stream): ctypes.memmove(int(to), int(source), size); return 0,
'''
WRAPPER = '''#!{python}
import pathlib, sys
sys.path[:0] = [{run!r}, {here!r}]
import hud_cars as H
H.free, H.ENGINES = (lambda: 9999), pathlib.Path({run!r})
H.main(int(sys.argv[-1]))
'''


@pytest.mark.parametrize('kept', [b'good', b'cut off', None])
def test_the_program_itself_looks_and_what_tensorrt_says_is_no_box(kept, tmp_path, capfd):
  """with a TensorRT and a CUDA that only pretend"""
  (tmp_path / 'cuda/bindings').mkdir(parents=True)
  (tmp_path / 'tensorrt.py').write_text(TENSORRT)
  (tmp_path / 'cuda/bindings/runtime.py').write_text(CUDA)
  if kept:
    (tmp_path / 'yolox_tiny.trt10.3.0.engine').write_bytes(kept)
  python = tmp_path / 'python'
  python.write_text(WRAPPER.format(python=sys.executable, run=str(tmp_path), here=str(H.HERE)))
  python.chmod(0o755)
  eye, answers, number, end = H.Eye(str(python)), [], 0, time.monotonic() + 20
  eye.look(picture(0))
  first = eye.process
  while time.monotonic() < end and len(answers) < 12 and eye.process is first:
    number += 1
    eye.look(picture(number))
    if (one := eye.found()) is not None:
      answers.append(one)
    time.sleep(.005)
  code, said = first.poll(), capfd.readouterr().err
  eye.close()
  if kept == b'good':
    assert len(answers) == 12 and all(len(found) == 1 and found[0][0] == 'car' and np.isfinite(found[0][1:]).all() for _, _, found in answers)
  else:
    assert not answers and code == H.BUSY and 'no engine here for TensorRT 10.3.0' in said and 'boxes\'' not in said
