"""The newest history slot's own side net (vision/sidenet.py): the net, the pictures it gets, the frame its answer is for, and what the
head does without an answer. The shipped weights may not have the net: side_params() makes one of random numbers."""
import functools
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from ..context.indexes import SIDE_LOOKS, SIDE_PAST
from ..context.runtime import Context
from ..heads import edge, v4
from ..runner import ParallaxRunner
from ..vision import sidenet
from ..vision.side import WIDE_SIZE
from .test_v4 import side_inputs, strips

SHAPES = {'slot': (1, 1, 28), 'enc.net.0.weight': (32, 3, 5, 5), 'enc.net.0.bias': (32,), 'enc.net.2.weight': (48, 32, 3, 3), 'enc.net.2.bias': (48,),
          'enc.net.4.weight': (64, 48, 3, 3), 'enc.net.4.bias': (64,), 'enc.net.6.weight': (64, 64, 3, 3), 'enc.net.6.bias': (64,),
          'read.where': (1, 100, 64), 'read.inp.0.weight': (64,), 'read.inp.0.bias': (64,), 'read.inp.1.weight': (64, 64), 'read.inp.1.bias': (64,),
          'read.score.weight': (4, 64), 'read.score.bias': (4,), 'read.out.0.weight': (640,), 'read.out.0.bias': (640,),
          'read.out.1.weight': (256, 640), 'read.out.1.bias': (256,), 'cell.weight': (28, 64), 'cell.bias': (28,)}


WIDE_PICTURES = (len(SIDE_LOOKS), edge.SIZE, WIDE_SIZE)
WIDE = {'read.where': (1, 380, 64), 'read.score.weight': (8, 64), 'read.score.bias': (8,)}


@functools.cache
def side_params(wide=False):
  r = np.random.default_rng(5)
  shapes = {**SHAPES, **(WIDE if wide else {}), 'root.weight': (v4.weights()['summary.1.weight'].shape[1], 256)}
  return {f'side_new.{k}': (r.normal(0, .3 / max(1, np.prod(s[1:]))**.5, s) + ('norm' in k)).astype(np.float32)[None] for k, s in shapes.items()}


def token_params():
  """what each conv adds per side and channel (training: conv10s)"""
  r = np.random.default_rng(6)
  return {f'side_new.enc.token.{i}': r.normal(0, .3, (1, 2, c, 1, 1)).astype(np.float32) for i, c in enumerate((32, 48, 64, 64))}


@pytest.fixture(params=(False, True), ids=('sides', 'wide'))
def with_net(monkeypatch, request):
  """the shipped weights with a net of random numbers, on the two sides or on one wide picture"""
  p = {k: v for k, v in v4.weights().items() if not k.startswith('side_new.')} | side_params(request.param)
  where = np.zeros((1, p['read_where'].shape[1], 8, 128 + sidenet.looks(sidenet.side_weights(p))), np.float32)
  where[..., :178] = p['read_where'][..., :178]
  p['read_where'] = where
  if request.param:   # a wide net reads the pixels as they are
    p['side_new.raw'] = np.ones((1, 1), np.float32)
  monkeypatch.setattr(v4, 'weights', lambda: p)
  return p


def plain(w, pictures):
  """the net from its definition, in float64 with direct sums"""
  x = pictures.astype(float)
  x = (x - 64) / 64 if 'raw' in w else (x - x.mean((-1, -2), keepdims=True)) / (x.std((-1, -2), keepdims=True, ddof=1) + 4.)
  wide = w['read.where'].shape[1] == 380
  x = x[None] if wide else np.stack([x[:, 0, :, ::-1], x[:, 1]])
  sides = len(x)
  for i, (n, stride, pad) in enumerate(sidenet.CONVS):
    weight = w[f'enc.net.{n}.weight'].astype(float)
    k, x = weight.shape[-1], np.pad(x, ((0, 0), (0, 0), (pad, pad), (pad, pad)))
    h, wd = ((s - k) // stride + 1 for s in x.shape[-2:])
    x = sum(np.einsum('oc,schw->sohw', weight[:, :, a, b], x[:, :, a:a + stride * h:stride, b:b + stride * wd:stride]) for a in range(k) for b in range(k))
    x = x + w[f'enc.net.{n}.bias'][:, None, None] + (w[f'enc.token.{i}'] if 'enc.token.0' in w else 0)
    x = x / (1 + np.exp(-x))

  def norm(n, y):
    return (y - y.mean(-1, keepdims=True)) / np.sqrt(y.var(-1, keepdims=True) + 1e-5) * w[n + '.weight'] + w[n + '.bias']

  def line(n, y):
    return y @ w[n + '.weight'].T + w[n + '.bias']

  def silu(y):
    return y / (1 + np.exp(-y))

  cells, seen = x.reshape(sides, 64, -1).transpose(0, 2, 1), []
  for side in range(sides):
    y = silu(line('read.inp.1', norm('read.inp.0', cells[side])) + w['read.where'][0])
    a = np.exp(line('read.score', y))
    seen += [((a[:, h] / a[:, h].sum())[:, None] * y).sum(0) for h in range(a.shape[1])]
    seen += [y[np.arange(380) % 38 < 19].max(0), y[np.arange(380) % 38 >= 19].max(0)] if wide else [y.max(0)]
  root = silu(line('read.out.1', norm('read.out.0', np.concatenate(seen)))) @ w['root.weight'].T
  small = np.stack([x[s, :, 2 * i:2 * i + 2, 2 * j:2 * j + 2].mean((1, 2)) for s in range(sides) for i in range(5) for j in range(19 if wide else 5)])
  return np.concatenate((root, (line('cell', small) + w['slot'][0]).ravel()))


def pictures_of(w):
  return WIDE_PICTURES if sidenet.is_wide(w) else sidenet.PICTURES


@pytest.mark.parametrize('raw, token, wide', ((False, False, False), (True, False, False), (False, True, False), (True, True, False), (True, False, True)))
def test_net_matches_its_definition(raw, token, wide):
  w = sidenet.side_weights(side_params(wide) | ({'side_new.raw': np.ones((1, 1), np.float32)} if raw else {}) | (token_params() if token else {}))
  net, r = sidenet.SideNet(w), np.random.default_rng(1)
  for pictures in (r.integers(0, 256, pictures_of(w), np.uint8), np.zeros(pictures_of(w), np.uint8)):
    got = net(pictures)
    assert got.shape == (sidenet.answer_size(w),) and got.dtype == np.float32
    np.testing.assert_allclose(got, plain(w, pictures), atol=2e-5)


@pytest.mark.parametrize('with_net', (False,), indirect=True)
def test_raw_pixels(with_net):
  """the marker of the weights file turns both nets of the side view to (brightness - 64) / 64: a light at one edge of the picture does
  not change the tokens far away from it"""
  dark = np.random.default_rng(3).integers(0, 40, (2, 2, 80, 80), np.uint8)
  light = dark.copy()
  light[:, 1, :, 70:] = 255
  assert np.array_equal(edge.scale(np.array([[[[0, 64, 128]]]], np.uint8), True), [[[[-1., 0., 1.]]]])
  for raw in (False, True):
    if raw:
      with_net['side_new.raw'] = np.ones((1, 1), np.float32)
    side = v4.V4Head().side
    a, b = (side.tokens(x)[25:].reshape(5, 5, -1)[:, :2] for x in (dark, light))
    assert np.allclose(a, b, atol=1e-6) == raw


def test_pictures():
  c = Context()
  assert c.side_pictures(100) is None
  frames = {f: np.full((2, 80, 80), f, np.uint8) for f in range(100, 112)}
  for f, x in frames.items():
    c.add_strips(f, x)
  assert SIDE_LOOKS == (0, 10, 4)   # the order the net was trained with
  assert c.side_pictures(110)[:, 0, 0, 0].tolist() == [110, 100, 106]
  # as in training: without the older frame its own strip again, without the .2 s one black
  assert c.side_pictures(105)[:, 0, 0, 0].tolist() == [105, 105, 101]
  assert c.side_pictures(103)[:, 0, 0, 0].tolist() == [103, 103, 0]


def test_wide_pictures():
  c = Context()
  for f in range(100, 111):
    c.add_strips(f, np.full((2, 80, 80), f, np.uint8), np.full((80, 304), f + 1, np.uint8))
  assert c.wide_pictures(110)[:, 0, 0].tolist() == [111, 101, 107]
  # as in training: an older picture that is not there is black, both of them
  assert c.wide_pictures(103)[:, 0, 0].tolist() == [104, 0, 0] and c.wide_pictures(99) is None
  c.add_strips(200, np.zeros((2, 80, 80), np.uint8), np.zeros((80, 304), np.uint8))
  assert list(c.wides) == list(c.strips) == [200]


def test_the_middle_and_the_ends_of_the_wide_cells(with_net):
  """the slot's own cells reach the head with their direction, and the older slots have only the cells of the strips"""
  head = v4.V4Head()
  if not head.wide:
    pytest.skip('two sides')
  newest = np.random.default_rng(1).normal(size=(95, 28)).astype(np.float32)
  new, old = np.zeros((95, 36), np.float32), np.zeros((7, 50, 36), np.float32)
  head._slot_side_cells(new, old, [head.side.tokens(x) for x in strips()], np.zeros((8, 4)), newest)
  assert np.array_equal(new[:, :28], newest)
  bearing = np.degrees(np.arctan2(new[:, 31] / 3.5, new[:, 32])).reshape(5, 19)
  np.testing.assert_allclose(bearing[:, [0, 9, 18]], np.tile([-55.3, 0., 55.3], (5, 1)), atol=.05)
  assert np.array_equal(new[:, 30].reshape(5, 19), np.tile(np.arange(5)[:, None] / 2 - 1, 19).astype(np.float32))
  np.testing.assert_array_equal(old, head.side_cells(np.stack([head.side.tokens(x) for x in strips()]), np.zeros((8, 4)))[1:])


def test_head_reads_the_answer(with_net):
  head = v4.V4Head()
  assert head.has_side_net
  s = strips()
  tokens = [head.side.tokens(x) for x in s]
  width = with_net['side_new.root.weight'].shape[1]
  pictures = np.random.default_rng(7).integers(0, 256, WIDE_PICTURES, np.uint8) if head.wide else np.stack((*s[0], s[1, 0]))
  answer = sidenet.SideNet(sidenet.side_weights(with_net))(pictures)
  args, delta = side_inputs(0)
  out = head.predict(*args, side_tokens=tokens, delta=delta, side_answer=answer)
  # the small net's tokens of slot 0 are not read; the root term and the look cells are
  np.testing.assert_array_equal(out, head.predict(*args, side_tokens=[None, *tokens[1:]], delta=delta, side_answer=answer))
  for part in (slice(0, width), slice(width, None)):
    other = answer.copy()
    other[part] += .5
    assert not np.array_equal(out, head.predict(*args, side_tokens=tokens, delta=delta, side_answer=other))
  # no answer: the head without any side view
  np.testing.assert_array_equal(head.predict(*args, side_tokens=tokens, delta=delta), head.predict(*args))
  with pytest.raises(ValueError):
    head.predict(*args, side_tokens=tokens, delta=delta, side_answer=answer[1:])


def test_history_weights_are_as_before():
  """weights without the net: the runner makes none"""
  if 'side_new.root.weight' in v4.weights():
    pytest.skip('the shipped weights have the net')
  assert ParallaxRunner(context=SimpleNamespace(), heads=v4.V4Head()).side_net is None
  assert SIDE_PAST == SIDE_LOOKS[1] and Path(v4.WEIGHTS).exists()
