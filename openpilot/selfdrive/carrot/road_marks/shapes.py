"""Arrows and the diamond before a crosswalk, as they are painted here, to find in the map and to draw cleanly.

x: along the lane, y: to the left, metres, around the middle of the shape at its usual size.
"""
import numpy as np

CELL = .1
ROWS, COLS = 60, 24                   # the patch a shape is compared in: 6 x 2.4 m
SCALES = .68, .84, 1.
ASIDE = -.3, -.2, -.1, 0., .1, .2, .3
STEM = .085


def flipped(p):
  return [(x, -y) for x, y in reversed(p)]


STRAIGHT = [(-2.5, STEM), (.9, STEM), (.9, .33), (2.5, 0.), (.9, -.33), (.9, -STEM), (-2.5, -STEM)]
LEFT = [(-2.3, STEM), (.6, STEM), (1.35, .62), (2.3, .06), (1.8, -STEM), (-2.3, -STEM)]
STRAIGHT_LEFT = [(-2.5, STEM), (-1., STEM), (-.3, .62), (.65, .16), (.45, STEM), (.95, STEM), (.95, .33), (2.5, 0.), (.95, -.33), (.95, -STEM), (-2.5, -STEM)]
SHAPES = {
  'straight': [STRAIGHT], 'left': [LEFT], 'right': [flipped(LEFT)], 'straightLeft': [STRAIGHT_LEFT], 'straightRight': [flipped(STRAIGHT_LEFT)],
  'diamond': [[(2.45, 0.), (0., .6), (0., .42), (1.72, 0.)], [(0., .6), (-2.45, 0.), (-1.72, 0.), (0., .42)],
              [(-2.45, 0.), (0., -.6), (0., -.42), (-1.72, 0.)], [(0., -.6), (2.45, 0.), (1.72, 0.), (0., -.42)]],
}


# and how they are drawn: slim, all 5 m long
DRAW_LEFT = [(-2.5, -.27), (.1, -.27), (.6, 0.), (-.1, 0.), (-.1, .15), (1., .75), (2.1, .15), (1.4, 0.), (.8, -.43), (-2.5, -.43)]
DRAW_STRAIGHT_LEFT = [(-2.5, -.42), (.7, -.42), (.7, -.68), (2.5, -.34), (.7, 0.), (.7, -.26), (.12, -.26), (.1, .06), (.5, .16), (-.2, .69),
                      (-.9, .16), (-.5, .06), (-1.25, -.26), (-2.5, -.26)]
DRAWN = {
  'straight': [[(-2.5, .08), (.5, .08), (.5, .38), (2.5, 0.), (.5, -.38), (.5, -.08), (-2.5, -.08)]],
  'left': [DRAW_LEFT], 'right': [flipped(DRAW_LEFT)], 'straightLeft': [DRAW_STRAIGHT_LEFT], 'straightRight': [flipped(DRAW_STRAIGHT_LEFT)],
  'diamond': SHAPES['diamond'],
}


def inside(poly, x, y):
  out = np.zeros(x.shape, bool)
  for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1], strict=True):
    if y0 != y1:
      out ^= ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
  return out


def drawn(polys, scale, aside):
  """the shape in the patch, blurred as the map is"""
  k = 4
  x = ((np.arange(ROWS * k) + .5) / k - ROWS / 2) * CELL
  y = ((np.arange(COLS * k) + .5) / k - COLS / 2) * CELL - aside
  x, y = np.meshgrid(x, y, indexing='ij')
  a = np.zeros(x.shape, np.float32)
  for p in polys:
    a[inside([(u * scale, v * (.5 + .5 * scale)) for u, v in p], x, y)] = 1
  w = 7                                # .175 m
  for axis in (0, 1):
    a = np.apply_along_axis(np.convolve, axis, a, np.ones(w, np.float32) / w, 'same')
  return a.reshape(ROWS, k, COLS, k).mean((1, 3))


class Finder:
  def __init__(self):
    self.names = [(name, s, a) for name in SHAPES for s in SCALES for a in ASIDE]
    bank = np.stack([drawn(SHAPES[name], s, a).ravel() for name, s, a in self.names])
    self.on = (bank > .5) / np.maximum((bank > .5).sum(1, keepdims=True), 1).astype(np.float32)
    self.off = (bank < .02) / (bank < .02).sum(1, keepdims=True).astype(np.float32)
    bank -= bank.mean(1, keepdims=True)
    self.bank = (bank / np.linalg.norm(bank, axis=1, keepdims=True)).astype(np.float32)

  def find(self, strip):
    """strip: rows along the lane x COLS across, CELL apart. The best shape: likeness -1 .. 1, how much
    paint is on it and around it, name, scale, aside, row"""
    n = len(strip) - ROWS + 1
    v = np.lib.stride_tricks.sliding_window_view(strip, ROWS, 0).transpose(0, 2, 1).reshape(n, -1)
    raw, v = v, v - v.mean(1, keepdims=True)
    size = np.linalg.norm(v, axis=1)
    got = self.bank @ v.T / np.maximum(size, 1e-3)
    got[:, size < 2.] = 0
    k, row = np.unravel_index(int(got.argmax()), got.shape)
    return float(got[k, row]), float(self.on[k] @ raw[row]), float(self.off[k] @ raw[row]), *self.names[k], int(row)


def outlines(name):
  return [np.array(p) for p in DRAWN[name]]
