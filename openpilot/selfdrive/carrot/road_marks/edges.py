"""How far the road reaches to one side: the model's road edge, which shakes by half a metre from picture to picture, gathered along the way
the car takes until it is one smooth kerb beside the lanes."""
import numpy as np

STEP = 2.5                            # m
PLACES = np.arange(-10., 71., STEP)   # ahead of the car
SEEN = 3., 60.                        # where the model is asked
SURE = 1.4                            # the model's own doubt, m: more is no edge
MOST = 15.                            # as much as is remembered: some 2 s of a good view
KNOWN = 1.5
OTHER = .9                            # m apart: not the same edge
BESIDE = .25                          # m, at least, from the last line to the edge
OPEN = .4                             # it goes away from the road faster than this: a side street
FAR = 8.                              # m from the last line: a yard, not the road
ON = 25.                              # m: from what is known so far ahead it goes on like that


def stiff():
  n = len(PLACES)
  one, two = np.diff(np.eye(n), axis=0), np.diff(np.eye(n), 2, axis=0)
  return 3 * one.T @ one + 150 * two.T @ two


class Edge:
  STIFF = stiff()

  def __init__(self):
    n = len(PLACES)
    self.y, self.w = np.zeros(n), np.zeros(n)                # m from the middle of the lane, and how much speaks for it
    self.other, self.but = np.zeros(n), np.zeros(n)          # the same for one elsewhere, which may take its place
    self.shown, self.alpha, self.rest = np.zeros(n), np.zeros(n), 0.
    self.gone = np.zeros(n, bool)                            # where it opens, as told last
    self.meant = np.zeros(n, bool)                           # by the lines only, not measured

  def move(self, way):
    """m ahead, or back"""
    self.rest += way
    n = int(self.rest // STEP)
    self.rest -= n * STEP
    n = min(max(n, -len(PLACES)), len(PLACES))
    if n:
      new, end = slice(len(PLACES) - n, None) if n > 0 else slice(None, -n), -1 if n > 0 else 0
      for v in (self.y, self.other, self.shown, self.alpha):
        last = v[end]
        v[:] = np.roll(v, -n)
        v[new] = last
      for v in (self.w, self.but, self.gone, self.meant):
        v[:] = np.roll(v, -n)
        v[new] = 0

  def aside(self, d):
    """counted from another lane now"""
    for v in (self.y, self.other, self.shown):
      v += d

  def see(self, x, y, doubt, line, ends):
    """x, y: the model's edge; line: m to the last line on this side, or a function that tells it for places ahead; ends: the road ends there"""
    at = PLACES - self.rest
    line = line(at) if callable(line) else np.full(len(at), line)
    measured = doubt < SURE and bool((np.diff(x) > 0).all())
    if measured:
      weight = np.where((at >= SEEN[0]) & (at <= SEEN[1]), 1 / (.2 + max(doubt, .1)) ** 2 / (1 + (at / 30) ** 2), 0.)
      new = np.maximum(np.interp(at, x, y), line + BESIDE)
    elif ends:
      weight = np.where((at >= SEEN[0]) & (at <= SEEN[1]) & ((self.w <= KNOWN) | self.meant), .3, 0.)      # not instead of one that was seen
      new = line + .45
    else:
      return
    same = (weight > 0) & ((self.w == 0) | (np.abs(new - self.y) < OTHER))
    self.meant[same] = not measured
    not_same = (weight > 0) & ~same
    self.w[same] += weight[same]
    self.y[same] += (weight / np.maximum(self.w, 1e-9) * (new - self.y))[same]
    self.w = np.minimum(self.w, MOST)
    self.but[same] *= .6
    fresh = not_same & (np.abs(new - self.other) > OTHER)
    self.but[fresh] = 0.
    self.but[not_same] += weight[not_same]
    self.other[not_same] += (weight / np.maximum(self.but, 1e-9) * (new - self.other))[not_same]
    swap = self.but > .6 * self.w
    self.y[swap], self.w[swap], self.but[swap], self.meant[swap] = self.other[swap], self.but[swap], 0., not measured

  def tell(self, at, line, step):
    """m from the middle of the lane and how much of it is there, at places ahead"""
    places = PLACES - self.rest
    there = line(at) if callable(line) else line
    line = line(places) if callable(line) else line
    known, off = self.w > KNOWN, self.y > line + FAR
    gone, known = known & off, known & ~off
    want = np.zeros(len(PLACES))
    if known.any():
      w = np.where(known, self.w, 0.)
      smooth = np.linalg.solve(np.diag(w) + self.STIFF, w * np.maximum(self.y, line + BESIDE))
      smooth = np.maximum(smooth, line + BESIDE)
      near = np.abs(np.subtract.outer(np.arange(len(PLACES)), np.flatnonzero(known))).min(1)
      want = ((near < 4) & (np.abs(np.gradient(smooth)) < OPEN * STEP) & ~gone).astype(float)
      last = np.flatnonzero(known)[-1]
      if PLACES[last] - self.rest > ON and not gone[last:].any():
        want[last:] = want[last]
      want = np.convolve(np.pad(want, 1, 'edge'), (.25, .5, .25), 'valid')
      ease = 1 - np.exp(-step / .35)
      self.shown += np.where(self.alpha <= 0, 1., ease) * (smooth - self.shown)
    self.alpha += np.clip(want - self.alpha, -step / .5, step / .5)
    self.gone = gone
    return np.maximum(np.interp(at, places, self.shown), there + BESIDE), np.interp(at, places, self.alpha)

  def hole(self, x, reach):
    """(middle, length) of an opening no farther than that from x, or None"""
    at = np.flatnonzero(self.gone)
    if not len(at):
      return None
    runs = np.split(at, np.flatnonzero(np.diff(at) > 2) + 1)
    middles = [(PLACES[r[0]] + PLACES[r[-1]]) / 2 - self.rest for r in runs]
    n = int(np.argmin([abs(m - x) for m in middles]))
    return (middles[n], (runs[n][-1] - runs[n][0] + 1) * STEP) if abs(middles[n] - x) < reach else None
