"""What becomes of the road at its sides: where a lane begins or ends there, as a pocket for those who turn does, and hatched ground
that nobody may drive on.

The map of the paint is laid out straight along the road, one side of it at a look. Hatching is paint that runs neither along the road nor
across it, again and again, and leads those who come near it back into their lane. Rails and posts at the side, that the picture lays
down on the ground, always lean the other way: away from the camera. Where a lane begins or ends, the last line goes over to the place
beside it: of all ways it could go the one is taken that lies on paint. It is believed once some looks in a row say the same of the
same spot on the road."""
import numpy as np

STEP, WIDE = .2, .1                   # m, along and across
BACK, AHEAD = -16., 40.
ROWS = np.arange(BACK, AHEAD, STEP) + STEP / 2
CELL = 5                              # of these rows are a metre
AT = ROWS.reshape(-1, CELL).mean(1)
PLACES = np.arange(-20., 80.)         # where a hatched ground is remembered, m ahead
MOST = 3                              # lanes beside ours
LONG = 8., 14., 22., 32., 46.         # m from one place to the next
STARTS = np.arange(-32., 34., 2.)
OVER = 4.                             # a step has to be so much better than none
MUCH = .5                             # of it is on paint, at least
ALONE = .35                           # and so much more on its way over than straight on
SHINES = .11, 1.9
KNOWN = .78                           # of its way over has to be in sight
FAINT = .035                          # as much more than beside it is paint already
NEAR = 8., .2                         # m apart, and more of its length: the same one
SURE, DROP = 24., 8.                  # when a step is believed, and when no more
SLID = 12.                            # m over the ground: that one goes with us, and is none
PASSED, PAST = -14., -60.             # m: it is behind us; and forgotten: until then the same lane does not begin once more
TILT, STRONG = .5, .12                # how much paint has to be askew, and how clear it has to be, 1 / m
INWARD = .4                           # and how much more of it has to lead back into the lane than out of it
EVEN = .3                             # how much a hatching has to be like itself one stripe further
LEAST = 7., .5                        # m, how long and how wide a hatched ground is at least
FADES = 8., 22.                       # m beyond the last that was seen of it: it goes on, ever fainter
PITCH, STRIPE = 2.5, .45              # as it is drawn, m
RIM, PIECE = .15, 5.
HUE = .08, .2                          # how yellow the line beside it is at most when it is white, and at least when it is yellow
GAP = .05                             # from the middle of the last line to it: that is painted over its beginning
THIN = .4                             # where less than that is left of it, there is none
BROADER = .25                         # m a metre
EVENLY = 4000.                        # how much its far side would rather run straight on than be where it was seen, and as it is drawn 300
AFAR = 1.2                            # farther from the last line than that: it has its own rim there, too


def box(v, rows, cols):
  """means over so many rows and columns (odd numbers); outside there is nothing"""
  a, b = rows // 2, cols // 2
  c = np.cumsum(np.pad(v, ((a + 1, a), (0, 0))), 0)
  v = c[rows:] - c[:-rows]
  c = np.cumsum(np.pad(v, ((0, 0), (b + 1, b))), 1)
  return (c[:, cols:] - c[:, :-cols]) / (rows * cols)


def askew(paint, seen):
  """how much the paint around a place runs askew, -1 .. 1, how clear that is, and how much of it is known"""
  gx, gy = np.zeros_like(paint), np.zeros_like(paint)
  gx[1:-1], gy[:, 1:-1] = (paint[2:] - paint[:-2]) / (2 * STEP), (paint[:, 2:] - paint[:, :-2]) / (2 * WIDE)
  ok = seen.copy()
  ok[1:-1, 1:-1] &= seen[:-2, 1:-1] & seen[2:, 1:-1] & seen[1:-1, :-2] & seen[1:-1, 2:]
  gx, gy, known = gx * ok, gy * ok, box(ok.astype(np.float32), 25, 7)
  n = np.maximum(known, 1e-3)
  a, b, c = box(gx * gx, 25, 7) / n, box(gy * gy, 25, 7) / n, box(gx * gy, 25, 7) / n
  return 2 * c / (a + b + .008), np.sqrt(np.maximum(a + b, 0)), known


def runs(on, least=1):
  edge = np.flatnonzero(np.diff(np.concatenate([[False], on, [False]]).astype(int))).reshape(-1, 2)
  return [(a, b) for a, b in edge if b - a >= least]


def even(v, stiff):
  """the same without its waves: what goes straight on stays as it is"""
  n = len(v)
  if n < 4:
    return v.copy()
  bend = np.diff(np.eye(n), 2, axis=0)
  return np.linalg.solve(np.eye(n) + stiff * bend.T @ bend, v)


def again(paint, slope):
  """how much a piece of ground is like itself one stripe further on; slope: rows that a stripe goes on for each column"""
  rows, cols = paint.shape
  move = np.round(slope * (np.arange(cols) - cols // 2)).astype(int)
  most = int(np.abs(move).max())
  if rows - 2 * most < 20:
    return 0.
  at = np.arange(most, rows - most)[:, None] + move
  p = paint[at, np.arange(cols)].mean(1)
  p = p - np.convolve(np.pad(p, 12, 'edge'), np.ones(25) / 25, 'valid')
  size = float(p @ p)
  if size < 1e-6:
    return 0.
  like = np.array([p[k:] @ p[:-k] / size * len(p) / (len(p) - k) for k in range(2, min(21, len(p) // 2))])
  low = int(np.argmin(like[:10]))
  return float(like[low:].max()) if like[low] < 0 else 0.


class Step:
  """from so many lanes on this side to so many, between two places ahead"""
  def __init__(self, a, b, x0, x1, weight):
    self.a, self.b, self.x0, self.x1, self.weight, self.looks, self.sure, self.passed, self.slid = a, b, x0, x1, weight, 1, False, False, 0.

  @property
  def middle(self):
    return (self.x0 + self.x1) / 2

  @property
  def most(self):
    return max(self.a, self.b)

  def level(self, x):
    """lanes there, with fractions while it goes over"""
    return self.a + (self.b - self.a) * np.clip((np.asarray(x, float) - self.x0) / max(self.x1 - self.x0, .1), 0, 1)


class Margin:
  WAYS = np.array([(a, a, 0., 1.) for a in range(MOST + 1)] +
                  [(a, b, x, x + n) for a in range(MOST + 1) for b in (a - 1, a + 1) if 0 <= b <= MOST and min(a, b) < 2
                   for n in LONG for x in STARTS if x + n > -8.])
  LEVEL = WAYS[:, :1] + (WAYS[:, 1:2] - WAYS[:, :1]) * np.clip((AT - WAYS[:, 2:3]) / (WAYS[:, 3:4] - WAYS[:, 2:3]), 0, 1)
  HERE = np.array([np.interp(4., AT, level) for level in LEVEL])
  FLAT = WAYS[:, 0] == WAYS[:, 1]

  def __init__(self, sign):
    self.sign = sign                              # 1: the left one, -1: the right one
    self.reset()

  def reset(self):
    n = len(PLACES)
    self.steps, self.rest = [], 0.
    self.on, self.inner, self.outer = np.zeros(n), np.zeros(n), np.zeros(n)     # hatched ground: how sure, and from where to where
    self.zero, self.hue = 0., None
    self.clear = np.zeros(n)                      # how sure there is none
    self.shown, self.near, self.far = np.zeros(n), np.zeros(n), np.zeros(n)      # as it is told
    self.apart = np.zeros(n)                      # where it has a line of its own on the near side, too
    self.edge = np.zeros(n)                       # the far side of it as it is drawn

  def move(self, way):
    """m ahead, or back"""
    for step in self.steps:
      step.x0, step.x1 = step.x0 - way, step.x1 - way
    self.rest, self.zero = self.rest + way, self.zero + way
    n = min(max(int(self.rest // 1), -len(PLACES)), len(PLACES))
    self.rest -= n
    if n:
      new = slice(len(PLACES) - n, None) if n > 0 else slice(None, -n)
      for v in (self.on, self.clear, self.shown, self.inner, self.outer, self.near, self.far, self.edge, self.apart):
        last = v[-1 if n > 0 else 0]
        v[:] = np.roll(v, -n)
        v[new] = 0. if v is self.on or v is self.clear or v is self.shown else last

  def aside(self, lanes, wide):
    """counted from another lane: there are so many more on this side now"""
    for step in self.steps:
      step.a, step.b = step.a + lanes, step.b + lanes
    self.steps = [step for step in self.steps if min(step.a, step.b) >= 0 and step.most <= MOST]
    for v in (self.inner, self.outer, self.near, self.far, self.edge):
      v += lanes * wide

  # ---- one look ----
  def look(self, read, wide, known, way, last=None):
    """read(x, y): the map there (..., paint, yellow, blue, seen); wide: m of a lane; known: lanes on this side beside us, None: not known;
    way: m since the last look; last(x): m to the last line on this side"""
    out = np.arange(wide / 2 - .8, (MOST + .5) * wide + .9, WIDE)
    x, y = np.meshgrid(ROWS, self.sign * out, indexing='ij')
    ground = read(x, y)
    paint, seen = ground[..., 0], ground[..., 3] > .5
    self.hatched(paint, seen, out, wide, last(AT) if last is not None else None, ground[..., 1])
    self.lanes(seen, out, wide, known, way)

  @property
  def color(self):
    """of the hatched ground and the line beside it, or None"""
    return None if self.hue is None or HUE[0] < self.hue < HUE[1] or not (self.on > .6).any() else 'white' if self.hue <= HUE[0] else 'yellow'

  def begins(self, line):
    """whether the hatched ground is what comes next after the line that is so many m from the middle of the lane"""
    on = self.on > .6
    return on.sum() >= 5 and abs(float(np.median(self.inner[on])) - line) < AFAR

  def hatched(self, paint, seen, out, wide, last, yellow):
    tilt, clear, known = askew(paint, seen)
    on = ((np.abs(tilt) > TILT) & (clear > STRONG) & (known > .5)).reshape(-1, CELL, len(out)).mean(1) > .5
    self.cells, self.lines = on & (tilt.reshape(-1, CELL, len(out)).mean(1) > 0), self.ridge(paint)
    inner, outer = np.zeros(len(AT)), np.zeros(len(AT))
    for j, row in enumerate(on):
      for a, b in runs(row, round(LEAST[1] / WIDE) - 1):
        # it lies beside a line that goes all the way; none is within the lanes
        beside = self.lines[j, max(a - 7, 0):a + 3].max() > .05 or last is not None and abs(out[a] - last[j]) < 1
        within = out[a] < wide / 2 - .4 or last is not None and out[a] < last[j] - AFAR
        if beside and not within and (not inner[j] or b - a > (outer[j] - inner[j]) / WIDE):
          inner[j], outer[j] = max(out[a] - .3, .1), out[b - 1] + .3
    there = inner > 0
    for a, b in runs(~there):                     # a gap in it: a shadow, or a car
      if b - a <= 3 and a > 0 and b < len(there):
        for v in (inner, outer):
          v[a:b] = np.interp([*range(a, b)], [a - 1, b], v[[a - 1, b]])
        there[a:b] = True
    for a, b in runs(there):
      low, high = (int(np.clip(np.searchsorted(out, np.median(v[a:b])), 0, len(out))) for v in (inner, outer))
      piece, half = paint[a * CELL:b * CELL, low + 3:high - 2], tilt[a * CELL:b * CELL, low + 3:max((low + high) // 2, low + 6)]
      # the nearer half: a wide one may be of two that meet in its middle
      if not (b - a >= LEAST[0] and piece.shape[1] >= 3 and np.mean(half > TILT) - np.mean(half < -TILT) > INWARD and
              max(again(piece[:, part], -v * WIDE / STEP) for v in (.6, 1., 1.6)
                  for part in (slice(None, half.shape[1]), slice(None))) > EVEN):
        there[a:b] = False
    cells = np.round(AT + self.rest - PLACES[0]).astype(int)
    known = known.reshape(-1, CELL, len(out)).mean((1, 2)) > .4
    if last is not None:                          # faint, in the shade: it may be there, or not
      at = np.clip(np.round((last[:, None] + np.arange(.1, 1.5, .1) - out[0]) / WIDE).astype(int), 0, len(out) - 1)
      known &= tilt.reshape(-1, CELL, len(out)).mean(1)[np.arange(len(AT))[:, None], at].mean(1) < .2
    if there.sum() >= LEAST[0]:                   # so much of it tells its color better than a piece of a line does
      beside = np.repeat(there, CELL)[:, None] & (np.abs(out + .1 - np.repeat(inner, CELL)[:, None]) < .4)
      bright = beside & (paint > np.quantile(paint[beside], .75))
      hue = float(yellow[bright].sum() / max(paint[bright].sum(), 1e-3))
      self.hue = hue if self.hue is None else self.hue + .2 * (hue - self.hue)
    new = there & (self.on[cells] < .05)
    self.inner[cells[new]], self.outer[cells[new]] = inner[new], outer[new]
    f = .35
    self.inner[cells[there]] += f * (inner - self.inner[cells])[there]
    self.outer[cells[there]] += f * (outer - self.outer[cells])[there]
    self.on[cells[there]] += f * (1 - self.on[cells[there]])
    gone = known & ~there & (AT > 2) & (AT < 22)      # beside us and behind it is as it was when it could be seen better
    self.on[cells[gone]] *= 1 - f
    self.clear[cells[known & ~there]] += f * (1 - self.clear[cells[known & ~there]])
    self.clear[cells[there]] *= 1 - f

  @staticmethod
  def ridge(paint):
    """paint that goes on along the road for a metre, and beside it there is none"""
    s = paint.copy()
    s[:, 1:-1] = (paint[:, :-2] + paint[:, 1:-1] + paint[:, 2:]) / 3
    beside = np.zeros_like(s)
    beside[:, 4:] = s[:, :-4]
    beside[:, :-4] = np.maximum(beside[:, :-4], s[:, 4:])
    line = np.maximum(s - beside, 0).reshape(-1, CELL, s.shape[1]).mean(1)
    out = line.copy()
    for k in (1, 2):
      out[:, k:] = np.maximum(out[:, k:], line[:, :-k])
      out[:, :-k] = np.maximum(out[:, :-k], line[:, k:])
    return out

  def lanes(self, seen, out, wide, known, way):
    """known: how many lanes are on this side beside us; a step has to go with that"""
    ways = np.abs(self.HERE - (np.inf if known is None else known)) < .75
    if not ways.any():                            # or there are more than are looked at
      self.weigh(None, 0., way)
      return
    seen = seen.reshape(-1, CELL, len(out)).mean(1)
    ways, level, flat = self.WAYS[ways], self.LEVEL[ways], self.FLAT[ways]
    j, x0, x1 = np.arange(len(AT)), ways[:, 2:3], ways[:, 3:4]
    lines, near = np.clip(self.lines / np.maximum(FAINT, 3 * np.median(self.lines, 1))[:, None], 0, 1), 1 / (1 + (np.maximum(AT, 0) / 30) ** 2)
    at, straight = (np.clip(np.round(((v + .5) * wide - out[0]) / WIDE).astype(int), 0, len(out) - 1) for v in (level, ways[:, :1]))
    weight, line, old = seen[j, at] * near, lines[j, at], lines[j, straight]
    hatch = np.cumsum(self.cells, 1) * WIDE       # a lane has none; and the last line has it beside itself
    inside = np.clip((hatch[j, np.maximum(at - 4, 0)] - hatch[:, int(np.argmin(np.abs(out - wide / 2)))]) / .5, 0, 1)
    beside = np.clip((hatch[j, np.minimum(at + 12, len(out) - 1)] - hatch[j, at]) / .6, 0, 1)
    score = (weight * (line - .45) - inside + .4 * beside).sum(1)

    def of(part, line):
      """m of that part in sight, and how much of them is on paint"""
      n = (weight * part).sum(1)
      return n, (weight * line * part).sum(1) / np.maximum(n, 1e-3)
    over = (AT >= x0) & (AT < x1)
    (before, was), (on, there), (after, then) = of(AT < x0, line), of(over, line), of(AT >= x1, line)
    half = np.abs(level - (ways[:, :1] + ways[:, 1:2]) / 2) < .25
    middle, still, beyond = of(half, line)[1], of(half, old)[1], of(AT >= x1, old)[1]
    paint = self.lines[j, at]                     # and it remains the same paint: a rail that shines is no line
    ends = ways[:, 1] < ways[:, 0]                # there is a line beside us anyway: this one is not to go on farther out, too
    may = ~flat & (before >= 3) & (was > MUCH) & (on >= 5) & (on > KNOWN * (near * over).sum(1)) & (there > MUCH) & ((after < 3) | (then > MUCH))
    may &= (middle > np.where(ends, .7, .55)) & (middle - still > ALONE) & (~ends | (after >= 5) & (beyond < .3))
    may &= of(half, paint)[1] < np.maximum(SHINES[0], SHINES[1] * of(AT < x0, paint)[1])
    score = np.where(may, score - max(float(np.where(flat, score, 0.).max()), 0.), -np.inf)
    best = int(np.argmax(score))
    self.weigh(ways[best] if score[best] > OVER else None, float(score[best]), way)

  def weigh(self, new, more, way):
    """more: how much better that is than none"""
    met, part = None, min(abs(way) / 3, 1.)       # the same view again tells nothing new
    if new is not None:
      a, b, x0, x1 = int(new[0]), int(new[1]), *new[2:]
      gain, near = min(more, 15.) * part, NEAR[0] + NEAR[1] * (x1 - x0)
      met = next((s for s in self.steps if (s.a, s.b) == (a, b) and abs(s.middle - (x0 + x1) / 2) < near), None)
      if met is None and not any(s.sure and (s.a, s.b) == (a, b) for s in self.steps):
        met = Step(a, b, x0, x1, gain)
        self.steps.append(met)
      elif met is not None:
        share = min(.4, more / (more + met.weight))
        met.slid += share * ((x0 + x1) / 2 - met.middle)
        met.x0, met.x1 = met.x0 + share * (x0 - met.x0), met.x1 + share * (x1 - met.x1)
        met.weight, met.looks = min(met.weight + gain, 80.), met.looks + 1
    for s in self.steps:
      if s is not met and -4 < s.middle < 26:     # it would have to be seen
        s.weight -= 3. * part
      s.sure = s.weight > (DROP if s.sure else SURE) and (s.sure or s.looks >= 3 and s.middle > -6)
    self.steps = [s for s in self.steps if s.weight > 0 and s.x1 > (PAST if s.sure else PASSED - 2) and abs(s.slid) < SLID]

  @property
  def step(self):
    """the one that is nearest, or None"""
    return min((s for s in self.steps if s.sure and s.x1 > PASSED), key=lambda s: abs(s.middle), default=None)

  # ---- as it is drawn ----
  def tell(self, line, step):
    """line(x): m from the middle of the lane to the last line; step: s since it was told before. What is kept is how much of it is there and
    from where to where it reaches, m from the middle of the lane"""
    at, there = PLACES - self.rest, self.on > .6
    for a, b in runs(~there):
      there[a:b] |= 0 < a and b < len(there) and b - a <= 4
    last, want = line(at), np.zeros(len(at))
    for a, b in runs(there, 5):
      flat = np.ones(9) / 9
      inner, outer = (np.convolve(np.pad(v[a:b], 4, 'edge'), flat, 'valid') for v in (self.inner, self.outer))
      off = float(np.median(last[a:b] + GAP - inner))
      if off > AFAR:                              # the lanes are counted over it
        continue
      apart = off < -AFAR
      by = 0. if apart else off
      far = np.interp(at, at[a:b], last[a:b] + even(outer + by - last[a:b], EVENLY))
      for v in (far, far[::-1]):                  # it does not jut out
        for k in range(1, len(v)):
          v[k] = min(v[k], v[k - 1] + BROADER)
      near = np.interp(at, at[a:b], inner) if apart else last + GAP
      share = np.clip(1 - (at - at[b - 1] - FADES[0]) / (FADES[1] - FADES[0]), 0, 1) * (at >= at[a])
      share[b:] *= np.cumsum(self.clear[b:] > .5) == 0
      new, ease = share > want, np.where(self.shown <= 0, 1., 1 - np.exp(-step / .35))
      want[new] = share[new]
      self.near[new] += (ease * (near - self.near))[new]
      self.far[new] += (ease * (far - self.far))[new]
      self.apart[new] = apart
    self.near = np.where(self.apart > .5, self.near, last + GAP)
    self.shown += np.clip(want - self.shown, -step / .5, step / .5)
    self.edge = self.far.copy()
    for a, b in runs(self.shown > 0):             # what is told anew does not make it uneven, either
      self.edge[a:b] = last[a:b] + even(self.far[a:b] - last[a:b], 300.)

  def reach(self, x, last):
    """m from the middle of the lane to the far side of it; last: m to the last line, that is what is left where there is none"""
    at = PLACES - self.rest
    return last + np.interp(x, at, np.minimum(2 * self.shown, 1)) * np.maximum(np.interp(x, at, self.edge) - last, 0)

  def pieces(self):
    """what each is and which one, how much of it is there, and its corners (x, m from the middle): stripes and the rim. They lie still on
    the road"""
    at, on = PLACES - self.rest, np.flatnonzero(self.shown > 0)
    if not len(on):
      return [], np.zeros(0), np.zeros((0, 4, 2))
    share = self.shown * np.clip((self.edge - self.near - THIN) / .3, 0, 1)
    low, high = at[on[0]], at[on[-1]]
    n = np.arange(np.ceil((low + self.zero) / PITCH), (high + self.zero) // PITCH + 1)
    x = n * PITCH - self.zero
    here, rim = (np.interp(at, at[on], v[on]) for v in (self.near, self.edge))      # nothing is known of it where there is none
    near, far = np.interp(x, at, here), np.interp(x, at, rim)
    back = x - (far - near)                       # they lead back into the lane, half way between along and across
    h, inside = STRIPE / 2, RIM / 2 - .01         # and end at the rim, not on it
    left, right = (np.interp(back + v, at, rim) - inside for v in (h, -h))
    apart = np.interp(at, at[on], self.apart[on])
    near = near + inside * np.interp(x, at, apart)
    names, alpha = [('stripe', int(k)) for k in n], [np.interp(x, at, share)]
    rings = [np.stack([np.stack([x - h, near], 1), np.stack([x + h, near], 1), np.stack([back + h, left], 1), np.stack([back - h, right], 1)], 1)]
    n = np.arange((low + self.zero) // PIECE, (high + self.zero) // PIECE + 1)
    a, h = n * PIECE - self.zero, RIM / 2         # each as long as the others, also the first and the last: they fade, and none of them grows
    b = a + PIECE
    for what, v, of in (('rim', rim, share), ('inner', here, share * apart))[:2 if apart.max() > 0 else 1]:
      y0, y1 = np.interp(a, at, v), np.interp(b, at, v)
      names += [(what, int(k)) for k in n]
      alpha.append(np.interp((a + b) / 2, at, of))
      rings.append(np.stack([np.stack([a, y0 - h], 1), np.stack([b, y1 - h], 1), np.stack([b, y1 + h], 1), np.stack([a, y0 + h], 1)], 1))
    return names, np.concatenate(alpha), np.concatenate(rings)
