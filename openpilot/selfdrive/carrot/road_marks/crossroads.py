"""Where other roads go off: the junctions the comma reads in its road map (junctions.py), set into the tidy road at the crosswalks and openings
that the camera sees. Like the rest of the drawing: right angles, round corners, one shape, rather than each place as it is."""
import math

import numpy as np

CORNER = 3., 4.5, 6.5, 8., 8., 8.     # m, the radius of the kerb by how much of a road it is
OUT = 26.                             # m a side road is drawn beyond its corners
ROUND = 16.                           # m from where a kerb begins to turn to the side road's edge, at most
WIDE = 28.                            # m from a large road's edge to the crosswalk before it, at most
OFF = 10.                             # m the map and the GPS may be off along the way
SEEN = 85.                            # m ahead
ARC = 7                               # points of a corner; two more follow along the road
ON = 1000.                            # m: for good
FIRST = np.append(np.linspace(1, 0, ARC), (0., 0.))[:, None]


class Junction:
  def __init__(self, name, p, arms, on):
    self.name, self.p, self.n, self.missed, self.lost, self.alpha = name, p, 0, 0, False, 0.
    self.arms, self.on = arms, on
    wide, rank = max((a[1], a[2]) for a in arms if a[2] == max(v[2] for v in arms))
    self.low, self.high = -wide / 2 - CORNER[rank], wide / 2 + CORNER[rank]       # from where to where the kerbs turn, m from p
    self.sure = False                                     # the camera agrees
    self.sides, self.lines = {}, None                     # what is drawn, in the world: {1 left, -1 right: (near, far, rank)}
    self.head = 0.                                        # of this road there


class Crossroads:
  def __init__(self):
    self.names, self.all = 0, []

  def hear(self, told, tidy, marks):
    """told: [(m ahead, [(direction, width, rank), ...], onward or None), ...] from the map"""
    if tidy.middle is None or tidy.blind > 3:
      return
    met = set()
    at = [float(tidy.of(marks.ahead(c.p))[0, 0]) for c in self.all]
    for s, arms, on in told:
      if not arms or not -40 < s < 130:
        continue
      near = [(abs(s - x), n) for n, x in enumerate(at) if n not in met and abs(s - x) < 14]
      p = marks.world(*tidy.to(s, 0.))
      if near:
        n = min(near)[1]
        c = self.all[n]
        c.p = c.p + max(1 / (c.n + 1), .1) * (p - c.p)
        c.arms, c.on, c.missed = arms, on, 0
      elif s > 12:                                # not one the car stands in already
        self.names += 1
        n, c = len(self.all), Junction(self.names, p, arms, on)
        self.all.append(c)
        at.append(s)
      else:
        continue
      c.n += 1
      met.add(n)
    for n, c in enumerate(self.all):
      if n not in met and 12 < at[n] < 110:       # the way turned out to be another one
        c.missed += 1
        c.lost = c.lost or c.missed > 2

  def settle(self, tidy, marks):
    """to where the camera has its crosswalks, and openings in the kerb: a large junction begins right behind the one before it"""
    if tidy.blind > 3:
      return
    walks = [(float(tidy.of(marks.ahead(r.p))[0, 0]), r.length / 2) for r in tidy.rows if r.kind == 'crosswalk' and not r.lost and r.good > 2]
    for c in self.all:
      x, rank = float(tidy.of(marks.ahead(c.p))[0, 0]), max(a[2] for a in c.arms)
      if not 3 < x < 70:
        continue
      half = max(a[1] for a in c.arms if a[2] == rank) / 2
      usual, room = half + CORNER[rank], half + (WIDE if rank > 1 else 10.)
      low = high = None
      if rank:
        low = max((w + h + 1 - x for w, h in walks if -room < w + h + 1 - x < -2), default=None)
        high = min((w - h - 1 - x for w, h in walks if 2 < w - h - 1 - x < room), default=None) if c.on is not None else None
      if low is None and high is None:
        holes = [h for h in (tidy.edges[0 if a[0] > 0 else 1].hole(x + (c.low + c.high) / 2, half + 8) for a in c.arms) if h is not None]
        if not holes or abs(middle := max(holes, key=lambda v: v[1])[0] - x) > OFF:
          continue
        low, high = middle - usual, middle + usual
      elif high is None:                          # the other side is as far away as usual, at least
        high = max(usual, low + 2 * usual)
      elif low is None:
        low = min(-usual, high - 2 * usual)
      k = .2 if c.sure else 1.
      c.low, c.high, c.sure = c.low + k * (low - c.low), c.high + k * (high - c.high), True

  def tell(self, tidy, marks, step, kerbs):
    """kerbs: m from the middle of the lane to the left and to the right one at tidy.ALONG, and how much of them is there; that is changed
    where a road goes off"""
    from openpilot.selfdrive.carrot.road_marks.tidy import ALONG
    out = dict(sides=[], leftOpen=[], rightOpen=[], roadEnd=0.)
    lines, known = [], tidy.middle is not None
    slope = math.atan(float(np.interp(4., ALONG, np.gradient(tidy.middle, ALONG)))) if known else 0.
    for c in list(self.all):
      ahead = float(marks.ahead(c.p)[0])
      if ahead < -45 or np.hypot(*marks.ahead(c.p)) > 160 or c.lost and c.alpha <= 0:
        self.all.remove(c)
        continue
      x = float(tidy.of(marks.ahead(c.p))[0, 0]) if known else ahead
      if known and c.sides and tidy.blind <= 3 and abs(math.remainder(marks.pose[2] + slope - c.head, 2 * math.pi)) > .7:
        c.lost = True                             # the car has turned off there, and is on that side road now
      if known and tidy.blind <= 3 and 2 < x and c.n > 1:
        self.shape(c, x, tidy, marks, step, kerbs)
      show = bool(c.sides) and -6 - c.high < x < SEEN and not c.lost and (c.sure or max(s[2] for s in c.sides.values()) > 0)
      c.alpha = min(max(c.alpha + (step if show else -step) / .5, 0.), 1.)
      if c.alpha <= 0 or not c.sides:
        continue
      for sign, (near, far, rank) in c.sides.items():
        a, b, middle = (marks.ahead(v) for v in (near, far, c.lines))
        out['sides'].append(dict(id=2 * c.name + (sign > 0), alpha=round(c.alpha, 3), centerLine=rank > 1,
                                 inner=(middle * (1, -1)).round(2).ravel().tolist(),
                                 near=(a * (1, -1)).round(2).ravel().tolist(), far=(b * (1, -1)).round(2).ravel().tolist()))
      ends = c.on is None
      if not known and ends:                      # its far kerb goes on from one side to the other
        out['roadEnd'] = round(float(marks.ahead(c.lines[1])[0]), 2) or .01
      if not known or c.alpha < .5:
        continue
      for sign, name, far, share in ((1, 'leftOpen', *kerbs[0]), (-1, 'rightOpen', *kerbs[1])):
        if sign in c.sides:
          near, end = (float(tidy.of(marks.ahead(p[0]))[0, 0]) for p in c.sides[sign][:2])
          out[name] += [round(near, 2), ON if ends else round(end, 2)]
          middle, from_, to = (near + end) / 2, np.interp(near - 10, ALONG, share), np.interp(end + 10, ALONG, share)
          reach = (ALONG > near - 12) & (ALONG <= middle)
          share[reach] = np.maximum(share[reach], from_)
          reach = (ALONG > middle) & (ALONG < end + 12)
          share[reach] = np.maximum(share[reach], to)
        elif ends:
          out[name] += [round(float(tidy.of(marks.ahead(c.lines[1]))[0, 0]), 2), ON]
      if ends:
        out['roadEnd'] = round(float(tidy.of(marks.ahead(c.lines[1]))[0, 0]), 2)
      if ends or len(c.sides) > 1 or max(s[2] for s in c.sides.values()) > 1:
        a, b = (float(tidy.of(marks.ahead(p))[0, 0]) for p in c.lines)
        for r in tidy.rows:                       # none between the stop line and the last crosswalk either
          if not r.lost and (r.kind == 'crosswalk' or r.kind == 'stopLine'):
            w, h = float(tidy.of(marks.ahead(r.p))[0, 0]), r.length / 2
            if a - 14 < w < a + 1 and r.kind == 'crosswalk' or a - 16 < w < a:
              a = min(a, w - h)
            elif b - 1 < w < b + 12 and r.kind == 'crosswalk':
              b = max(b, w + h)
        lines += [round(a, 2), ON if ends else round(b, 2)]
    return out, lines

  def shape(self, c, x, tidy, marks, step, kerbs):
    from openpilot.selfdrive.carrot.road_marks.tidy import ALONG
    ends, sides, spots = c.on is None, {}, []
    slope = np.gradient(tidy.middle, ALONG)
    turn = math.atan(float(np.interp(x, ALONG, slope)))
    u, o, top = np.array([math.cos(turn), math.sin(turn)]), tidy.to(x, 0.), max(a[2] for a in c.arms)
    limit = math.radians(90 if ends else 60)
    for sign in (1, -1):
      arms = [a for a in c.arms if a[0] * sign > 0]
      if not arms:
        continue
      angle, wide, rank = max(arms, key=lambda a: (a[2], -abs(abs(a[0]) - math.pi / 2)))
      if rank == 0 and not c.sure:
        continue
      a = min(max(abs(angle), limit), math.pi - limit)
      own, other = (kerbs[0][0], kerbs[1][0]) if sign > 0 else (kerbs[1][0], kerbs[0][0])
      k, middle = float(np.interp(x, ALONG, own)), float(np.interp(x, ALONG, own) - np.interp(x, ALONG, other)) / 2

      def place(p, own=own, sign=sign, k=k):
        """from beside the road, straight, into the car's frame: the kerb it begins at may bend"""
        d = p[:, 1]
        bent = np.clip(1 - (d - k) / 8, 0, 1)[:, None]
        along = tidy.to(x + p[:, 0], (d + (np.interp(x + p[:, 0], ALONG, own) - k) * bent[:, 0]) * sign)
        return bent * along + (1 - bent) * (o + p[:, :1] * u + (d * sign)[:, None] * (-u[1], u[0]))

      way, usual = np.array([math.cos(a), math.sin(a)]), CORNER[rank]
      low, high, shift = c.low, c.high, 0.
      if rank < top:
        shift = max(v[1] for v in c.arms if v[2] == top) / 2 - wide / 2 if ends else 0.      # both along the same kerb there
        low, high = max(shift - wide / 2 - usual, low), min(shift + wide / 2 + usual, high)
      corners = []
      for side, inner, turns in ((1, math.pi - a, low), (-1, a, high)):      # the corner before it, that behind it
        edge = shift + (k - middle) / math.tan(a) - side * wide / 2 / math.sin(a)      # of the side road, at our kerb
        t = min(max(side * (edge - turns), usual / math.tan(inner / 2)), ROUND)
        q = np.array([(min if side > 0 else max)(turns + side * t, -side * 2.5), k])
        r = t * math.tan(inner / 2)
        start, stop = q + (-side * t, 0.), q + t * way
        m = start + (0., r)
        f = np.arctan2(*(stop - m)[::-1]) + math.pi / 2                # turned from straight down
        f = np.linspace(0, (f + math.pi) % (2 * math.pi) - math.pi, ARC)
        corners.append(m + r * np.stack([np.sin(f), -np.cos(f)], 1))
      if ends:                                                         # there it goes straight on
        corners[1] = np.stack([np.full(ARC, shift + wide / 2), corners[0][:, 1]], 1)
      last = max(float(p[-1] @ way) for p in corners)
      near, far = (np.vstack([p, *(p[-1] + (last + v - p[-1] @ way) * way for v in (OUT / 2, OUT))]) for p in corners)
      spots += [(near[0, 0], far[0, 0])]
      sides[sign] = marks.world(*place(near).T), marks.world(*place(far).T), rank
    if not sides:
      return
    a, b, c.head = min(v[0] for v in spots), max(v[1] for v in spots), marks.pose[2] + turn
    lines = np.array([marks.world(*tidy.to(x + v, 0.)) for v in (a, b)])
    ease = 1 - math.exp(-step / .35)
    for sign, (near, far, rank) in sides.items():
      old = c.sides.get(sign)
      if old is not None and c.alpha > 0:
        # its beginning stays at our kerb, which moves by itself
        near, far = (was + ease * (new - was) + (1 - ease) * FIRST * (new[0] - was[0]) for was, new in zip(old, (near, far), strict=False))
      c.sides[sign] = near, far, rank
    c.lines = lines if c.lines is None or c.alpha <= 0 else c.lines + ease * (lines - c.lines)
