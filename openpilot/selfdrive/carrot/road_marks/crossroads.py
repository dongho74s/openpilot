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
ARC = 7                               # points of a corner
ALONE = .22, .36, .52, .75, 1.         # and more of them along the road, parts of OUT
ON = 1000.                            # m: for good
COMES = 2.6                           # s of its way ahead, when the car turns off
HALF = 1.3                            # m to either side of its way that must be road
ROOM = .5                             # m, and to the kerb
TIGHT = .25                           # rad/m, more than any car turns
WAY = 160.                            # m of its way that are looked at
BESIDE = 18.                          # m the way may turn off before or behind a junction of the map that is the one it takes
NEW = 6.                              # m wide is a side road that only the way of the car tells of
FIRST = np.append(np.linspace(1, 0, ARC), np.zeros(len(ALONE)))[:, None]


def faded(alpha, there, step):
  """Half a second from nothing to all of it."""
  return round(min(max(alpha + (step if there else -step) / .5, 0.), 1.), 4)


class Junction:
  def __init__(self, name, p, arms, on):
    self.name, self.p, self.n, self.missed, self.lost, self.alpha = name, p, 0, 0, False, 0.
    self.sure = False                                     # the camera agrees
    self.goes(arms, on)
    self.sides, self.lines = {}, None                     # what is drawn, in the world: {1 left, -1 right: (near, far, rank)}
    self.there, self.part, self.other = set(), {}, 0      # the sides the map has, how much of each is shown, how often it had fewer
    self.head = 0.                                        # of this road there
    self.turned = False                                   # the car turns off there, on the way it was moved to
    self.taken, self.meant = False, False                 # it is the one the car is going to turn off at, and not only the model says so
    self.side, self.told, self.idle = 0, False, 0.        # to which side, whether the driver signalled that, and for how many s nothing tells of it
    self.own = False                                      # not in the map
    self.give = {}                                        # m along our road that each point of a side's two edges makes way for the car
    self.lean = {}                                        # and how much a side road goes off at another angle than in the map

  def as_driven(self, sign):
    """the edges of a side road, with what the way of the car changes in them"""
    near, far, _ = self.sides[sign]
    u = np.array([math.cos(self.head), math.sin(self.head)])
    across = np.array([-u[1], u[0]]) * sign
    lean, give = self.lean.get(sign, 0.), self.give.get(sign, (0., 0.))
    return [p + (lean * np.maximum((p - p[0]) @ across, 0.)[:, None] + g) * u for p, g in zip((near, far), give, strict=True)]

  def goes(self, arms, on):
    self.arms, self.on = arms, on
    if not self.sure:
      wide, rank = max((a[1], a[2]) for a in arms if a[2] == max(v[2] for v in arms))
      self.low, self.high = -wide / 2 - CORNER[rank], wide / 2 + CORNER[rank]     # from where to where the kerbs turn, m from p


class Crossroads:
  def __init__(self):
    self.names = 0
    self.reset()

  def reset(self):
    self.all = []
    self.way, self.off, self.surely = None, 0, False      # the car's way ahead, to which side it turns off, and whether not only the model says so
    self.since = 0.                                       # s that it has done so

  @property
  def near(self):
    """whether the car is going to turn off, or does: up to there its road goes on, also when its lines are not seen any more"""
    return any(c.taken and c.meant and not c.lost for c in self.all)

  def going(self, marks, tidy, step):
    """The way of the car, where it turns off: the model's. When the driver signals too, or our road ends there, the junction it takes is
    where it turns, whatever the map and the GPS say, and there is one if the map has none. Without that it is one of the map just there."""
    self.way, off = None, 0
    now, plan = marks.time or 0., marks.plan
    if plan is not None and 0 <= now - plan[0] < 1.5 and marks.speed > .3:
      p = plan[1]
      along = np.append(0., np.cumsum(np.hypot(*np.diff(p, axis=0).T)))
      ahead = marks.ahead(p)
      first = along[int(np.argmin(np.hypot(*ahead.T)))]
      s = np.arange(first, min(along[-1], first + WAY), .5)
      if len(s) > 8:
        q = np.stack([np.interp(s, along, p[:, 0]), np.interp(s, along, p[:, 1])], 1)
        h = np.unwrap(np.arctan2(*np.gradient(q, axis=0).T[::-1]))
        h += 2 * math.pi * round((marks.pose[2] - h[0]) / (2 * math.pi))
        end = np.append(np.flatnonzero(np.abs(h[4:] - h[:-4]) > 2 * TIGHT), len(h))[0]      # where it means to stop it may go anywhere
        q, h = q[:end], h[:end]
        turn = float(h[-1] - h[0]) if end > 8 else 0.
        self.way = (q, h) if end > 8 else None
        off = (1 if turn > 0 else -1) if .87 < abs(turn) < 2.3 else 0
    off = off if marks.signal in (0, off) else 0
    self.since, self.off, self.surely = self.since + step if off == self.off else 0., off, off != 0 and marks.signal == off
    if not self.off or self.since < .4:
      return
    q, h = self.way
    n = int(np.argmax(np.abs(h - h[0]) > .78))
    at, u = q[n], np.array([math.cos(h[0]), math.sin(h[0])])      # half around
    if tidy.middle is not None and tidy.blind <= 14:
      bend = marks.pose[2] + math.atan(tidy.at(float(marks.ahead(at)[0]))[1])
      if math.remainder(h[n] - bend, 2 * math.pi) * off < .4:
        return                                            # our own road goes that way

    def misses(c):
      """how far from where the way turns off at it: before it to the right, about in the middle of it to the left"""
      wide = max((a[1] for a in c.arms if a[0] * off > 0), default=c.arms[0][1])
      return abs((c.p - at) @ u - (wide / 2 + 1 if off < 0 else 3.5 - wide / 4)) + 6. * c.own

    c = min((c for c in self.all if not c.lost and any(a[0] * off > 0 for a in c.arms)), key=misses, default=None)
    must = c is not None and c.on is None and self.since > .8 and misses(c) < BESIDE + 12      # our road ends there
    if not self.surely and not must and (c is None or misses(c) > OFF):
      return
    self.surely = self.surely or must or self.since > 1.5
    if not must and (c is None or misses(c) > BESIDE):
      x = float(tidy.of(marks.ahead(at))[0, 0]) + (NEW / 2 + 1 if off < 0 else 2) if tidy.middle is not None and tidy.blind <= 14 else 0.
      if self.since < .8 or not 5 < x < 60 or any(abs((v.p - at) @ u) < 35 for v in self.all if not v.lost):
        return
      self.names += 1
      c = Junction(self.names, marks.world(*tidy.to(x, 0.)), [(math.pi / 2 * off, NEW, 0)], 0.)
      c.own, c.n = True, 2
      self.all.append(c)
    for v in self.all:
      if v is not c and not v.turned:
        v.taken, v.lost = False, v.lost or v.own
    c.told = marks.signal == off or c.told and c.taken and c.side == off
    c.taken, c.meant, c.side, c.idle = True, c.taken and c.meant or self.surely, off, 0.

  def kept(self, c, tidy, marks, step):
    """Whether the car still means to turn off there. While it waits its way says little, and in the turn there is not much left of it."""
    d = abs(math.remainder(marks.pose[2] - c.head, 2 * math.pi)) if c.sides else 0.
    here = abs(math.atan(tidy.at(0.)[1])) if tidy.middle is not None and tidy.blind <= 3 else d      # our road may bend up to there
    if c.turned and (d < .15 or d < .4 and here < .15) and not self.off:
      c.turned = False                                    # it did not turn off, but came back
    d = min(d, here)
    if not c.turned and d < .3 and (marks.speed > .3 or marks.signal != c.side and (marks.signal or c.told)):
      c.idle += step
    if c.idle > 1.5:
      c.taken, c.meant, c.lost = False, False, c.lost or c.own

  def hear(self, told, tidy, marks):
    """told: [(m ahead, [(direction, width, rank), ...], onward or None), ...] from the map"""
    from openpilot.selfdrive.carrot.road_marks.tidy import ALONG
    if tidy.middle is None or tidy.blind > 3:
      return
    met, ways = set(), tidy.ways()                        # told along the way, which may bend; what is beyond its end goes straight on
    at = [float(np.interp(x, ALONG, ways) + max(x - ALONG[-1], 0)) for x in (tidy.of(marks.ahead(c.p))[0, 0] for c in self.all)]

    def same(c, d, arms, on):
      """the one the car takes may be far from where the map has it, but then nothing else is different"""
      return d < 14 or c.taken and d < BESIDE + 12 and (on is None) == (c.on is None) and {a[0] > 0 for a in c.arms} == {a[0] > 0 for a in arms}
    for s, arms, on in told:
      if not arms or not -40 < s < 130:
        continue
      near = [(abs(s - x), n) for n, x in enumerate(at) if n not in met and same(self.all[n], abs(s - x), arms, on)]
      p = marks.world(*tidy.to(float(np.interp(s, ways, ALONG) + max(s - ways[-1], 0) * math.cos(math.atan(tidy.at(ALONG[-1])[1]))), 0.))
      if near:
        n = min(near)[1]
        c = self.all[n]
        if not c.turned and not c.taken:
          c.p = c.p + max(1 / (c.n + 1), .1) * (p - c.p)
        c.missed, fewer = 0, {a[0] > 0 for a in c.arms} - {a[0] > 0 for a in arms} or (on is None) != (c.on is None)
        c.other = c.other + 1 if fewer else 0
        if c.other != 1:                          # it must say so twice
          c.goes(arms, on)
          c.own = False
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
      if n not in met and -10 < at[n] < 110 and not c.taken:      # the way turned out to be another one
        c.missed += 1
        c.lost = c.lost or c.missed > (1 if at[n] < 40 else 2)

  def settle(self, tidy, marks):
    """to where the camera has its crosswalks, and openings in the kerb: a large junction begins right behind the one before it"""
    if tidy.blind > 3:
      return
    walks = [(float(tidy.of(marks.ahead(r.p))[0, 0]), r.length / 2) for r in tidy.rows if r.kind == 'crosswalk' and not r.lost and r.good > 2]
    for c in self.all:
      x, rank = float(tidy.of(marks.ahead(c.p))[0, 0]), max(a[2] for a in c.arms)
      if c.turned or c.taken or not 3 < x < 70:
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
    self.going(marks, tidy, step)
    for c in list(self.all):
      ahead = float(marks.ahead(c.p)[0])
      if ahead < -45 or np.hypot(*marks.ahead(c.p)) > 160 or c.lost and c.alpha <= 0:
        self.all.remove(c)
        continue
      if c.taken:
        self.kept(c, tidy, marks, step)
      self.driven(c, marks, step)
      x = float(tidy.of(marks.ahead(c.p))[0, 0]) if known else float(marks.ahead(c.p)[0])
      if known and c.sides and tidy.blind <= 3 and \
          abs(math.remainder(marks.pose[2] + math.atan(tidy.at(x)[1]) - c.head, 2 * math.pi)) > .7:
        c.lost = True                             # the car has turned off there, and is on that side road now
      if known and tidy.blind <= (14 if c.own and not c.sides else 3) and 2 < x and c.n > 1:
        self.shape(c, x, tidy, marks, step, kerbs)
      show = bool(c.sides) and -6 - c.high < x < SEEN and not c.lost and (c.sure or c.taken or max(s[2] for s in c.sides.values()) > 0)
      before, c.alpha = c.alpha, faded(c.alpha, show, step)
      for sign in list(c.sides):                  # one of them may turn out not to be there
        c.part[sign] = 1. if before <= 0 and sign in c.there else faded(c.part.get(sign, 0.), sign in c.there, step)
        if c.part[sign] <= 0:
          del c.sides[sign], c.part[sign]
          c.give.pop(sign, None)
          c.lean.pop(sign, None)
      if c.alpha <= 0 or not c.sides:
        continue
      shown = {k: (*c.as_driven(k), c.sides[k][2]) for k in c.sides}
      for sign, (near, far, rank) in shown.items():
        a, b, middle = (marks.ahead(v) for v in (near, far, c.lines))
        out['sides'].append(dict(id=2 * c.name + (sign > 0), alpha=round(min(c.alpha, c.part[sign]), 3), centerLine=rank > 1,
                                 inner=(middle * (1, -1)).round(2).ravel().tolist(),
                                 near=(a * (1, -1)).round(2).ravel().tolist(), far=(b * (1, -1)).round(2).ravel().tolist()))
      ends = c.on is None
      if not known and ends:                      # its far kerb goes on from one side to the other
        out['roadEnd'] = round(float(marks.ahead(c.lines[1])[0]), 2) or .01
      if not known or c.alpha < .5:
        continue
      for sign, name, far, share in ((1, 'leftOpen', *kerbs[0]), (-1, 'rightOpen', *kerbs[1])):
        if sign in c.sides and c.part[sign] >= .5:
          near, end = (float(tidy.of(marks.ahead(p[0]))[0, 0]) for p in shown[sign][:2])
          out[name] += [round(near, 2), ON if ends else round(end, 2)]
          middle, from_, to = (near + end) / 2, np.interp(near - 10, ALONG, share), np.interp(end + 10, ALONG, share)
          reach = (ALONG > near - 12) & (ALONG <= middle)
          share[reach] = np.maximum(share[reach], from_)
          reach = (ALONG > middle) & (ALONG < end + 12)
          share[reach] = np.maximum(share[reach], to)
        elif ends:
          out[name] += [round(float(tidy.of(marks.ahead(c.lines[1]))[0, 0]), 2), ON]
      if ends:
        out['roadEnd'] = round(float(tidy.of(marks.ahead(c.lines[1]))[0, 0]), 2) or .01      # nothing is none
      if ends or len(c.sides) > 1 or max(s[2] for s in c.sides.values()) > 1:
        a, b = (float(tidy.of(marks.ahead(p))[0, 0]) for p in c.lines)
        a = min(a, x + c.low) if c.sure and not c.turned and not c.taken else a       # the crosswalk may be further away from the corner
        for r in tidy.rows:                       # none between the stop line and the last crosswalk either
          if not r.lost and (r.kind == 'crosswalk' or r.kind == 'stopLine'):
            w, h = float(tidy.of(marks.ahead(r.p))[0, 0]), r.length / 2
            if a - 14 < w < a + 1 and r.kind == 'crosswalk' or a - 16 < w < a:
              a = min(a, w - h)
            elif b - 1 < w < b + 12 and r.kind == 'crosswalk':
              b = max(b, w + h)
        lines += [round(a, 2), ON if ends else round(b, 2)]
    return out, lines

  def driven(self, c, marks, step):
    """The map and the GPS are a few meters off, but where the car turns off there is road: the junction comes to its way."""
    d = math.remainder(marks.pose[2] - c.head, 2 * math.pi)
    going = self.off if c.taken and self.surely else 0
    turning = .15 < abs(d) < 2. and d * (going or d) > 0 and np.hypot(*marks.ahead(c.p)) < 30       # our road may bend up to there
    sign = going or (1 if d > 0 else -1) * turning
    if not c.turned and not (c.taken and marks.speed <= .3):
      for was, ease in ((c.give, .25), (c.lean, .5)):
        was.update({k: v * math.exp(-step / ease) for k, v in was.items() if k != sign or was is c.lean and not c.taken})
    if sign not in c.sides or c.alpha <= 0 or marks.speed < (1. if turning else .3):
      return
    near, far, rank = c.sides[sign]
    u = np.array([math.cos(c.head), math.sin(c.head)])
    n = np.array([-u[1], u[0]]) * sign
    if self.way is not None and (self.way[1][-1] - self.way[1][0]) * sign > -.3:
      way, h = self.way
    else:
      t = np.arange(0, COMES, .25)                            # as it turns now it goes on
      h = marks.pose[2] + marks.turn * t * np.array([[1.], [.5]])
      way, h = marks.pose[:2] + (marks.speed * t)[:, None] * np.stack([np.cos(h[1]), np.sin(h[1])], 1), h[0]
    turned = np.array([math.remainder(v - c.head, 2 * math.pi) for v in h]) * sign
    aside = np.stack([-np.sin(h), np.cos(h)], 1) * sign * HALF
    inner, outer = way + aside, way - aside                   # its two sides, seen from the junction

    def straight(edge, across):
      """how far along our road the side road's edge is, straight on to where it would cross ours"""
      (x0, y0), (x1, y1) = ((p @ u, p @ n) for p in (edge[-3], edge[-1]))
      return x0 + (across - y0) * (x1 - x0) / max(y1 - y0, 1e-3)
    # where it has turned off it goes along the side road, which may have another angle there than in the map
    p, across = way @ u, way @ n
    on = np.flatnonzero((turned > .95) & (turned < 2.2))
    if c.on is not None and len(on) and across[on[-1]] - across[on[0]] > 5:
      a = on[across[on] < across[on[-1]] - 3]                  # over its last 9 m
      a = a[np.argmin(np.abs(across[a] - across[on[-1]] + 9))]
      (x0, y0), (x1, y1) = ((v @ u, v @ n) for v in (near[-3], near[-1]))
      lean = float(np.clip((p[on[-1]] - p[a]) / (across[on[-1]] - across[a]) - (x1 - x0) / max(y1 - y0, 1e-3), -.6, .6))
      c.lean[sign] = c.lean.get(sign, 0.) + (1 - math.exp(-step / .5)) * (lean - c.lean.get(sign, 0.))
    bent = c.lean.get(sign, 0.)
    near, far = (v + bent * np.maximum((v - v[0]) @ n, 0.)[:, None] * u for v in (near, far))
    # traffic keeps to the right: to the left it turns off beyond the middle, to the right before it
    reach = float(turned.max(initial=0.))
    on = (turned > min(1.05, reach - .1)) & (turned < 1.8) if reach > .5 else np.zeros(len(h), bool)
    move = 0.
    if on.any():
      (p, across), (q, past) = ((v[on] @ u, v[on] @ n) for v in (inner, outer))
      first, last = straight(near, across), straight(far, past)
      if rank > 1 and sign > 0:
        first = (first + straight(far, across)) / 2
      elif rank > 1:
        last = (last + straight(near, past)) / 2
      before, behind = float(np.min(p - first)) - ROOM, float(np.min(last - q)) - ROOM      # what there is to spare
      if min(before, behind) < 0:
        move = before if behind >= 0 else -behind if before >= 0 else (before - behind) / 2
    if 0 < abs(move) < 20:
      c.turned = c.turned or turning
      move = math.copysign(min(abs(move) * step / .4, 7. * step), move)
      c.p, c.lines = c.p + move * u, c.lines + move * u
      c.sides = {k: (a + move * u, b + move * u, v) for k, (a, b, v) in c.sides.items()}
      if c.sure:
        c.low = min(c.low - move, -1.)                        # its kerb still begins to turn where it was seen to
      near, far = near + move * u, far + move * u
    # and its corner is as round as the way is: what the car has passed stays as it is
    on = turned < 2.2
    for m, (side, edge) in enumerate(((inner, near), (outer, far))):
      p, across = (side @ u)[on], np.maximum.accumulate((side @ n)[on])
      give = c.give.setdefault(sign, np.zeros((2, len(near), 1)))[m]
      if len(p) < 4 or across[-1] - across[0] < 1 or m and c.on is None:
        continue
      here, last = edge @ n, min(max(float(turned[on][-1]), .5), math.pi - .5)
      free = np.interp(here, across, p) + np.maximum(here - across[-1], 0) / math.tan(last) - edge @ u
      ahead = here > across[0]                                # the others the car has passed, or our road bends
      if m and (turned[on] < .8).any():                       # only where it is beside the side road
        free[here < across[np.flatnonzero(turned[on] < .8)[-1]]] = -9.
      want = np.clip(np.maximum(free + ROOM, 0.) if m else np.minimum(free - ROOM, 0.), -20., 6.)
      want = np.where(ahead, want, give[:, 0] if c.turned or not ahead.any() else want[np.argmax(ahead)])[:, None]
      give += np.clip((1 - math.exp(-step / .25)) * (want - give), -8. * step, 8. * step)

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
      if rank == 0 and not c.sure and not c.taken:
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
      near, far = (np.vstack([p, *(p[-1] + (last + v - p[-1] @ way) * way for v in np.multiply(ALONE, OUT))]) for p in corners)
      spots += [(near[0, 0], far[0, 0])]
      sides[sign] = marks.world(*place(near).T), marks.world(*place(far).T), rank
    c.there = set(sides)
    if not sides:
      return
    a, b, c.head = min(v[0] for v in spots), max(v[1] for v in spots), marks.pose[2] + turn
    lines = np.array([marks.world(*tidy.to(x + v, 0.)) for v in (a, b)])
    ease, over = 1 - math.exp(-step / .35), np.array([-math.sin(c.head), math.cos(c.head)])
    for sign, (near, far, rank) in sides.items():
      old = c.sides.get(sign)
      if old is not None and c.alpha > 0:
        # its beginning stays at our kerb, which moves to the side by itself
        near, far = (was + ease * (new - was) + (1 - ease) * FIRST * ((new[0] - was[0]) @ over) * over for was, new in zip(old, (near, far), strict=False))
      c.sides[sign] = near, far, rank
    c.lines = lines if c.lines is None or c.alpha <= 0 else c.lines + ease * (lines - c.lines)
