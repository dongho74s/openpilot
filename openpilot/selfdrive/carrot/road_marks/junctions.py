"""The junctions ahead on the road the car is on, as the locally installed road map has them (navigation/local_roads.py): how far it is to
them, and which roads go off there, in which direction. For the drawing of the road only; tidy.py sets them into what the camera sees.

Runs on the comma, where the map is. It knows its roads as thin lines without a number of lanes: their widths are the usual ones."""
from functools import lru_cache
import math
import threading
import time

import numpy as np

AHEAD, BEHIND = 130., 45.             # m along the way
BESIDE = 18.                          # m the car may be from the map's line
AWRY = .6                             # rad between them
REACH = 25.                           # m a side road must go on
ONE = 30.                             # m: nearer to each other they are one junction, when the same road crosses in two halves
SKIP = 'motorway', 'motorway_link'
MOST = 200000                         # pairs of pieces of two roads that are looked at: more is no map
# how wide: a road of its own for each direction, one for both; how much of a road it is
ROADS = {'trunk': (10.5, 20., 4), 'primary': (10.5, 20., 4), 'secondary': (9., 14., 3), 'tertiary': (7., 10., 2), 'residential': (6., 6.5, 1),
         'unclassified': (6., 6.5, 1), 'living_street': (5.5, 5.5, 1), 'service': (5., 5., 0), 'trunk_link': (5., 6., 1), 'primary_link': (5., 6., 1),
         'secondary_link': (5., 6., 1), 'tertiary_link': (5., 6., 1), 'motorway': (11., 20., 5), 'motorway_link': (5., 6., 1)}


def turned(a):
  return (a + math.pi) % (2 * math.pi) - math.pi


def along(points):
  return np.concatenate([[0.], np.cumsum(np.hypot(*np.diff(points, axis=0).T))])


def point_at(points, way, s):
  return np.array([np.interp(s, way, points[:, 0]), np.interp(s, way, points[:, 1])])


class Way:
  """one road of the map, in metres (east, north) from the corner of the car's tile"""
  def __init__(self, points, detail, level):
    self.p, self.detail, self.level = points, detail, level
    self.s = along(points)
    self.low, self.high = points.min(0), points.max(0)


class Junctions:
  def __init__(self, archive):
    if not 12 <= archive.max_zoom <= 16:          # of finer ones there would be thousands around the car
      raise ValueError(f'zoom {archive.max_zoom}')
    self.archive, self.zoom = archive, archive.max_zoom
    self.lines = lru_cache(maxsize=24)(self._lines)
    self.around, self.ways, self.boxes = None, [], np.zeros((0, 4))
    self.on = None

  def _lines(self, x, y):
    from openpilot.selfdrive.navigation.vector_tile import decode_roads
    tile = self.archive.get(self.zoom, x, y)
    if tile is None:
      return []
    return [(r.points / r.extent, r.detail, int(r.bridge) - int(r.tunnel)) for r in decode_roads(tile) if r.detail in ROADS]

  def near(self, latitude, longitude):
    """where the car is, and the roads around it"""
    s, n = math.sin(math.radians(latitude)), 1 << self.zoom
    x, y = (longitude + 180) / 360 * n, (.5 - math.log((1 + s) / (1 - s)) / (4 * math.pi)) * n
    size = 40075016.686 * math.cos(math.radians(latitude)) / n
    tx, ty = int(x), int(y)
    reach = (AHEAD + 60) / size
    tiles = [(a, b) for a in range(int(x - reach), int(x + reach) + 1) for b in range(int(y - reach), int(y + reach) + 1)]
    if (tx, ty, *tiles) != self.around:
      self.around, self.on, self.ways = (tx, ty, *tiles), None, []
      for a, b in tiles:
        for points, detail, level in self.lines(a, b):
          p = (points + (a - tx, b - ty)) * (size, -size)
          p = p[np.append(True, np.hypot(*np.diff(p, axis=0).T) > .05)]
          if len(p) > 1:
            self.ways.append(Way(p, detail, level))
      self.boxes = np.array([(*w.low, *-w.high) for w in self.ways]).reshape(-1, 4)
    return np.array([(x - tx) * size, -(y - ty) * size])

  def within(self, low, high, reach):
    """the roads that may come as near as that to the box"""
    return [self.ways[n] for n in np.flatnonzero((self.boxes <= (*(high + reach), *(reach - low))).all(1))]

  def match(self, at, heading):
    """(way, m along it, +1 or -1 for the direction) the car is on, or None"""
    best = None
    for way in self.within(at, at, BESIDE):
      a, d = way.p[:-1], np.diff(way.p, axis=0)
      length = np.hypot(*d.T)
      t = np.clip(((at - a) * d).sum(1) / length ** 2, 0, 1)
      off = np.hypot(*(a + t[:, None] * d - at).T)
      angle = np.arctan2(d[:, 1], d[:, 0]) - heading
      awry = np.abs((angle + math.pi / 2) % math.pi - math.pi / 2)
      cost = off + 12 * awry + 5 * (ROADS[way.detail][2] == 0) - 4 * (self.on == (way.detail, way.level)) + 1e3 * ((off > BESIDE) | (awry > AWRY))
      n = int(cost.argmin())
      if cost[n] < 1e3 and (best is None or cost[n] < best[0]):
        best = cost[n], way, way.s[n] + t[n] * length[n], 1 if math.cos(angle[n]) > 0 else -1
    self.on = (best[1].detail, best[1].level) if best else None
    return best[1:] if best else None

  def follow(self, way, s, sign, reach, turn=1.):
    """(the points of the way from there on, the ways it consists of, [m where each begins], whether it ends there): at a fork as straight
    as possible"""
    p = way.p if sign > 0 else way.p[::-1]
    s = s if sign > 0 else way.s[-1] - s
    here, used, starts = point_at(p, along(p), s), [way], [0.]
    out = [here, *p[along(p) > s + .01]]
    came = p[-1] - point_at(p, along(p), along(p)[-1] - 12.)
    while True:
      points = np.array(out)
      length = along(points)
      if length[-1] >= reach:
        end = point_at(points, length, reach)
        return np.vstack([points[length < reach - .01], end]), used, starts, False
      if length[-1] > 1:                          # else it ends right where the car is
        came = points[-1] - point_at(points, length, max(length[-1] - 12., 0.))
      heading, found = math.atan2(*came[::-1]), []
      for other in self.within(points[-1], points[-1], 1.6):
        if any(other is u for u in used):
          continue
        for q in (other.p, other.p[::-1]):
          again = np.hypot(*(q[0] - points[-1])) > 1.5
          if again:                               # the same road once more, from the next tile: it begins somewhere before
            a, d = q[:-1], np.diff(q, axis=0)
            spots = a + np.clip(((points[-1] - a) * d).sum(1) / (d ** 2).sum(1), 0, 1)[:, None] * d
            gaps = np.hypot(*(spots - points[-1]).T)
            n = int(gaps.argmin())
            q = np.vstack([spots[n], q[n + 1:]])
            if gaps[n] > 1.5 or along(q)[-1] < 1 or other.detail != used[-1].detail:
              continue
          bend = abs(turned(math.atan2(*(point_at(q, along(q), 12.) - q[0])[::-1]) - heading))
          if not again or bend < .3:
            found.append((bend + .3 * (other.detail != used[-1].detail), bend, other, q[1:]))
      # where only one road goes on it is the same one round a bend; where there are several, that at an angle is another
      found = [f for f in found if f[1] < (turn if len(found) == 1 else min(turn, .6))]
      if not found:
        return points, used, starts, True
      on = min(found, key=lambda f: f[0])
      used.append(on[2])
      starts.append(float(length[-1]))
      out += list(on[3])

  def halves(self, way):
    """whether each direction has a road of its own there; two alleys side by side are only that, whichever way they were drawn"""
    if ROADS[way.detail][2] < 2:
      return False
    n = len(way.p) // 2
    a, b = way.p[max(n - 1, 0)], way.p[min(n, len(way.p) - 1)]
    if (a == b).all():
      return False
    middle, u = (a + b) / 2, (b - a) / np.hypot(*(b - a))
    for other in self.within(middle, middle, 30.):
      if other is way or other.detail != way.detail:
        continue
      p, d = other.p[:-1], np.diff(other.p, axis=0)
      size = np.hypot(*d.T)
      t = np.clip(((middle - p) * d).sum(1) / size ** 2, 0, 1)
      off = p + t[:, None] * d - middle
      if ((np.abs(off @ (-u[1], u[0])) > 4) & (np.hypot(*off.T) < 28) & ((d / size[:, None]) @ u < -.9)).any():
        return True
    return False

  def meets(self, path, used, levels):
    """[m along the path, the way, m along that way]: where others touch or cross it on the same level; levels: [(from, to, level), ...]"""
    out, way = [], along(path)
    a, d, low, high = path[:-1], np.diff(path, axis=0), path.min(0) - 2, path.max(0) + 2
    for other in self.within(low, high, 0.):
      if any(other is u for u in used) or other.detail in SKIP:
        continue
      close = ((np.maximum(other.p[1:], other.p[:-1]) >= low) & (np.minimum(other.p[1:], other.p[:-1]) <= high)).all(1)
      b, e, begins = other.p[:-1][close], np.diff(other.p, axis=0)[close], other.s[:-1][close]
      if not 0 < len(a) * len(b) < MOST:
        continue
      det = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
      r = b[None] - a[:, None]
      with np.errstate(divide='ignore', invalid='ignore'):
        t, u = (r[..., 0] * e[None, :, 1] - r[..., 1] * e[None, :, 0]) / det, (r[..., 0] * d[:, None, 1] - r[..., 1] * d[:, None, 0]) / det
        slack, loose = 1. / np.hypot(*d.T)[:, None], 1. / np.hypot(*e.T)[None]      # a metre: the map's points are rounded
        hit = (t >= -slack) & (t <= 1 + slack) & (u >= -loose) & (u <= 1 + loose) & (np.abs(det) > .2 / (slack * loose))
      for i, j in zip(*np.nonzero(hit), strict=True):
        s = way[i] + float(np.clip(t[i, j], 0, 1)) / slack[i, 0]
        o = begins[j] + float(np.clip(u[i, j], 0, 1)) / loose[0, j]
        level = any(begin - 2 < s < end + 2 and other.level == there for begin, end, there in levels)      # else it goes over or under it
        if level and not any(v[1] is other and abs(v[0] - s) < 3 for v in out):
          out.append((s, other, o))
    return out

  def ahead(self, latitude, longitude, bearing):
    """[(m to it, [(direction, width, rank) of a side road, ...], the direction in which the way goes on or None), ...]; directions in
    rad, left positive, from that in which the way comes there. None: it is not known on which road the car is"""
    at, heading = self.near(latitude, longitude), math.pi / 2 - math.radians(bearing)
    on = self.match(at, heading)
    if on is None:
      return None
    if on[0].detail in SKIP:
      return []
    way, s, sign = on
    front, used, starts, end = self.follow(way, s, sign, AHEAD)
    back, before, since, _ = self.follow(way, s, -sign, BEHIND)
    path = np.vstack([back[::-1], front[1:]])
    if len(path) < 2:
      return []
    behind = along(back)[-1]
    levels = [(behind + a, behind + b, w.level) for w, a, b in zip(used, starts, [*starts[1:], 1e3], strict=True)]
    levels += [(behind - b, behind - a, w.level) for w, a, b in zip(before, since, [*since[1:], 1e3], strict=True)]
    used = used + before[1:]
    length, spots = along(path), {}
    for s, other, o in self.meets(path, used, levels):
      before, after = point_at(path, length, s - 15), point_at(path, length, s)
      if np.hypot(*(after - before)) < 1:
        continue
      came = math.atan2(*(after - before)[::-1])
      for sign in (1, -1):
        side, *_ = self.follow(other, o, sign, REACH + 5, .9)
        reach = along(side)
        if len(side) < 2 or reach[-1] < REACH:
          continue
        a = turned(math.atan2(*(point_at(side, reach, 18.) - side[0])[::-1]) - came)
        if .5 < abs(a) < 2.65 or end and length[-1] - s < 3 and abs(a) < 2.65:
          wide, half = ROADS[other.detail], self.halves(other)
          spots.setdefault(round(s, 1), []).append((a, wide[0] if half else wide[1], wide[2], half))
    return [(s - behind, arms, on) for s, arms, on in self.joined(sorted(spots.items()), path, length, end)]

  def joined(self, spots, path, length, end):
    """those that are one junction: a road in two halves, or two roads that meet the way at nearly the same place"""
    groups = []
    for s, arms in spots:
      last = groups[-1] if groups else None
      if last is not None:
        same = any(abs(a[0] - b[0]) < .45 and a[2] == b[2] and a[3] and b[3] for _, before in last for a in before for b in arms)
        if s - last[-1][0] < (ONE if same and s - last[0][0] < 45 else 10):
          last.append((s, arms))
          continue
      groups.append([(s, arms)])
    out = []
    for group in groups:
      roads = []
      for s, arms in group:
        for a, wide, rank, _ in arms:
          old = next((r for r in roads if abs(r['a'] - a) < .5), None)
          if old is None:
            roads.append(dict(a=a, low=s - wide / 2, high=s + wide / 2, rank=rank, n=1))
          else:
            old.update(a=(old['a'] * old['n'] + a) / (old['n'] + 1), low=min(old['low'], s - wide / 2), high=max(old['high'], s + wide / 2),
                       rank=max(old['rank'], rank), n=old['n'] + 1)
      big = [r for r in roads if r['rank'] == max(v['rank'] for v in roads)]
      s = float(np.mean([(r['low'] + r['high']) / 2 for r in big]))
      on = None
      if not (end and length[-1] - s < 3):
        here = point_at(path, length, s)
        a, b = here - point_at(path, length, s - 15), point_at(path, length, s + 18) - here
        on = turned(math.atan2(*b[::-1]) - math.atan2(*a[::-1]))
      out.append((s, [(round(r['a'], 3), round((r['high'] - r['low']) * max(abs(math.sin(r['a'])), .5) if r['n'] > 1 else r['high'] - r['low'], 1), r['rank'])
                      for r in roads], None if on is None else round(on, 3)))
    return out


class Reader:
  """Looks at the map in a thread of its own, once a second while somebody asks. No map, no fix or a car that hardly moves: nothing new."""
  EVERY, UNASKED, AGAIN, START = 1., 5., 30., 4.      # s; START: from one start of the thread to the next
  SLOW = 3.                               # m/s: the direction of the GPS is worth nothing below

  def __init__(self, path=None):
    self.path, self.thread, self.asked, self.latest, self.started = path, None, 0., None, -1e9

  def read(self, wanted):
    """{'t': by the comma's clock, 'at': [[m ahead, [[direction, width, rank], ...], onward or None], ...]}, or None"""
    now = time.monotonic()
    if not wanted:
      return None
    self.asked = now
    if (self.thread is None or not self.thread.is_alive()) and now - self.started > self.START:
      self.started, self.thread = now, threading.Thread(target=self._run, name='junctions', daemon=True)
      try:
        self.thread.start()
      except RuntimeError:                        # no thread to be had: later
        self.thread = None
    latest = self.latest
    return latest if latest is not None and now - latest['t'] < 2 else None

  def _run(self):
    from openpilot.cereal import messaging
    from openpilot.common.swaglog import cloudlog
    from openpilot.selfdrive.navigation.helpers import latest_gps_source, navigation_position
    from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, local_roads
    gps = 'gpsLocation', 'gpsLocationExternal'
    sm, archive, junctions, after = messaging.SubMaster(['carrotMan', *gps]), None, None, 0.
    try:
      while (now := time.monotonic()) - self.asked < self.UNASKED:
        try:
          sm.update(0)
          at = navigation_position(sm)
          fixed, seen = (at.fix_time, at.time) if at is not None else (0., 0.)
          source = latest_gps_source(sm)
          if source and seen == fixed == sm.recv_time[source]:      # straight from the GPS: that is when it was read here, once a second
            fixed = seen = sm.logMonoTime[source] * 1e-9
          if at is not None and at.speed > self.SLOW and 0 <= now - fixed < 1 and now >= after:
            if junctions is None:
              archive = local_roads(at.latitude, at.longitude, self.path or KOREA_ROADS)
              if archive is None:
                after = now + self.AGAIN
              else:
                junctions = Junctions(archive)
            if junctions is not None:
              way, told = at.speed * (now - seen), junctions.ahead(at.latitude, at.longitude, at.bearing)
              if told is not None:
                self.latest = {'t': now, 'at': [[round(s - way, 1), arms[:6], on] for s, arms, on in told[:12]]}
        except Exception:
          cloudlog.exception('junctions')
          junctions, after = None, now + self.AGAIN
          if archive is not None:
            archive.source.close()
            archive = None
        time.sleep(self.EVERY)
    finally:
      if archive is not None:
        archive.source.close()
