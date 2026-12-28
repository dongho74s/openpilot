"""Where the cars, motorcycles and people stand that a small network has found in a picture of the road camera (tools/jetlink/hud_cars.py):
boxes in the picture become places on the road. Drawing only.

One camera sees no distance. What tells it is where the box ends at its foot (the camera's height is known, but a nod of the car by a
third of a degree is worth 25 % at 60 m) and how large it is (a car is about 1.9 m wide). Each is taken as far as it can be trusted.
Against the front radar of a Traverse, 12 minutes: 4 % off up to 20 m, 6 % up to 40 m, 11 % beyond.
"""
import math

import numpy as np

# length, width, height; how much the size of one differs from it (as a part of it)
SIZES = {'car': (4.6, 2., 1.6, .07), 'truck': (7., 2.35, 2.9, .16), 'moto': (2., .85, 1.7, .10), 'ped': (.5, .65, 1.75, .10)}
KINDS = tuple(SIZES)
VEHICLES = 'car', 'truck'
NOD = .004           # rad that the camera may look higher or lower than it is told
EDGE = 4.            # px from the picture's edge: a box that ends there is cut off
NEAR, FAR, ASIDE = 1.5, 120., 25.  # m
NEW, OLD = .45, .25  # how sure the network must be of one that is new, or was there before
TELLS, PERSON = 2, 3  # looks in which one was found before it is told; a person: the network takes posts for some at times
POST = 42.           # how badly one may fit who is as tall as a person: real ones 3 to 35, bollards and the ends of guard rails 47 to 135
GONE = .7            # s not found until it is forgotten
APART = .25          # of the distance, within that two boxes in one direction may be the same one
COMMON = .2          # of two boxes one after the other: the same one, however fast he crosses


def corners(size):
  """of a box on the road, its near end at 0: 8 x 3, x ahead, y left, z up"""
  length, width, height = size
  return np.array([(a * length, b * width, c * height) for a in (0, 1) for b in (-.5, .5) for c in (0, 1)])


class Camera:
  """view_from_road: 3 x 4 (get_view_frame_from_road_frame); the road's frame here: x ahead, y left, z up from the road under the camera"""
  def __init__(self, view_from_road, focal, width, height):
    self.turn, self.shift, self.focal, self.width, self.height = view_from_road[:, :3], view_from_road[:, 3], focal, width, height

  def see(self, points):
    seen = points @ self.turn.T + self.shift
    return seen[..., :2] / np.maximum(seen[..., 2:], .3) * self.focal + (self.width / 2, self.height / 2)

  def foot(self, u, v):
    """where the ray through this pixel meets the road, (x, y), far ahead when it does not"""
    ray = np.stack([(u - self.width / 2) / self.focal, (v - self.height / 2) / self.focal, np.ones_like(u)], -1) @ self.turn
    up = -float(self.turn.T[2] @ self.shift)
    x = np.where(ray[:, 2] < -1e-3, up / np.minimum(ray[:, 2], -1e-3) * -ray[:, 0], FAR)
    x = np.clip(x, NEAR, FAR)
    return x, x * ray[:, 1] / np.maximum(ray[:, 0], .1)


def fit(camera, boxes, sizes, spread, headings):
  """boxes: n x 4 in pixels; sizes: n x 3; spread: n; headings: n, to the left. Returns x, y of the near end's middle, how well it fits
  (the less the better) and how sure x is (as a part of it)."""
  n = len(boxes)
  shape = np.stack([corners(size) for size in sizes])
  turn = np.stack([np.stack([np.cos(headings), -np.sin(headings)], -1), np.stack([np.sin(headings), np.cos(headings)], -1)], 1)
  shape[..., :2] = np.einsum('nij,nkj->nki', turn, shape[..., :2])
  wide, high = boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]
  known = np.stack([boxes[:, 0] > EDGE, boxes[:, 1] > EDGE, boxes[:, 2] < camera.width - EDGE, boxes[:, 3] < camera.height - EDGE], 1)
  sure = known / np.stack([1.5 + .03 * wide, 1.5 + .04 * high, 1.5 + .03 * wide, 1.5 + .03 * high], 1)

  def off(p):
    size = np.exp(p[:, 2, None, None])
    at = np.stack([np.exp(p[:, 0]), p[:, 1], np.zeros(n)], -1)
    seen = camera.see(shape * size + at[:, None])
    low, top = seen.min(1), seen.max(1)
    nod = camera.focal * p[:, 3]
    told = np.stack([low[:, 0], low[:, 1] + nod, top[:, 0], top[:, 1] + nod], 1)
    return np.concatenate([(told - boxes) * sure, (p[:, 2] / spread)[:, None], (p[:, 3] / NOD)[:, None]], 1)

  x, y = camera.foot((boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3])
  p = np.stack([np.log(x), y, np.zeros(n), np.zeros(n)], 1)
  steps = np.array([.01, .02, .005, .0003])
  for _ in range(7):
    here = off(p)
    slope = np.stack([(off(p + steps * (np.arange(4) == i)) - here) / steps[i] for i in range(4)], -1)
    square = np.einsum('nki,nkj->nij', slope, slope) + 1e-6 * np.eye(4)
    step = -np.linalg.solve(square, np.einsum('nki,nk->ni', slope, here)[..., None])[..., 0]
    p = p + np.clip(step, (-.4, -4., -.2, -.01), (.4, 4., .2, .01))
    p[:, 0] = np.clip(p[:, 0], math.log(NEAR), math.log(2 * FAR))
  return np.exp(p[:, 0]), p[:, 1], (off(p) ** 2).sum(1), np.sqrt(np.linalg.inv(square)[:, 0, 0])


class Axis:
  """how sure it is of a place and a speed along one axis"""
  def __init__(self, place, speed):
    self.a, self.b, self.c = place ** 2, 0., speed ** 2

  def wait(self, dt, push):
    self.a += dt * (2 * self.b + dt * self.c) + push * dt ** 3 / 3
    self.b += dt * self.c + push * dt * dt / 2
    self.c += push * dt

  def take(self, noise):
    """what of a difference goes into the place and into the speed"""
    s = self.a + noise ** 2
    k, m = self.a / s, self.b / s
    self.c -= m * self.b
    self.b *= 1 - k
    self.a *= 1 - k
    return k, m


class One:
  def __init__(self, number, t, x, y, speed):
    self.id, self.t, self.seen, self.hits = number, t, t, 0
    self.x, self.y, self.vx, self.vy = x, y, speed, 0.  # on the ground
    self.along, self.across = Axis(.15 * abs(x) + 1, 9.), Axis(.6, 2.)
    self.votes = dict.fromkeys(KINDS, 0.)
    self.kind, self.box = 'car', None


def _common(a, b, shift):
  """how much two boxes have in common, of all that they cover; shift: px to the right by which b is seen now, as our car has turned"""
  if b is None:
    return 0.
  wide, high = min(a[2], b[2] + shift) - max(a[0], b[0] + shift), min(a[3], b[3]) - max(a[1], b[1])
  both = max(0., wide) * max(0., high)
  return both / max(1., (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - both)


class Cars:
  """One picture after the other: who is there, by an own number each."""
  def __init__(self):
    self.all, self.count = [], 0
    self.t, self.pose = None, (0., 0., 0.)  # where our car is on the ground, and which way it looks (to the left)

  def _move(self, t, speed, turn):
    dt = 0. if self.t is None else t - self.t
    if not 0 <= dt < 1:
      self.all, dt = [], 0.
    x, y, way = self.pose
    middle = way + turn * dt / 2
    self.t, self.pose = t, (x + speed * dt * math.cos(middle), y + speed * dt * math.sin(middle), way + turn * dt)

  def _ground(self, x, y):
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    return x * c - y * s, x * s + y * c

  def _sight(self, x, y):
    c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
    return x * c + y * s, y * c - x * s

  def see(self, t, found, camera, speed, turn, way=None):
    """found: [(kind, how sure, left, top, right, bottom)] in the camera's pixels; speed, turn: ours, m/s and rad/s to the left; way: 2 x n,
    where the road goes. Returns [{id, kind, x, y (right), speed, across}], the near ends of those that were found now, and how fast they go
    along our way and across it to the right."""
    late = 0. if self.t is None else t - self.t
    self._move(t, speed, turn)
    found = [one for one in found if one[1] >= OLD and one[0] in SIZES and one[4] - one[2] > 3 and one[5] - one[3] > 3]
    looks = self._places(found, camera, way) if found else []
    real = [i for i, look in enumerate(looks) if 'ped' not in look or look['ped'][2] < POST]
    found, looks = [found[i] for i in real], [looks[i] for i in real]
    pairs = []
    for i, look in enumerate(looks):
      for one in self.all:
        if (one.kind in VEHICLES) != ('car' in look) or 'car' not in look and one.kind not in look:
          continue
        x, y = look[one.kind][:2]
        dt = t - one.t
        ex, ey = self._sight(one.x + one.vx * dt - self.pose[0], one.y + one.vy * dt - self.pose[1])
        aside = abs(y - ey * x / max(ex, 1.)) / (1. + .02 * x + abs(one.vy) * dt)
        far = abs(math.log(max(x, 1.) / max(ex, 1.))) / (APART + (3. + math.sqrt(one.along.c) * dt) / x)
        common = _common(found[i][2:6], one.box, camera.focal * turn * dt) if dt < 2.5 * late and far < 2 else 0.
        if aside < 1 and far < 1 or common > COMMON:
          pairs.append((min(aside + far, 2.) - 2 * common, i, one))
    met, taken = {}, set()
    for _cost, i, one in sorted(pairs, key=lambda pair: pair[0]):
      if i not in met and one.id not in taken:
        met[i] = one
        taken.add(one.id)
    out = []
    for i, look in enumerate(looks):
      one = met.get(i)
      if one is None:
        if found[i][1] < NEW:
          continue
        self.count += 1
        x, y, _cost, _sure, side = min(look.values(), key=lambda place: place[2])
        gx, gy = self._ground(x, y)
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        one = One(self.count, t, self.pose[0] + gx, self.pose[1] + gy, 0.)
        one.vx, one.vy = (0., 0.) if 'ped' in look or side else (speed * .5 * c, speed * .5 * s)
        if side:  # he may drive as fast across our way as others along it
          one.across = Axis(.6, 8.)
        self.all.append(one)
      kind = found[i][0]
      for name in one.votes:
        one.votes[name] *= .9
      for name, (_x, _y, cost, *_more) in look.items():
        one.votes[name] += found[i][1] * (name == kind) + .5 * math.exp(-.25 * min(40., cost - min(place[2] for place in look.values())))
      best = max(look, key=one.votes.get)
      if one.kind not in look or one.votes[best] > 1.2 * one.votes[one.kind]:
        one.kind = best
      x, y, _cost, sure, _side = look[one.kind]
      self._learn(one, t, x, y, sure)
      one.box = found[i][2:6]
      if one.hits >= (PERSON if one.kind == 'ped' else TELLS) and NEAR < x < FAR and abs(y) < ASIDE and sure < .4:
        ahead, left = self._sight(one.vx, one.vy)
        out.append(dict(id=one.id, kind=one.kind, x=float(x), y=float(-y), speed=float(ahead), across=float(-left)))
    self.all = [one for one in self.all if t - one.seen < (GONE if one.hits >= TELLS else .3)]
    return out

  def _places(self, found, camera, way):
    """for each one: {kind: (x, y, how well it fits, how sure, whether it is seen from the side)}, a vehicle as a car and as a truck, seen from
    behind or from the side"""
    rows = []
    boxes = np.array([one[2:6] for one in found], float)
    x, _y = camera.foot((boxes[:, 0] + boxes[:, 2]) / 2, boxes[:, 3])
    if way is not None and way.shape[1] > 9:
      line = way[:, :1 + int(np.argmax(np.maximum.accumulate(way[0])))]
      ahead = np.clip(x + 2, 1., max(2., line[0, -1] - 1))
      headings = np.arctan2(np.interp(ahead + 1, *line) - np.interp(ahead - 1, *line), 2.)
    else:
      headings = np.zeros(len(found))
    for i, (kind, *_rest) in enumerate(found):
      for name in VEHICLES if kind in VEHICLES else (kind,):
        length, width, height, spread = SIZES[name]
        rows.append((i, name, (length, width, height), spread, headings[i]))
        if kind != 'ped':
          rows.append((i, name, (width, length, height), spread, headings[i]))  # across the road
    index = np.array([row[0] for row in rows])
    x, y, cost, sure = fit(camera, boxes[index], [row[2] for row in rows], np.array([row[3] for row in rows]), np.array([row[4] for row in rows]))
    out = [{} for _ in found]
    for k, (i, name, size, *_rest) in enumerate(rows):
      worse = 6. if size[1] > size[0] else 0.  # most drive along the road
      if name not in out[i] or cost[k] + worse < out[i][name][2]:
        out[i][name] = float(x[k]), float(y[k]), float(cost[k]) + worse, float(sure[k]), worse > 0
    return out

  def _learn(self, one, t, x, y, sure):
    dt = t - one.t
    push = (4., 2.) if one.kind == 'ped' else (12., 4.)
    one.along.wait(dt, push[0])
    one.across.wait(dt, push[1])
    one.x, one.y, one.t, one.seen, one.hits = one.x + one.vx * dt, one.y + one.vy * dt, t, t, one.hits + 1
    ex, ey = self._sight(one.x - self.pose[0], one.y - self.pose[1])
    dx, dy = x - ex, y - ey
    k, m = one.along.take(.3 + max(.03, min(.2, .6 * sure)) * x)
    p, q = one.across.take(.2 + .008 * x)
    (gx, gy), (gu, gv) = self._ground(k * dx, p * dy), self._ground(m * dx, q * dy)
    one.x, one.y, one.vx, one.vy = one.x + gx, one.y + gy, one.vx + gu, one.vy + gv
