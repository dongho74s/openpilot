#!/usr/bin/env python3
"""Makes the Trailblazer RS as a light 3D model (HLV mode, in the web and on the external monitor) and as seen from above (pretty mode while
reversing), from a large one of it: a GLB made by a friend of the owner with Tripo, who lets us use it. The GLB is not in here.

  PYTHONPATH=<folder> python3 gen_ego_trailblazer.py Trailblazer-RS.glb
(needs numpy, scipy, Pillow, clang++ and in <folder> ego_kit.py, ego_shape.py and gen_ego_fewer.cc of leehyuk1108/carrotpilot, WIP-FR,
openpilot/selfdrive/carrot/web/tools; about a minute)

The large model has 98,000 triangles in one piece and one picture. Its surface stays, with as few triangles as do; its colours go onto a new
picture with the light and the shade on them; its wheels are replaced by ones that turn, with its own rims on them; what is red, clear
or amber where its lamps are is what lights up. As the Elantra's its turn signals are amber and lamps of their own.
"""
import io
import json
import struct
import sys
from pathlib import Path

import ego_shape
import numpy as np
from ego_kit import TREAD_PX, WHEEL_PX, around, soft, stamp, tread_picture, wheel_parts, wheels_in, white, write
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

OUT = Path(__file__).resolve().parent.parent / 'assets/pretty'
SIZE, GLOW = 2048, 1024
HUBS, HUB_Z, RADIUS, RIM, WHEEL_Y, TYRE = (1.320, -1.334), .350, .350, .236, .886, .225
OFF = .0016                                       # how far the fewer triangles may be from the many, m
RED, AMBER, COLD = np.array([1., .10, .08]), np.array([1., .36, .0]), np.array([.92, .97, 1.])
ABOVE_PX = 130                                    # of the picture from above, to a metre


def read(path):
  """Corners (x ahead, y left, z up), their normals and places in the picture, triangles, which of them are the black roof, the picture."""
  raw = Path(path).read_bytes()
  size = struct.unpack('<I', raw[12:16])[0]
  head, start = json.loads(raw[20:20 + size]), 28 + size

  def values(i):
    a = head['accessors'][i]
    kind, n = {5126: '<f4', 5125: '<u4', 5123: '<u2'}[a['componentType']], {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3}[a['type']]
    return np.frombuffer(raw, kind, a['count'] * n, start + head['bufferViews'][a['bufferView']].get('byteOffset', 0) + a.get('byteOffset', 0)).reshape(-1, n)
  parts = head['meshes'][0]['primitives']
  v, n, uv = (values(parts[0]['attributes'][name]).astype(float) for name in ('POSITION', 'NORMAL', 'TEXCOORD_0'))
  f = [values(p['indices']).reshape(-1, 3).astype(int) for p in parts]
  view = head['bufferViews'][head['images'][0]['bufferView']]
  picture = Image.open(io.BytesIO(raw[start + view.get('byteOffset', 0):][:view['byteLength']])).convert('RGB')
  turn = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)
  return v @ turn.T, n @ turn.T, uv, np.concatenate(f), np.repeat([False, True], [len(a) for a in f]), np.asarray(picture).astype(float) / 255.


def spread(v, f, step, seed=1):
  """Places all over the triangles, about `step` apart: which triangle, and the shares of its corners."""
  area = np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1) / 2
  rng = np.random.default_rng(seed)
  which = np.repeat(np.arange(len(f)), np.floor(area / step**2 + rng.random(len(f))).astype(int))
  r, s = np.sqrt(rng.random(len(which))), rng.random(len(which))
  return which, np.stack([1 - r, r * (1 - s), r * s], 1)


def unit(a):
  return a / np.maximum(np.linalg.norm(a, axis=-1, keepdims=True), 1e-9)


class Large:
  def __init__(self, path):
    self.v, self.n, self.uv, self.f, self.roof, self.picture = read(path)
    self.which, share = spread(self.v, self.f, .0025)
    self.p = self.of(self.v, self.which, share)
    self.m = unit(self.of(self.n, self.which, share))
    self.near = cKDTree(self.p)
    self.few = np.random.default_rng(2).permutation(len(self.p))[:len(self.p) // 12]
    self.around = cKDTree(self.p[self.few])

  def of(self, values, which, share):
    return np.einsum('ij,ijk->ik', share, values[self.f[which]])

  def colour(self, which, share):
    """(red, green, blue) and whether it is the black roof."""
    h, w = self.picture.shape[:2]
    at = self.of(self.uv, which, share)
    c = np.stack([ndimage.map_coordinates(self.picture[..., i], [at[:, 1] * h - .5, at[:, 0] * w - .5], order=1, mode='nearest') for i in range(3)], -1)
    return c, self.roof[which]

  def at(self, p, n):
    """The same of what is next to places p that face n."""
    far, q = self.near.query(p, k=6, workers=-1)
    best = (far + .02 * (np.einsum('ijk,ik->ij', self.m[q], n) < .3)).argmin(1)
    which = self.which[q[np.arange(len(p)), best]]
    a, b, c = (self.v[self.f[which, k]] for k in range(3))
    whole = np.cross(b - a, c - a)
    size = np.maximum((whole * whole).sum(1), 1e-18)
    share = np.stack([(np.cross(c - b, p - b) * whole).sum(1), (np.cross(a - c, p - c) * whole).sum(1)], 1) / size[:, None]
    share = np.clip(np.column_stack([share, 1 - share.sum(1)]), 0, 1)
    return self.colour(which, share / share.sum(1, keepdims=True))

  def facing(self, p, n):
    """Which way its surface faces around there, without the small dents of the large model: white paint shows each of them."""
    out = np.zeros_like(n)
    for part in np.array_split(np.arange(len(p)), len(p) // 200000 + 1):
      far, q = self.around.query(p[part], k=56, workers=-1)
      m = self.m[self.few[q]]
      much = np.exp(-(far / .030)**2) * soft(np.einsum('ijk,ik->ij', m, n[part]), .55, .85) + 1e-9
      out[part] = np.einsum('ij,ijk->ik', much, m)
    return unit(out + 1e-6 * n)

  def sky(self, p, n, ways=72, px=.007):
    """How much is free of what places facing n could see, 0..1."""
    i = np.arange(ways) + .5
    z, turn = 1 - 2 * i / ways, np.pi * (1 + 5**.5) * i
    free, all_ = np.zeros(len(p)), np.zeros(len(p))
    for way in np.stack([np.cos(turn) * np.sqrt(1 - z * z), np.sin(turn) * np.sqrt(1 - z * z), z], 1):
      u = unit(np.cross(way, [0, 0, 1.] if abs(way[2]) < .9 else [1., 0, 0]))
      w = np.cross(way, u)
      x, y = (((self.p @ a) + 3.) / px for a in (u, w))
      side = int(6 / px)
      depth = np.full(side * side, -9.)
      np.maximum.at(depth, y.astype(int) * side + x.astype(int), self.p @ way)
      depth = ndimage.grey_closing(depth.reshape(side, side), 3)
      from_ = p + n * .012
      seen = depth[((from_ @ w + 3.) / px).astype(int), ((from_ @ u + 3.) / px).astype(int)] < from_ @ way + .012
      much = np.maximum(n @ way, 0.)
      free, all_ = free + much * seen, all_ + much
    return free / all_


def emblem(c, p):
  """The large model has only a smudge where the emblem on its tailgate is: a black bow tie instead."""
  x, y, z = p.T
  there = (x < -1.9) & (np.abs(y) < .29) & (z > .915) & (z < .985)
  c = np.where(there[:, None], .93, c)
  w, h = .190, .062
  shape = [(-.42, -.22), (-.17, -.22), (-.15, -.5), (.17, -.5), (.15, -.22), (.5, -.22), (.42, .22), (.17, .22), (.15, .5), (-.17, .5), (-.15, .22), (-.5, .22)]
  far = ego_shape.inside_of([(a * w, .950 - b * h) for a, b in shape], np.stack([-y[there], z[there]], 1))
  c[there] += (np.array([.05, .052, .058]) - c[there]) * (1. - soft(far, -.0015, .0015))[:, None]
  return c


def paint(c, roof, p, n, sky):
  """What the skin has there, and how it shines."""
  c = emblem(c, p)
  level, tint = c.mean(1), c.max(1) - c.min(1)
  bright = soft(level, .42, .62) * (1. - soft(tint, .16, .30))
  roof = roof | (p[:, 2] > 1.335) & (bright > .1) | (p[:, 2] > 1.335) & (n[:, 2] > .6) & (p[:, 0] > -1.6) & (p[:, 0] < .42)
  out = np.maximum(c, (.085, .088, .10)) * (.80 + .30 * soft(n[:, 2:], -.2, .8)) * (.55 + .45 * sky[:, None])
  # its picture has a little shade of its own in it: on white paint only the lines of it are kept
  body = white(n, sky) * np.clip(level / .93, .55, 1.)[:, None] ** .6
  out += (body - out) * bright[:, None]
  top = np.array([.118, .124, .145]) * (.62 + .75 * soft(n[:, 2:], .2, 1.)) * (.6 + .4 * sky[:, None])
  out = np.where(roof[:, None], top, out)
  return np.clip(out, 0, 1), np.where(roof, .30, np.where(bright > .5, .42, .14))


def lamps(c, p):
  """What each lamp adds there: {name: (red, green, blue)}. Of the headlamps red is the running lights, green the low beam, blue the high one (ego_kit)."""
  x, y, z = p.T
  level, red = c.mean(1), c[:, 0] - c[:, 1:].max(1)
  tail = (x < -1.55) & (z > .85) & (z < 1.10) & (np.abs(y) > .33)
  lens = soft(red, .06, .16) * tail
  # the clear part is below the red one, as white as the paint around it: within the outline of the lamp
  clear = tail * (x < -1.86) * (1 - soft(red, .04, .12)) * soft(z, .885, .893) * (1. - soft(z, .955, .965))
  clear = clear * soft(np.abs(y), .46, .50) * (1 - soft(np.abs(y), .80, .82))
  detail = .55 + .45 * soft(c[:, 0], .2, .8)
  side = soft(np.abs(y), 0, .01)
  low = soft(red, .05, .12) * ((x < -1.8) & (z > .40) & (z < .70) & (np.abs(y) > .6))
  stop = soft(red, .03, .09) * ((x < -1.2) & (z > 1.30) & (np.abs(y) < .24))
  amber = soft(c[:, 0] - c[:, 2], .25, .4) * soft(c[:, 1] - c[:, 2], .08, .2) * ((x > 1.3) & (z > .45) & (z < .85))
  strip = soft(level, .35, .7) * ((x > 1.35) & (z > .74) & (z < .87) & (np.abs(y) > .28))
  pod = soft(level, .25, .6) * ((x > 1.5) & (z > .50) & (z < .69) & (np.abs(y) > .60) & (np.abs(y) < .84))

  def put(much, colour):
    return (much * detail)[:, None] * colour
  out = {'brake': put(stop, RED * (1., 2.6, 2.4)), 'tail': put(np.maximum(lens, .25 * low), RED), 'reverse': put(clear, COLD),
         'head': np.stack([.95 * strip, pod, .6 * pod], 1)}
  for name, here in (('left', y > 0), ('right', y < 0)):
    out[name] = put(lens * here * side, RED * (1., 2., 1.8))
    out['turn' + name.title()] = put(np.maximum(np.maximum(lens, clear) * here, amber * here), AMBER)
  return out


def wheel_face(car, mine):
  """Its front left wheel from the left, WHEEL_PX wide."""
  f = car.f[mine]
  which, share = spread(car.v, f, .0006)
  which = np.flatnonzero(mine)[which]
  p, n = car.of(car.v, which, share), unit(car.of(car.n, which, share))
  out = n[:, 1] > .05
  which, share, p, n = which[out], share[out], p[out], n[out]
  c, _ = car.colour(which, share)
  x, y = (np.floor((a / RADIUS + 1) / 2 * WHEEL_PX).astype(int) for a in (HUBS[0] - p[:, 0], HUB_Z - p[:, 2]))
  ok = (x >= 0) & (y >= 0) & (x < WHEEL_PX) & (y < WHEEL_PX)
  place, depth = (y * WHEEL_PX + x)[ok], p[ok, 1]
  top = np.full(WHEEL_PX**2, -9.)
  np.maximum.at(top, place, depth)
  face = depth > top[place] - .006
  c = np.maximum(c[ok], .075) * (.62 + .38 * n[ok, 1:2]) * np.clip(1 - (WHEEL_Y - depth - .03) / .16, .35, 1)[:, None]
  many = np.bincount(place[face], minlength=WHEEL_PX**2)
  sheet = np.stack([np.bincount(place[face], c[face, i], WHEEL_PX**2) for i in range(3)], -1) / np.maximum(many, 1)[:, None]
  _, near = ndimage.distance_transform_edt((many == 0).reshape(WHEEL_PX, WHEEL_PX), return_indices=True)
  sheet = sheet.reshape(WHEEL_PX, WHEEL_PX, 3)[near[0], near[1]]
  k = (np.arange(WHEEL_PX) + .5) / WHEEL_PX * 2 - 1
  sheet[np.hypot(*np.meshgrid(k, k)) > .99] = .10
  return sheet


def lamp_parts(car, v, n, f, number, spots_of):
  """The lamps' light on the triangles where it is, each lamp's with their own place in the glow picture."""
  steps = np.array([(a, b, 12 - a - b) for a in range(13) for b in range(13 - a)]) / 12
  corners, spots, tris = spots_of
  p = np.einsum('kc,tcd->ktd', steps, v[f]).reshape(-1, 3)
  facing = unit(np.einsum('kc,tcd->ktd', steps, n[f])).reshape(-1, 3)
  near = np.abs(p[:, 0]) > 1.15
  level = {name: np.zeros(len(p)) for name in LAMPS}
  for name, c in lamps(car.at(p[near], facing[near])[0], p[near]).items():
    level[name][near] = c.max(1)
  boxes = []
  for name in LAMPS:
    lit = level[name].reshape(len(steps), -1).max(0) > .04
    boxes += [(name, np.flatnonzero(lit & (number == i))) for i in np.unique(number[lit])]
  low = [np.floor(spots[tris[mine]].min((0, 1))).astype(int) for _, mine in boxes]
  high = [np.ceil(spots[tris[mine]].max((0, 1))).astype(int) for _, mine in boxes]
  k, pad = 1.6, 5
  while (at := ego_shape.placed(np.array([np.ceil((b - a) * k).astype(int) + 2 * pad + 1 for a, b in zip(low, high, strict=True)]), GLOW)) is None:
    k *= .95
  picture, known, parts = np.zeros((GLOW, GLOW, 3)), np.zeros((GLOW, GLOW), bool), {}
  for (name, mine), l, spot in zip(boxes, low, at, strict=True):
    used, index = np.unique(tris[mine], return_inverse=True)
    index, place = index.reshape(-1, 3), (spots[used] - l) * k + spot + pad + .5
    y, x, q, i = ego_shape.texels(v, place, index, corners[used], GLOW)
    c = lamps(car.at(q, unit(n[f[mine[i]]].mean(1)))[0], q)[name]
    picture[y, x], known[y, x] = c, True
    part = parts.setdefault(name, {'v': [], 'f': [], 'uv': []})
    part['f'] += (index + len(part['v'])).tolist()
    part['v'] += corners[used].tolist()
    part['uv'] += (place / GLOW).tolist()
  soft_ = np.stack([ndimage.gaussian_filter(picture[..., i], 1.) for i in range(3)], -1)
  picture = np.where(known[..., None], np.maximum(.75 * picture, soft_), 0.)
  around(picture, known, 4)
  print(f'glow {k:.2f} of the skin')
  out = []
  for name in (name for name in LAMPS if name in parts):
    at = np.array(parts[name]['v'])
    out.append({'name': name, 'lamp': name, 'v': v[at], 'n': n[at], 'shine': np.zeros(len(at)), **{key: np.array(parts[name][key]) for key in ('uv', 'f')}})
  return out, picture


LAMPS = 'left', 'right', 'brake', 'tail', 'reverse', 'head', 'turnLeft', 'turnRight'


def from_above(car, path):
  """As it is seen from above, its nose up."""
  long_, wide = np.ptp(car.v[:, 0]), 2 * np.abs(car.v[:, 1]).max()
  w, h = round(wide * ABOVE_PX), round(long_ * ABOVE_PX)
  k = 3
  which, share = spread(car.v, car.f[:], .0011, 3)
  p, n = car.of(car.v, which, share), unit(car.of(car.n, which, share))
  x, y = ((wide / 2 - p[:, 1]) * ABOVE_PX * k).astype(int), ((long_ / 2 - p[:, 0]) * ABOVE_PX * k).astype(int)
  place = np.clip(y, 0, h * k - 1) * w * k + np.clip(x, 0, w * k - 1)
  top = np.full(w * h * k * k, -9.)
  np.maximum.at(top, place, p[:, 2])
  seen = (p[:, 2] > top[place] - .004) & (n[:, 2] > 0) & ((p[:, 2] < 1.60) | (np.abs(p[:, 1]) > .1))
  which, share, p, n, place = (a[seen] for a in (which, share, p, n, place))
  c, _ = paint(*car.colour(which, share), p, n, car.sky(p, n))
  many = np.bincount(place, minlength=len(top))
  sheet = np.stack([np.bincount(place, c[:, i], len(top)) for i in range(3)], -1) / np.maximum(many, 1)[:, None]
  there = ndimage.binary_closing(np.pad((many > 0).reshape(h * k, w * k), 9), iterations=6)[9:-9, 9:-9]
  there = ndimage.binary_fill_holes(there)
  _, near = ndimage.distance_transform_edt((many == 0).reshape(h * k, w * k), return_indices=True)
  sheet = np.dstack([sheet.reshape(h * k, w * k, 3)[near[0], near[1]] ** .92, there])
  Image.fromarray(np.uint8(np.clip(sheet, 0, 1) * 255)).convert('RGBa').resize((w, h), Image.Resampling.BOX).convert('RGBA').save(path, optimize=True)


def main(path):
  car = Large(path)
  corners = car.v[car.f]
  wheel = np.zeros(len(car.f), bool)
  for hub in HUBS:
    wheel |= ((np.hypot(corners[..., 0] - hub, corners[..., 2] - HUB_Z) < RADIUS + .012) & (np.abs(corners[..., 1]) > .60)).all(1)
  # its corners are double where its picture is cut
  _, first, same = np.unique(np.round(car.v, 5), axis=0, return_index=True, return_inverse=True)
  f = same.ravel()[car.f[~wheel]]
  f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
  many = len(f)
  v, f = ego_shape.fewer(*ego_shape.tidy(car.v[first], f), OFF)
  _, near = cKDTree(car.v).query(v)
  across = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
  n = np.zeros_like(v)
  for k in range(3):
    np.add.at(n, f[:, k], across)
  told = car.n[near]
  n = unit(np.where((np.einsum('ij,ij->i', told, unit(n)) > .2)[:, None], told, n))
  n = car.facing(v, n)
  print(f'{many} -> {len(f)} triangles')
  middle, facing = v[f].mean(1), unit(across)
  house = np.min([np.hypot(middle[:, 0] - x, middle[:, 2] - HUB_Z) for x in HUBS], 0)
  bare = (house < RADIUS + .10) & (np.abs(middle[:, 1]) < .78) | (facing[:, 2] < -.7) & (middle[:, 2] < .40)
  shown = f[~bare]
  face, tread = wheel_face(car, wheel & (corners[:, 0, 1] > 0) & (corners[:, 0, 0] > 0)), tread_picture(WHEEL_PX, TREAD_PX)
  w, tall = WHEEL_PX + 8, WHEEL_PX + 6 + TREAD_PX + 8
  finer = np.array([1.0, 1.55, .9, .9, .95, .5])
  spots_of = ego_shape.atlas(v, shown, n, SIZE, finer, (w + w // 2 + 4, tall))
  (corner, spots, tris), (bx, by) = spots_of[:3], spots_of[3]
  y, x, p, i = ego_shape.texels(v, spots, tris, corner, SIZE)
  a, b, c = (v[corner[tris[i, k]]] for k in range(3))
  whole = np.cross(b - a, c - a)
  share = np.stack([(np.cross(c - b, p - b) * whole).sum(1), (np.cross(a - c, p - c) * whole).sum(1)], 1) / np.maximum((whole * whole).sum(1), 1e-18)[:, None]
  share = np.clip(np.nan_to_num(np.column_stack([share, 1 - share.sum(1)]), nan=.33), 0, 1)      # beside a narrow triangle it is far off
  share /= share.sum(1, keepdims=True)
  p = np.einsum('ij,ijk->ik', share, v[corner[tris[i]]])
  facing = unit(np.einsum('ij,ijk->ik', share, n[corner[tris[i]]]))
  facing = car.facing(p, facing)
  sky = car.sky(p, facing)
  sheet, there = np.zeros((SIZE, SIZE)), np.zeros((SIZE, SIZE))
  sheet[y, x], there[y, x] = sky, 1.
  sky = (ndimage.gaussian_filter(sheet, 4.) / np.maximum(ndimage.gaussian_filter(there, 4.), 1e-6))[y, x]
  colour, shine = paint(*car.at(p, facing), p, facing, sky)
  skin, known, shining = np.zeros((SIZE, SIZE, 3)), np.zeros((SIZE, SIZE), bool), np.zeros((SIZE, SIZE))
  skin[y, x], known[y, x], shining[y, x] = colour, True, shine
  places, quick = wheels_in(skin, known, (bx, by), face, tread)
  around(skin, known, 6)
  black = np.array([bx + w + 6, by + tall // 2 + 12])
  skin[black[1] - 4:black[1] + 5, black[0] - 4:black[0] + 5] = .035
  _, number, _ = ego_shape.pieces(v, shown, n)
  lit, glow = lamp_parts(car, v, n, shown, number, (corner, spots, tris))
  picture, lamp = OUT / 'ego_trailblazer_skin.jpg', OUT / 'ego_trailblazer_glow.png'
  Image.fromarray(np.uint8(np.round(np.clip(skin, 0, 1) * 255))).save(picture, quality=90, subsampling=0, optimize=True)
  Image.fromarray(np.uint8(np.round(np.clip(glow, 0, 1) * 255))).save(lamp, optimize=True)
  at = np.clip(spots.astype(int), 0, SIZE - 1)
  rest, index = np.unique(f[bare], return_inverse=True)
  parts = [{'name': 'body', 'v': np.concatenate([v[corner], v[rest]]), 'n': np.concatenate([n[corner], n[rest]]),
            'uv': np.concatenate([spots, np.tile(black + .5, (len(rest), 1))]) / SIZE,
            'shine': np.concatenate([shining[at[:, 1], at[:, 0]], np.zeros(len(rest))]),
            'f': np.concatenate([tris, index.reshape(-1, 3) + len(corner)])}, *lit]
  parts += wheel_parts(HUBS, WHEEL_Y, HUB_Z, RADIUS, RIM, TYRE, places)
  sizes = {'length': round(float(np.ptp(car.v[:, 0])), 3), 'width': 1.86, 'height': 1.56}
  listed = write(OUT / 'ego_trailblazer_mesh.bin', {**sizes, 'skin': picture.name, 'glow': lamp.name, 'quick': quick, 'stamp': stamp(picture, lamp)}, parts)
  from_above(car, OUT / 'reverse_car.png')
  print(sizes, {q['name']: (q['vertices'], q['triangles']) for q in listed}, *((q.name, q.stat().st_size) for q in sorted(OUT.glob('ego_trailblazer_*'))))


if __name__ == '__main__':
  main(sys.argv[1])
