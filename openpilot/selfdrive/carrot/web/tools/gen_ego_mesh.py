#!/usr/bin/env python3
"""The user's 2023 Traverse Redline as a light 3D model for the FFSD views: assets/pretty/ego_traverse_mesh.bin, from the
detailed model that was made for it (Traverse-Redline-2023.glb, 516,000 triangles, not in the repository).

  python3 openpilot/selfdrive/carrot/web/tools/gen_ego_mesh.py <Traverse-Redline-2023.glb>
(needs numpy and clang++; about ten seconds)

Letters, bolts, sensors and what is behind the wheels are left out, then gen_ego_mesh.cc drops every triangle that nobody can
see from outside, merges what is left within 4 mm and works out how much sky each corner sees. The file: 'HLM1', the length of
the header (uint32), the header (JSON: unit, length, width, height, parts) and the data that the header points into. A part
has one colour (sRGB), a gloss, perhaps a lamp ('left', 'right', 'brake', 'head'), and pos (int16 x4, times unit), nrm (int8 x4
/ 127), light (uint8 / 255: the sky) and idx (uint16 x3 per triangle). x ahead, y left, z up, metres, from the ground
under the middle of the car.
"""
import json
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / 'assets/pretty/ego_traverse_mesh.bin'
TOLERANCE_MM, CREASE, UNIT = 4., np.cos(np.radians(38)), .0001
PEARL, OPTIC, SMOKED = 'G1W • Abalone White Pearl', 'Optic • lightguide', 'Windshield • smoked'
LENS, RUBY = 'Tail lens • reflector', 'Tail lens • dark ruby'
SMALL = re.compile(r'lettering|letter|badge|Lug recess|Six lug|Hub bowtie|Sidewall grip|tread blocks|Park sensor|Keyless|Plate fixing|AWD|'
                   r'Fuel filler lid$|medallion|Surround camera|Front camera|Reverse camera|Disc ring|brake disc|Brake caliper|'
                   r'Axle boss|Heated rear glass|Projector element', re.I)
FINE = re.compile(r'gasket|gap|seam|shut line|seal|joint|inner edge|glint|highlight|fin$|rib|Spoke bevel|Sidewalls|Rim protector|lip|reflection', re.I)
# Thin things that lie on each other keep their shape, or one would show through the other.
THIN = re.compile(r'SkyScape|rain channel|roof rail|Windshield ceramic|laminated glass|solar glass|privacy glass|glazing$|window surround|'
                  r'quarter window|pillar|Hood . roof|cant rail|Lower lamp|garnish|crystal|contour lens|swept tip|Twin LED|LED sweep|high stop', re.I)
LIFT = {'SkyScape • panoramic panel': .006, 'Front laminated glass': .003, 'Liftgate solar glass': .003}


def matrix(node):
  if 'matrix' in node:
    return np.array(node['matrix']).reshape(4, 4).T
  x, y, z, w = node.get('rotation', [0, 0, 0, 1])
  turn = np.array([[1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)], [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
                   [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)]])
  out = np.eye(4)
  out[:3, :3], out[:3, 3] = turn * np.array(node.get('scale', [1, 1, 1])), node.get('translation', [0, 0, 0])
  return out


def normals(v, f):
  return np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])


def read_glb(path):
  """Every object as (name, name of its parents too, material, corners, triangles), and the colour of each material."""
  raw = Path(path).read_bytes()
  size = int(np.frombuffer(raw, '<u4', 1, 12)[0])
  scene, data = json.loads(raw[20:20 + size]), raw[20 + size + 8:]
  kinds, widths = {5126: '<f4', 5125: '<u4', 5123: '<u2', 5121: 'u1'}, {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4}

  def values(index):
    a = scene['accessors'][index]
    view, width = scene['bufferViews'][a['bufferView']], widths[a['type']]
    return np.frombuffer(data, kinds[a['componentType']], a['count'] * width, view.get('byteOffset', 0) + a.get('byteOffset', 0)).reshape(-1, width)

  found = []

  def walk(index, parent, names):
    node = scene['nodes'][index]
    m, names = parent @ matrix(node), [*names, node.get('name', '')]
    for part in scene['meshes'][node['mesh']]['primitives'] if 'mesh' in node else ():
      v = (m[:3, :3] @ values(part['attributes']['POSITION']).T).T + m[:3, 3]
      f = values(part['indices']).reshape(-1, 3).astype(np.int32)
      if np.linalg.det(m[:3, :3]) < 0:
        f = f[:, ::-1]
      if names[-1].startswith('Gloss black roof rail') and np.einsum('ij,ij->', v[f[:, 0]] - v.mean(0), normals(v, f)) < 0:
        f = f[:, ::-1]    # one of the two is inside out in the model
      found.append((re.sub(r'\.\d+$', '', names[-1]), ' > '.join(names[-3:]), scene['materials'][part['material']]['name'],
                    np.stack([-v[:, 0], v[:, 2], v[:, 1]], 1), f))
    for child in node.get('children', ()):
      walk(child, m, names)
  for root in scene['scenes'][0]['nodes']:
    walk(root, np.eye(4), [])
  linear = {m['name']: np.array(m['pbrMetallicRoughness'].get('baseColorFactor', [1, 1, 1, 1])[:3]) for m in scene['materials']}
  return found, {k: [round(float(12.92*x if x <= .0031308 else 1.055*x**(1/2.4) - .055), 3) for x in c] for k, c in linear.items()}


def lifted(name, v, f):
  n = np.zeros_like(v)
  if by := LIFT.get(name, 0.):
    for k in range(3):
      np.add.at(n, f[:, k], normals(v, f))
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
  return v + by * n


def tolerance(name, path):
  if THIN.search(name):
    return .45
  if FINE.search(name):
    return 2.2
  return 1.6 if 'wheel' in path.lower() or 'spoke' in name.lower() or 'tyre' in name.lower() else 1.


def part_of(name, path, material, middle, colors):
  """(part, colour, gloss, lamp) of an object."""
  low, kind = (name + ' ' + path).lower(), material.split(' • ')[0]
  if middle[0] < 0 and (kind == 'Tail lens' or kind == 'Signature'):
    if 'high stop' in low:
      return 'stop', colors[material], .6, 'brake'
    return ('reflector', colors[LENS], .5, None) if middle[2] < .72 else ('tail', colors[LENS], .7, 'tail')
  if middle[0] > 1.6 and abs(middle[1]) < .98 and ('ice white' in material or 'lightguide' in material):
    return 'head', colors[OPTIC], .8, 'head'
  if 'Pearl' in material or 'Handle cup' in material:
    return 'body', colors[PEARL], .55, None
  for kinds, part, color, gloss in ((('Windshield', 'Solar glass', 'Optic'), 'glass', SMOKED, 1.), (('Sidewalls', 'Tread'), 'tyre', 'Tread • satin', .05),
                                    (('Torch red',), 'red', material, .4), (('Reflector',), 'amber', material, .4),
                                    (('Brightwork', 'Rotor'), 'chrome', material, .9), (('EPDM', 'Apertures'), 'seam', 'Apertures • deep black', .1),
                                    (('Black ice', 'Titanium'), 'dark_chrome', 'Black ice • dark chrome', .8)):
    if kind in kinds:
      return part, colors[color], gloss, None
  return 'black', colors['Onyx • gloss black'], .5, None


def light_model(objects):
  """(corners, triangles with their object, sky per corner of each triangle) of gen_ego_mesh.cc."""
  keep = [o for o in objects if not SMALL.search(o[0])]
  starts = np.cumsum([0] + [len(o[3]) for o in keep])
  corners = np.concatenate([lifted(o[0], o[3], o[4]) for o in keep]).astype('<f4')
  triangles = np.concatenate([np.column_stack([o[4] + s, np.full(len(o[4]), i)]) for i, (o, s) in enumerate(zip(keep, starts, strict=False))]).astype('<i4')
  with tempfile.TemporaryDirectory() as folder:
    tool, before, after = (Path(folder) / name for name in ('cut', 'before', 'after'))
    sdk = []
    if shutil.which('xcrun'):
      root = subprocess.check_output(['xcrun', '--show-sdk-path'], text=True).strip()
      sdk = ['-isysroot', root, '-I' + root + '/usr/include/c++/v1']
    subprocess.run(['clang++', '-std=c++17', '-O3', '-ffast-math', '-pthread', *sdk, str(HERE / 'gen_ego_mesh.cc'), '-o', str(tool)], check=True)
    before.write_bytes(np.array([len(corners), len(triangles), len(keep)], '<i4').tobytes() + corners.tobytes() + triangles.tobytes() +
                       np.array([tolerance(o[0], o[1]) for o in keep], '<f4').tobytes())
    subprocess.run([str(tool), str(before), str(after), str(TOLERANCE_MM)], check=True)
    raw = after.read_bytes()
  nv, nt = np.frombuffer(raw, '<i4', 2)
  v = np.frombuffer(raw, '<f4', nv * 3, 8).reshape(-1, 3).astype(float)
  t = np.frombuffer(raw, '<i4', nt * 4, 8 + nv * 12).reshape(-1, 4)
  return keep, v, t, np.frombuffer(raw, '<f4', nt * 3, 8 + nv * 12 + nt * 16).reshape(-1, 3).clip(0, 1)


def smooth(v, f, sky):
  """Corners with their normals: shared over round shapes, split at edges. (positions, normals, sky, indices)"""
  n = normals(v, f)
  area = np.linalg.norm(n, axis=1)
  f, sky, n = f[area > 1e-9], sky[area > 1e-9], n[area > 1e-9]
  unit, around = n / np.linalg.norm(n, axis=1)[:, None], {}
  for k, corners in enumerate(f):
    for c, q in enumerate(corners):
      around.setdefault(int(q), []).append((k, c))
  position, normal, light, index, seen = [], [], [], [], {}
  for k, corners in enumerate(f):
    for q in corners:
      near = [(e, c) for e, c in around[int(q)] if unit[e] @ unit[k] > CREASE]
      m = n[[e for e, _ in near]].sum(0)
      m /= max(np.linalg.norm(m), 1e-12)
      key = (int(q), *np.round(m * 48).astype(int))
      if key not in seen:
        seen[key] = len(position)
        position.append(v[q])
        normal.append(m)
        light.append(np.mean([sky[e][c] for e, c in near]))
      index.append(seen[key])
  assert len(position) < 65536
  return np.array(position), np.array(normal), np.array(light), np.array(index, '<u2')


def main():
  objects, colors = read_glb(sys.argv[1])
  keep, v, t, sky = light_model(objects)
  parts = {}
  for i in np.unique(t[:, 3]):
    mine = t[:, 3] == i
    f, s = t[mine][:, :3], sky[mine]
    name, color, gloss, lamp = part_of(*keep[i][:3], v[f].reshape(-1, 3).mean(0), colors)
    left = v[f].mean(1)[:, 1] > 0
    for part, which in ((name + '_left', left), (name + '_right', ~left)) if lamp == 'tail' else ((name, np.ones(len(f), bool)),):
      if which.any():
        parts.setdefault(part, (color, gloss, part.split('_')[-1] if lamp == 'tail' else lamp, []))[3].append((f[which], s[which]))
  data, listed = bytearray(), []

  def put(values):
    data.extend(bytes(-len(data) % 4))
    data.extend(values.tobytes())
    return len(data) - values.nbytes

  for part in ('body', 'glass', 'black', 'tyre', 'dark_chrome', 'chrome', 'seam', 'red', 'amber', 'reflector', 'tail_left', 'tail_right', 'stop', 'head'):
    color, gloss, lamp, pieces = parts[part]
    p, n, l, index = smooth(v, np.concatenate([f for f, _ in pieces]), np.concatenate([s for _, s in pieces]))
    four = np.zeros((len(p), 1))
    listed.append({'name': part, 'color': color, 'gloss': gloss, 'lamp': lamp, 'vertices': len(p), 'triangles': len(index) // 3,
                   'pos': put(np.round(np.hstack([p / UNIT, four])).astype('<i2')), 'nrm': put(np.round(np.hstack([n * 127, four])).astype(np.int8)),
                   'light': put(np.round(l * 255).astype(np.uint8)), 'idx': put(index)})
  head = json.dumps({'unit': UNIT, 'length': 5.23, 'width': 2., 'height': 1.78, 'parts': listed}, separators=(',', ':')).encode()
  head += b' ' * (-len(head) % 4)
  OUT.write_bytes(b'HLM1' + np.array([len(head)], '<u4').tobytes() + head + bytes(data))
  print(f"{OUT.name}: {sum(p['triangles'] for p in listed)} triangles, {OUT.stat().st_size} bytes")


if __name__ == '__main__':
  main()
