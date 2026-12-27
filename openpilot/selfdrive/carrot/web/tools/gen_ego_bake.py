"""What the detailed Traverse looks like, baked onto the shell around it. Runs in Blender's Python:
<python with bpy> gen_ego_bake.py <Traverse-Redline-2023.blend> <folder with shell.bin of gen_ego_mesh.cc>
It leaves uv.npy (triangle, corner, 2; from the lower left) and lit, mask, hit and lamp .npy (rows from the top, RGBA). The .blend
is only read."""
import re
import sys
from pathlib import Path

import bpy
import numpy as np

SIZE, SMALL = 4096, 2048
LEFT_OUT = re.compile(r'Rear wiper|Sidewall grip|tread blocks|Tread sipes|demister|Panel split|Lug |Stud|Sensor|Parking|Microprism|sidewall ring|'
                      r'Rim protector|Bead|Optic • divider|continuous cut', re.I)
SKY = (0, .05), (.45, .09), (.52, .34), (.62, .5), (.8, .86), (1, 1.25)      # from below to above
CLEAR = 'Smoked tail glass', 'Optic • smoke', 'Tail lens • dark ruby', 'Headlight • polycarbonate'
RED = re.compile(r'Upper • LED ribbon|Lower • swept LED|CHMSL LED|High mount stop light')


def base(material):
  return material.name.split('.')[0]


def white(o):
  names = [base(s.material) for s in o.material_slots if s.material]
  return (re.match(r'U light signature|Guide • polished end', o.name) and any('ice white' in n for n in names) or
          re.match(r'Inverted L guide', o.name) and any('lightguide' in n for n in names))


def shine_as(material, color, kind='ShaderNodeEmission'):
  tree = material.node_tree
  out = next((n for n in tree.nodes if n.type == 'OUTPUT_MATERIAL'), None)
  if out is not None:
    shader = tree.nodes.new(kind)
    shader.inputs['Color'].default_value = (*color, 1)
    tree.links.new(shader.outputs[0], out.inputs['Surface'])


def sky(scene):
  world = scene.world = bpy.data.worlds.new('sky')
  world.use_nodes = True
  tree = world.node_tree
  tree.nodes.clear()
  kinds = 'TexCoord', 'SeparateXYZ', 'MapRange', 'ValToRGB', 'Background', 'OutputWorld'
  at, split, scale, ramp, light, out = (tree.nodes.new('ShaderNode' + kind) for kind in kinds)
  scale.inputs['From Min'].default_value, scale.inputs['From Max'].default_value = -1, 1
  for a, b in ((at.outputs['Generated'], split.inputs[0]), (split.outputs['Z'], scale.inputs['Value']), (scale.outputs[0], ramp.inputs[0]),
               (ramp.outputs[0], light.inputs[0]), (light.outputs[0], out.inputs[0])):
    tree.links.new(a, b)
  steps = ramp.color_ramp.elements
  for step, (place, value) in zip([steps[0], *(steps.new(p) for p, _ in SKY[1:-1]), steps[len(steps) - 1]], SKY, strict=True):
    step.position, step.color = place, (value, value, value * 1.02, 1)


def shell(folder):
  raw = (folder / 'shell.bin').read_bytes()
  nv, nt = np.frombuffer(raw, '<i4', 2)
  v = np.frombuffer(raw, '<f4', nv * 3, 8).reshape(-1, 3) * (-1., -1., 1.)      # as the car stands in the .blend
  mesh = bpy.data.meshes.new('shell')
  mesh.from_pydata(v.tolist(), [], np.frombuffer(raw, '<i4', nt * 3, 8 + nv * 12).reshape(-1, 3).tolist())
  mesh.update()
  mesh.shade_smooth()
  low = bpy.data.objects.new('shell', mesh)
  bpy.context.scene.collection.objects.link(low)
  only(low)
  bpy.ops.object.mode_set(mode='EDIT')
  bpy.ops.mesh.select_all(action='SELECT')
  bpy.ops.uv.smart_project(angle_limit=np.radians(60), island_margin=.0025, area_weight=.3)
  bpy.ops.object.mode_set(mode='OBJECT')
  uv = np.empty(nt * 6, np.float32)
  mesh.uv_layers.active.data.foreach_get('uv', uv)
  np.save(folder / 'uv.npy', uv.reshape(-1, 3, 2))
  material = bpy.data.materials.new('bake')
  material.use_nodes = True
  mesh.materials.append(material)
  material.node_tree.nodes.active = material.node_tree.nodes.new('ShaderNodeTexImage')
  return low, material


def only(active, *others):
  bpy.ops.object.select_all(action='DESELECT')
  for o in (*others, active):
    o.select_set(True)
  bpy.context.view_layer.objects.active = active


def main():
  model, folder = sys.argv[-2], Path(sys.argv[-1])
  bpy.ops.wm.open_mainfile(filepath=model)
  scene = bpy.context.scene
  for o in list(scene.objects):
    if o.type == 'LIGHT' or o.name == 'Infinity cove':
      bpy.data.objects.remove(o, do_unlink=True)
  car = [o for o in scene.objects if o.type in ('MESH', 'CURVE', 'FONT', 'SURFACE') and not o.hide_render and o.visible_get() and not LEFT_OUT.search(o.name)]
  sky(scene)
  low, target = shell(folder)
  scene.render.engine = 'CYCLES'
  devices = bpy.context.preferences.addons['cycles'].preferences
  devices.compute_device_type = 'METAL'
  devices.get_devices()
  for d in devices.devices:
    d.use = d.type == 'METAL'
  scene.cycles.device, scene.cycles.use_denoising, scene.cycles.max_bounces = 'GPU', False, 6

  lamps = []                                      # by themselves too: seen through the glass and frames before them
  for o in car:
    if RED.match(o.name) or white(o):
      lamp = o.copy()
      lamp.data = o.data.copy()
      lamp.hide_render = True
      scene.collection.objects.link(lamp)
      material = bpy.data.materials.new('lamp')
      material.use_nodes = True
      shine_as(material, (1, 0, 0) if RED.match(o.name) else (0, 1, 0))
      lamp.data.materials.clear()
      lamp.data.materials.append(material)
      if lamp.type == 'MESH':
        lamp.data.polygons.foreach_set('material_index', [0] * len(lamp.data.polygons))
      lamps.append((lamp, material))
  own = [m for _, m in lamps] + [target]

  only(*car)                                      # one object: each one takes as long as all together
  bpy.ops.object.make_single_user(object=True, obdata=True)
  bpy.ops.object.convert(target='MESH')
  bpy.ops.object.join()
  whole = bpy.context.view_layer.objects.active

  def bake(name, kind, samples, objects, size=SIZE, cage=.02, far=.04):
    only(low, *objects)
    picture = bpy.data.images.new(name, size, size, float_buffer=True, alpha=True)
    target.node_tree.nodes.active.image = picture
    scene.cycles.samples = samples
    bpy.ops.object.bake(type=kind, use_selected_to_active=True, cage_extrusion=cage, max_ray_distance=far, margin=size // 85,
                        margin_type='EXTEND', use_clear=True)
    values = np.empty(size * size * 4, np.float32)
    picture.pixels.foreach_get(values)
    np.save(folder / f'{name}.npy', values.reshape(size, size, 4)[::-1])

  paints = [m for m in bpy.data.materials if m.use_nodes and m not in own]
  for m in paints:                                # the lamps are off
    for n in m.node_tree.nodes:
      if n.type == 'BSDF_PRINCIPLED':
        n.inputs['Emission Strength'].default_value = 0
      elif n.type == 'EMISSION':
        n.inputs['Strength'].default_value = 0
  bake('lit', 'COMBINED', 48, [whole])
  for m in paints:                                # green: white lamps, blue: glass
    name = base(m)
    if name in CLEAR:
      shine_as(m, (1, 1, 1), 'ShaderNodeBsdfTransparent')
    else:
      shine_as(m, (0, float('ice white' in name or 'lightguide' in name), float('glass' in name.lower())))
  bake('mask', 'EMIT', 16, [whole], SMALL)
  for m in paints:
    shine_as(m, (1, 1, 1))
  bake('hit', 'EMIT', 4, [whole])
  for lamp, _ in lamps:
    lamp.hide_render = False
  bake('lamp', 'EMIT', 16, [o for o, _ in lamps], SMALL, .03, .11)


if __name__ == '__main__':
  main()
