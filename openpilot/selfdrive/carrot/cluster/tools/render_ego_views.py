"""The user's 2023 Traverse Redline (Traverse-Redline-2023.blend, only read) from behind and from above, on a transparent background.
Runs in Blender's Python:

  <python with bpy 4.3> render_ego_views.py <Traverse-Redline-2023.blend> <folder>

rear.png and lamps.png (its lamps white, all else black) are for gen_layout2_ego_sprite.py <rear.png> --lamps <lamps.png>;
top.png, 243 x 576, front up, is assets/images/ego_top_traverse.png of the reversing screen (cluster_reverse.py)."""
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

LIT = 'Redline • red LED bars', 'Tail • dark red light pipe', 'Tail lens • reflector'
LENGTH, TOP = 5.23, (243, 576)


def render(path, size, samples):
  scene = bpy.context.scene
  scene.render.resolution_x, scene.render.resolution_y = size
  scene.cycles.samples, scene.render.filepath = samples, str(path)
  bpy.ops.render.render(write_still=True)


def main():
  model, out = sys.argv[-2], Path(sys.argv[-1]).resolve()
  bpy.ops.wm.open_mainfile(filepath=model)
  scene, camera = bpy.context.scene, bpy.context.scene.camera
  bpy.data.objects['Infinity cove'].hide_render = True
  scene.render.film_transparent, scene.cycles.film_transparent_glass = True, False
  scene.render.image_settings.file_format, scene.render.image_settings.color_mode = 'PNG', 'RGBA'
  scene.render.resolution_percentage, scene.view_settings.exposure, scene.cycles.use_denoising = 100, -1., True
  devices = bpy.context.preferences.addons['cycles'].preferences
  devices.compute_device_type = 'METAL'
  devices.get_devices()
  for d in devices.devices:
    d.use = d.type == 'METAL'
  scene.cycles.device = 'GPU'

  camera.data.type, camera.location = 'ORTHO', (0, 0, 60)      # the front of the car is at -x
  camera.rotation_euler, camera.data.ortho_scale = (0, 0, math.pi / 2), LENGTH
  render(out / 'top.png', TOP, 512)

  high, away = 4.2, 13.2
  camera.data.type, camera.location = 'PERSP', (LENGTH / 2 + away, 0, high)
  camera.rotation_euler = (Vector((1.2, 0, .95)) - camera.location).to_track_quat('-Z', 'Y').to_euler()
  camera.data.angle = 2 * math.atan(1.32 / (away + .6))
  render(out / 'rear.png', (1500, 1500), 128)

  scene.view_settings.view_transform, scene.view_settings.look, scene.view_settings.exposure = 'Standard', 'None', 0
  for material in bpy.data.materials:
    tree = material.node_tree if material.use_nodes else None
    end = next((n for n in tree.nodes if n.type == 'OUTPUT_MATERIAL'), None) if tree else None
    if end is not None:
      name = material.name.split('.')[0]
      clear = name == 'Smoked tail glass'
      shader = tree.nodes.new('ShaderNodeBsdfTransparent' if clear else 'ShaderNodeEmission')
      if not clear:
        shader.inputs['Color'].default_value = (1, 1, 1, 1) if name in LIT else (0, 0, 0, 1)
      tree.links.new(shader.outputs[0], end.inputs['Surface'])
  render(out / 'lamps.png', (1500, 1500), 32)


if __name__ == '__main__':
  main()
