#!/usr/bin/env python3
"""Render HUD layout 2's vehicle sprites with the Navdy vehicle renderer (navdy_vehicle_render.py).

The layout-2 road scene looks down from 3.9 m and compresses distance by 0.3, so the Navdy car is squashed to 0.3 of
its length and rendered at four elevations (the scene picks the nearest for each car's distance) and 13 yaws
(-24..24 deg in 4 deg steps; negative = the car is left of us and we see
its right side, as in the Navdy payload). Each frame is cropped tight; meta.txt gives its size and the ground point
under the rear centre, so a car is placed by that point at the scene's own scale. Lamp masks are separate white
images, tinted when drawn. Grey is brightened so a draw tint can reach near-white paint.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_vehicle_sprites.py
(needs numpy and Pillow; about a minute on 8 cores)
"""
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np
from PIL import Image, ImageFilter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import navdy_vehicle_render as nvr

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "assets", "layout2_vehicles")
PPM = 80.0           # px per metre: the nearest car (the ego, ~85 px/m on screen) is drawn at about 1:1
SS = 3
ELEVATIONS = (5, 11, 18, 27)
YAWS = tuple(range(-24, 25, 4))
KZ = 0.3             # the scene compresses distance by 0.3 (cluster_layout2.Z_SCALE), so the car's length is too
REAR = -2.30 * KZ    # model z of the car's rear, after the squash
BRIGHTEN = 1.22


def _squashed_parts(px, py, pz):
  parts, dist = nvr.car_parts(px, py, pz / KZ)
  return {k: v * KZ for k, v in parts.items()}, dist * KZ  # scaled distances stay safe for the ray march


def _squashed_mat(name, x, y, z, nx, ny, nz):
  return nvr.car_mat(name, x, y, z / KZ, nx, ny, nz)


nvr.MODELS["car_l2"] = (_squashed_parts, _squashed_mat, nvr.MODELS["car"][2], nvr.MODELS["car"][3])


def bounds(elev):
  e = math.radians(elev)
  return (-1.6, 1.6, -2.45 * KZ * math.sin(e) - 0.12, 1.55 * math.cos(e) + 1.7 * KZ * math.sin(e) + 0.12)


def frame(job):
  ei, elev, yi, yaw = job
  b = bounds(elev)
  im, lm = nvr.render("car_l2", ppm=PPM, ss=SS, elev=elev, yaw=-yaw, bounds=b)
  a, e = math.radians(-yaw), math.radians(elev)
  sx, sy = math.sin(a) * REAR, math.cos(a) * REAR * math.sin(e)
  axp, ayp = (sx - b[0]) * PPM, (b[3] - sy) * PPM
  mask = np.asarray(lm).astype(float)
  if mask.max() > 0:
    glow = np.asarray(Image.fromarray(mask.astype(np.uint8)).filter(ImageFilter.GaussianBlur(2.0))).astype(float)
    mask = np.maximum(mask, np.clip(glow * 1.6, 0, 255))
  rgba = np.asarray(im).astype(float)
  rgba[:, :, :3] = np.clip(rgba[:, :, :3] * BRIGHTEN, 0, 255)
  im = Image.fromarray(rgba.astype(np.uint8), "RGBA")
  alpha = rgba[:, :, 3]
  ys, xs = np.nonzero((alpha > 0) | (mask > 8))
  pad = 2
  x0, x1 = max(0, xs.min() - pad), min(im.width, xs.max() + 1 + pad)
  y0, y1 = max(0, ys.min() - pad), min(im.height, ys.max() + 1 + pad)
  name = f"car_e{ei}_y{yi:02d}"
  im.crop((x0, y0, x1, y1)).save(os.path.join(OUT, name + ".png"), optimize=True)
  m = Image.fromarray(mask.astype(np.uint8)).crop((x0, y0, x1, y1))
  white = Image.new("RGBA", m.size, (255, 255, 255, 0))
  white.putalpha(m)
  white.save(os.path.join(OUT, name + "_lamp.png"), optimize=True)
  return f"{ei} {elev} {yi} {yaw} {x1 - x0} {y1 - y0} {axp - x0:.1f} {ayp - y0:.1f} {PPM:.1f}"


if __name__ == "__main__":
  os.makedirs(OUT, exist_ok=True)
  jobs = [(ei, elev, yi, yaw) for ei, elev in enumerate(ELEVATIONS) for yi, yaw in enumerate(YAWS)]
  with ProcessPoolExecutor() as pool:
    lines = list(pool.map(frame, jobs))
  with open(os.path.join(OUT, "meta.txt"), "w") as f:
    f.write("# elevIndex elevDeg yawIndex yawDeg width height anchorX anchorY pxPerMetre  (Navdy car, layout 2)\n")
    f.write("\n".join(lines) + "\n")
  print(len(lines), "frames")
