#!/usr/bin/env python3
"""The road users of pretty mode as matt clay: assets/pretty/clay.png and clay.json, from the models that the external HUD's
drawn road uses (cluster/assets/clay_vehicles.npz), seen as that road is seen: from 7 m over it, in true perspective.

  python3 openpilot/selfdrive/carrot/web/tools/gen_clay_sprites.py
(needs numpy and Pillow; about a minute)

A frame is a car at `z` metres from the eye that drives straight ahead, so far to the right that its long axis lies on the
screen as `yaw` says (pretty_model.js spriteAngles). Its bumper is level and nothing has to be sheared any more; to the left
the frames are mirrored. Grey only: how light each place is, the colour comes from the scene. `...Front`: coming towards us.
"""
import hashlib
import json
import math
import os

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
CLAY = os.path.join(HERE, "..", "..", "cluster", "assets", "clay_vehicles.npz")
OUT = os.path.join(HERE, "..", "assets", "pretty")
EYE_M, MIDDLE_M = 7.0, 0.7                                       # pretty_model.js EYE_M, SPRITE_EYE_DROP_M
PPM = {9.0: 62, 13.0: 58, 18.0: 46, 26.0: 34, 40.0: 23, 75.0: 13}    # pixels per metre there
YAWS = range(0, 37, 4)
KINDS = {"car": 1.0, "truck": 0.72, "moto": 1.0, "ped": 1.0}
LENGTH_M = {"car": 4.12, "truck": 5.01, "moto": 2.0, "ped": 0.3}      # cluster_road_draw.CLAY_LENGTH_M
FINER = 3
WIDTH = 2048


def frame(points, light, quads, z, y, ppm):
  """(grey, alpha) and where the middle of the model's near end lies in it."""
  k = ppm * FINER
  depth = z + points[:, 2]
  x = (points[:, 0] + y) / depth * z * k
  v = (EYE_M - points[:, 1]) / depth * z * k
  gx, gy = y * k, EYE_M * k
  pad = 2 * FINER
  x0, y0 = math.floor((x.min() - pad) / FINER) * FINER, math.floor((v.min() - pad) / FINER) * FINER
  w, h = (math.ceil((side.max() + pad - low) / FINER) for side, low in ((x, x0), (v, y0)))
  a = np.stack([x - x0, v - y0, 1.0 / depth, light / depth], axis=1)[quads]      # n x 4 x 4
  size = max(np.linalg.norm(a[:, i, :2] - a[:, (i + 1) % 4, :2], axis=1).max() for i in range(4))
  n = max(2, math.ceil(size * 1.5))
  t = (np.arange(n) + 0.5) / n
  best, grey = np.zeros(w * h * FINER * FINER), np.zeros(w * h * FINER * FINER)
  for u in t:
    for s in t:
      p = (a[:, 0] * (1 - u) + a[:, 1] * u) * (1 - s) + (a[:, 3] * (1 - u) + a[:, 2] * u) * s
      at = p[:, 1].astype(int) * w * FINER + p[:, 0].astype(int)
      order = np.argsort(p[:, 2], kind="stable")
      at, near, shade = at[order], p[order, 2], (p[:, 3] / p[:, 2])[order]
      ahead = near > best[at]
      best[at[ahead]], grey[at[ahead]] = near[ahead], shade[ahead]
  cover = (best > 0).astype(float)
  small = lambda v: v.reshape(h, FINER, w, FINER).mean((1, 3))
  alpha, total = small(cover), small(grey * cover)
  return np.where(alpha > 0, total / np.maximum(alpha, 1e-6), 0), alpha, (gx - x0) / FINER, (gy - y0) / FINER


def main():
  frames = []
  with np.load(CLAY) as data:
    for kind, share in KINDS.items():
      points = data[f"{kind}_points"].astype(float) * float(data[f"{kind}_scale"]) / 32767.0
      light, quads = data[f"{kind}_light"].astype(float), data[f"{kind}_quads"].astype(int)
      views = [(kind, points)]
      if kind != "ped":
        views.append((kind + "Front", points * (-1.0, 1.0, -1.0) + (0.0, 0.0, LENGTH_M[kind])))
      for name, p in views:
        for z, ppm in PPM.items():
          elev = math.atan2(EYE_M - MIDDLE_M, z)
          for yaw in YAWS:
            y = EYE_M * math.sin(math.radians(yaw)) / math.sin(elev)
            grey, alpha, ax, ay = frame(p, light, quads, z, y, ppm * share)
            frames.append((dict(kind=name, elev=round(math.degrees(elev), 2), yaw=yaw, ppm=ppm * share, ax=round(ax, 2), ay=round(ay, 2)), grey, alpha))
  x = y = high = 0
  for meta, grey, _alpha in sorted(frames, key=lambda f: -f[1].shape[0]):
    h, w = grey.shape
    if x + w > WIDTH:
      x, y, high = 0, y + high, 0
    meta.update(x=x, y=y, w=w, h=h)
    x, high = x + w, max(high, h)
  sheet = np.zeros((y + high, WIDTH, 2), np.uint8)
  for meta, grey, alpha in frames:
    part = sheet[meta["y"]:meta["y"] + meta["h"], meta["x"]:meta["x"] + meta["w"]]
    part[..., 0], part[..., 1] = np.clip(grey + 0.5, 0, 255), np.clip(alpha * 255 + 0.5, 0, 255)
  path = os.path.join(OUT, "clay.png")
  Image.fromarray(sheet, "LA").save(path, optimize=True)
  with open(path, "rb") as f:
    stamp = hashlib.sha256(f.read()).hexdigest()[:12]
  with open(os.path.join(OUT, "clay.json"), "w") as f:
    json.dump(dict(version=3, body="clay.png", stamp=stamp, width=WIDTH, height=sheet.shape[0], level=True, mirror=True,
                   frames=[meta for meta, _grey, _alpha in frames]), f, separators=(",", ":"))
    f.write("\n")
  print(len(frames), "frames,", sheet.shape[1], "x", sheet.shape[0], os.path.getsize(path), "bytes")


if __name__ == "__main__":
  main()
