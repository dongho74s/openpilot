#!/usr/bin/env python3
"""Pack HUD layout 2's vehicle sprites and speed digits for the carrot web's pretty mode (web/assets/pretty/).

The web draws layout 2 on the viewing device, so it needs the same Navdy car frames as the HUD. Fetching 104 PNGs
from the comma would be 104 requests; here they become two atlases (body, lamp) laid out one elevation per row,
plus sprites.json with each frame's place in the atlas and the meta.txt numbers. The big speed number uses
Pretendard ExtraLight like the HUD (the web's own Wanted Sans starts at weight 400): only its digits are kept.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_web_assets.py
(needs Pillow and fontTools; run again after gen_layout2_vehicle_sprites.py)
"""
import json
import os
import sys

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
SPRITES = os.path.join(HERE, "..", "assets", "layout2_vehicles")
FONT = os.path.join(HERE, "..", "..", "..", "assets", "fonts", "Pretendard-ExtraLight.ttf")
OUT = os.path.join(HERE, "..", "..", "web", "assets", "pretty")
PAD = 2


def read_meta():
  frames = []
  with open(os.path.join(SPRITES, "meta.txt"), encoding="utf-8") as f:
    for line in f:
      if not line.strip() or line.startswith("#"):
        continue
      ei, elev, yi, yaw, w, h, ax, ay, ppm = line.split()
      frames.append({"ei": int(ei), "yi": int(yi), "elev": float(elev), "yaw": float(yaw), "w": int(w), "h": int(h),
                     "ax": float(ax), "ay": float(ay), "ppm": float(ppm), "name": f"car_e{ei}_y{int(yi):02d}"})
  return frames


def pack(frames):
  rows = sorted({f["ei"] for f in frames})
  row_h = {r: max(f["h"] for f in frames if f["ei"] == r) for r in rows}
  y, width = PAD, 0
  for r in rows:
    x = PAD
    for f in sorted((f for f in frames if f["ei"] == r), key=lambda f: f["yi"]):
      f["x"], f["y"] = x, y
      x += f["w"] + PAD
    width = max(width, x)
    y += row_h[r] + PAD
  return width, y


def main() -> int:
  frames = read_meta()
  width, height = pack(frames)
  os.makedirs(OUT, exist_ok=True)
  for suffix, out_name in (("", "vehicles.png"), ("_lamp", "vehicles_lamp.png")):
    atlas = Image.new("RGBA", (width, height), (0, 0, 0, 0))
    for f in frames:
      atlas.paste(Image.open(os.path.join(SPRITES, f"{f['name']}{suffix}.png")).convert("RGBA"), (f["x"], f["y"]))
    atlas.save(os.path.join(OUT, out_name), optimize=True)
  meta = {"version": 1, "body": "vehicles.png", "lamp": "vehicles_lamp.png", "width": width, "height": height,
          "frames": [{k: f[k] for k in ("ei", "yi", "elev", "yaw", "x", "y", "w", "h", "ax", "ay", "ppm")} for f in frames]}
  with open(os.path.join(OUT, "sprites.json"), "w", encoding="utf-8") as f:
    json.dump(meta, f, separators=(",", ":"))
    f.write("\n")

  from fontTools import subset
  options = subset.Options()
  options.flavor = "woff2"
  options.layout_features = ["tnum", "kern"]
  font = subset.load_font(FONT, options)
  subsetter = subset.Subsetter(options)
  subsetter.populate(text="0123456789-")
  subsetter.subset(font)
  subset.save_font(font, os.path.join(OUT, "PrettyDigits-ExtraLight.woff2"), options)
  print(f"{len(frames)} frames, atlas {width}x{height} -> {os.path.relpath(OUT)}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
