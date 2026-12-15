#!/usr/bin/env python3
"""Pack HUD layout 2's vehicle sprites and speed digits for the carrot web's pretty mode (web/assets/pretty/).

The web draws layout 2 on the viewing device, so it needs the same Navdy frames as the HUD. Fetching hundreds of PNGs
from the comma would be hundreds of requests; here they become two atlases plus sprites.json with each frame's place
and the meta numbers. Since 2026-12-01 the frames are the car, truck, motorcycle and pedestrian (each frame has a
`kind`), shelf-packed by height; the lamp masks are cut to their own box (`lamp`: atlas x, y, w, h and the offset in
the frame) because most of a frame has no lamp, and the pedestrian has none at all. The big speed number uses
Pretendard ExtraLight like the HUD (the web's own Wanted Sans starts at weight 400): only its digits are kept.

  python3 openpilot/selfdrive/carrot/cluster/tools/gen_layout2_web_assets.py
(needs Pillow and fontTools; run again after gen_layout2_vehicle_sprites.py)
"""
import hashlib
import json
import os
import shutil
import sys

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
SPRITES = os.path.join(HERE, "..", "assets", "layout2_vehicles")
FONT = os.path.join(HERE, "..", "..", "..", "assets", "fonts", "Pretendard-ExtraLight.ttf")
OUT = os.path.join(HERE, "..", "..", "web", "assets", "pretty")
PAD = 2


KINDS = ("car", "truck", "moto", "ped")
MAX_WIDTH = 3072


def read_meta():
  frames = []
  for kind in KINDS:
    path = os.path.join(SPRITES, "meta.txt" if kind == "car" else f"meta_{kind}.txt")
    with open(path, encoding="utf-8") as f:
      for line in f:
        if not line.strip() or line.startswith("#"):
          continue
        ei, elev, yi, yaw, w, h, ax, ay, ppm = line.split()
        frames.append({"kind": kind, "ei": int(ei), "yi": int(yi), "elev": float(elev), "yaw": float(yaw), "w": int(w),
                       "h": int(h), "ax": float(ax), "ay": float(ay), "ppm": float(ppm),
                       "name": f"{kind}_e{ei}_y{int(yi):02d}"})
  return frames


def shelf_pack(boxes):
  """boxes: [(w, h, key)] -> ({key: (x, y)}, width, height), tallest first, rows up to MAX_WIDTH."""
  places, x, y, shelf, width = {}, PAD, PAD, 0, 0
  for w, h, key in sorted(boxes, key=lambda b: (-b[1], -b[0])):
    if x + w + PAD > MAX_WIDTH and x > PAD:
      x, y, shelf = PAD, y + shelf + PAD, 0
    places[key] = (x, y)
    x += w + PAD
    shelf = max(shelf, h)
    width = max(width, x)
  return places, width, y + shelf + PAD


def lamp_boxes(frames):
  """Each frame's lamp mask cut to its lit pixels: {name: (image, ox, oy)}; frames without lamps are left out."""
  out = {}
  for f in frames:
    im = Image.open(os.path.join(SPRITES, f"{f['name']}_lamp.png")).convert("RGBA")
    box = im.getchannel("A").getbbox()
    if box:
      out[f["name"]] = (im.crop(box), box[0], box[1])
  return out


def main() -> int:
  frames = read_meta()
  places, width, height = shelf_pack([(f["w"], f["h"], f["name"]) for f in frames])
  lamps = lamp_boxes(frames)
  lamp_places, lamp_w, lamp_h = shelf_pack([(im.width, im.height, name) for name, (im, _, _) in lamps.items()])
  os.makedirs(OUT, exist_ok=True)
  # Keep each ego separate so the browser downloads only the driver's own car.
  for model in ("traverse", "bolt"):
    for suffix in (".png", "_lamp.png"):
      name = f"ego_{model}{suffix}"
      shutil.copyfile(os.path.join(SPRITES, name), os.path.join(OUT, name))
  atlas = Image.new("RGBA", (width, height), (0, 0, 0, 0))
  lamp_atlas = Image.new("RGBA", (lamp_w, lamp_h), (0, 0, 0, 0))
  out_frames = []
  for f in frames:
    x, y = places[f["name"]]
    atlas.paste(Image.open(os.path.join(SPRITES, f"{f['name']}.png")).convert("RGBA"), (x, y))
    item = {k: f[k] for k in ("kind", "ei", "yi", "elev", "yaw")} | {"x": x, "y": y} | \
      {k: f[k] for k in ("w", "h", "ax", "ay", "ppm")}
    if f["name"] in lamps:
      im, ox, oy = lamps[f["name"]]
      lx, ly = lamp_places[f["name"]]
      lamp_atlas.paste(im, (lx, ly))
      item["lamp"] = [lx, ly, im.width, im.height, ox, oy]
    out_frames.append(item)
  atlas.save(os.path.join(OUT, "vehicles.png"), optimize=True)
  lamp_atlas.save(os.path.join(OUT, "vehicles_lamp.png"), optimize=True)
  # the atlases' own fingerprint: the web loads them as vehicles.png?v=<stamp>, so a browser that kept an old atlas
  # never pairs it with this file's frame places
  digest = hashlib.sha1()
  for name in ("vehicles.png", "vehicles_lamp.png"):
    with open(os.path.join(OUT, name), "rb") as f:
      digest.update(f.read())
  meta = {"version": 2, "body": "vehicles.png", "lamp": "vehicles_lamp.png", "stamp": digest.hexdigest()[:12],
          "width": width, "height": height, "lampWidth": lamp_w, "lampHeight": lamp_h, "frames": out_frames}
  with open(os.path.join(OUT, "sprites.json"), "w", encoding="utf-8") as f:
    json.dump(meta, f, separators=(",", ":"))
    f.write("\n")

  try:
    from fontTools import subset
  except ImportError:
    print("fontTools not installed: PrettyDigits-ExtraLight.woff2 left as it is")
    print(f"{len(frames)} frames, atlas {width}x{height}, lamps {lamp_w}x{lamp_h} -> {os.path.relpath(OUT)}")
    return 0
  options = subset.Options()
  options.flavor = "woff2"
  options.layout_features = ["tnum", "kern"]
  font = subset.load_font(FONT, options)
  subsetter = subset.Subsetter(options)
  subsetter.populate(text="0123456789-")
  subsetter.subset(font)
  subset.save_font(font, os.path.join(OUT, "PrettyDigits-ExtraLight.woff2"), options)
  print(f"{len(frames)} frames, atlas {width}x{height}, lamps {lamp_w}x{lamp_h} -> {os.path.relpath(OUT)}")
  return 0


if __name__ == "__main__":
  sys.exit(main())
