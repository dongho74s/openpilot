#!/usr/bin/env python3
"""HUD layout 2's turn icons (assets/tbt/<theme>/<code>.png): TMAP's own turn icons, recoloured for the tile.
With --next, the small ones of the turn after it (assets/tbt_next/<theme>/<code>.png): TMAP's second-turn set
(ic_tbt_2_nd_<code>.xml), bare on the card as TMAP shows them, the way to take in the theme's text colour.

The shapes are TMAP's (NavigationTbtIcon.Top, the set the Navdy HUD showed), unchanged. Only the colours that assume
TMAP's black screen move to the tile's: white (the way to take) becomes the tile's ink, and the greys of the roads sit
between the tile and the ink by their brightness. Highway shields, road signs, pins and the rotary ring keep TMAP's
colours. One image per theme: the tile is light with dark ink in the dark theme, and the other way round.

Input: the SVGs the Navdy repo's exporter (preview/v129-code/export_assets.py vector_svg, theme NavigationTbtIcon.Top)
makes from TMAP's vector drawables ic_tbt_1_st_<code>.xml, saved as <code>.svg. Rasterised with node + sharp.

  python3 tbt_icons_from_tmap.py <svg dir> [--next] [--node <node>] [--node-path <node_modules with sharp>]
"""
import argparse
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import cluster_layout2 as L2

OUT = os.path.join(HERE, "..", "assets", "tbt")
OUT_NEXT = os.path.join(HERE, "..", "assets", "tbt_next")
SIZE = 160
SIZE_NEXT = 64
SIGNS = {151, 152, 153, 154, 185, 186, 187, 188, 189, 200, 201}   # the whole icon is a sign or pin: TMAP's colours
SHIELDS = {"#df3a38", "#314a9d"}                                    # expressway IN/OUT shields
GREY_SPREAD = 24                                                     # max-min of r, g, b for a neutral
NS = "{http://www.w3.org/2000/svg}"
NUM = re.compile(r"[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?")
ARGS = {"M": 2, "L": 2, "T": 2, "H": 1, "V": 1, "C": 6, "S": 4, "Q": 4, "A": 7, "Z": 0}

RASTER_JS = r"""
const sharp = require('sharp'); const fs = require('fs');
const jobs = JSON.parse(fs.readFileSync(0, 'utf8'));
(async () => {
  for (const [svg, png, size] of jobs)
    await sharp(Buffer.from(svg), {density: 72 * size * 4 / 121}).resize(size, size, {kernel: 'lanczos3'})
      .png({compressionLevel: 9}).toFile(png);
})().catch(e => { console.error(e); process.exit(1); });
"""


def hex_rgb(color):
  return tuple(int(color[i:i + 2], 16) for i in (1, 3, 5))


def rgb_hex(rgb):
  return "#" + "".join(f"{max(0, min(255, round(v))):02x}" for v in rgb)


def neutral(color):
  r, g, b = hex_rgb(color)
  return max(r, g, b) - min(r, g, b) <= GREY_SPREAD


def toned(color, tile, ink):
  """A neutral of TMAP's black screen, as a mix of the tile (black) and the ink (white) by its brightness."""
  r, g, b = hex_rgb(color)
  t = (0.2126 * r + 0.7152 * g + 0.0722 * b) / 255.0
  return rgb_hex(tuple(tile[i] + (ink[i] - tile[i]) * t for i in range(3)))


def path_box(d):
  """(x0, y0, x1, y1) of a path's points and control points."""
  xs, ys, x, y, sx, sy = [], [], 0.0, 0.0, 0.0, 0.0
  for cmd, body in re.findall(r"([MmLlHhVvCcSsQqTtAaZz])([^MmLlHhVvCcSsQqTtAaZz]*)", d):
    up, rel, vals = cmd.upper(), cmd.islower(), [float(v) for v in NUM.findall(body)]
    if up == "Z":
      x, y = sx, sy
      continue
    n = ARGS[up]
    for k in range(0, len(vals) - n + 1, n):
      v = vals[k:k + n]
      if up == "H":
        x = x + v[0] if rel else v[0]
        pts = [(x, y)]
      elif up == "V":
        y = y + v[0] if rel else v[0]
        pts = [(x, y)]
      elif up == "A":
        x, y = (x + v[5], y + v[6]) if rel else (v[5], v[6])
        pts = [(x, y)]
      else:
        pts = [(x + v[i], y + v[i + 1]) if rel else (v[i], v[i + 1]) for i in range(0, n, 2)]
        x, y = pts[-1]
      if up == "M" and k == 0:
        sx, sy = x, y
      xs += [p[0] for p in pts]
      ys += [p[1] for p in pts]
  return (min(xs), min(ys), max(xs), max(ys)) if xs else None


def inside(box, area, margin=3.0):
  return box is not None and area is not None and box[0] >= area[0] - margin and box[1] >= area[1] - margin \
    and box[2] <= area[2] + margin and box[3] <= area[3] + margin


def recolour(svg_text, code, tile, ink):
  ET.register_namespace("", NS[1:-1])
  root = ET.fromstring(svg_text)
  paths = list(root.iter(NS + "path"))
  shield_boxes = [path_box(p.get("d", "")) for p in paths if (p.get("fill") or "").lower() in SHIELDS]
  shield = None
  if shield_boxes:
    shield = (min(b[0] for b in shield_boxes), min(b[1] for b in shield_boxes),
              max(b[2] for b in shield_boxes), max(b[3] for b in shield_boxes))
  if code not in SIGNS:
    for p in paths:
      fill = (p.get("fill") or "").lower()
      if fill.startswith("#") and neutral(fill) and not inside(path_box(p.get("d", "")), shield):
        p.set("fill", toned(fill, tile, ink))
    for stop in root.iter(NS + "stop"):
      color = (stop.get("stop-color") or "").lower()
      if color.startswith("#") and neutral(color):
        stop.set("stop-color", toned(color, tile, ink))
  # square, centred: TMAP's viewport is 120 x 121
  root.set("viewBox", "-0.5 0 121 121")
  root.set("width", "121")
  root.set("height", "121")
  return ET.tostring(root, encoding="unicode")


def themes(bare: bool = False):
  """{theme: (tile rgb, ink rgb)}: the turn tile is the palette's fg, its ink the bg0. Bare (the turn after it, on
  the card): the ground is the bg0 and the way to take the fg."""
  pals = (("dark", L2.DARK), ("light", L2.LIGHT))
  if bare:
    return {name: (pal.bg0[:3], pal.fg[:3]) for name, pal in pals}
  return {name: (pal.fg[:3], pal.bg0[:3]) for name, pal in pals}


def main():
  parser = argparse.ArgumentParser()
  parser.add_argument("svg_dir")
  parser.add_argument("--next", action="store_true", help="the turn-after icons (TMAP's ic_tbt_2_nd set)")
  parser.add_argument("--out", default=None)
  parser.add_argument("--node", default="node")
  parser.add_argument("--node-path", default=os.environ.get("NODE_PATH", ""))
  args = parser.parse_args()
  out = args.out or (OUT_NEXT if args.next else OUT)
  size = SIZE_NEXT if args.next else SIZE
  codes = sorted(int(f[:-4]) for f in os.listdir(args.svg_dir) if re.fullmatch(r"\d+\.svg", f))
  jobs = []
  for theme, (tile, ink) in themes(args.next).items():
    os.makedirs(os.path.join(out, theme), exist_ok=True)
    for code in codes:
      with open(os.path.join(args.svg_dir, f"{code}.svg"), encoding="utf-8") as f:
        svg = recolour(f.read(), code, tile, ink)
      jobs.append((svg, os.path.abspath(os.path.join(out, theme, f"{code}.png")), size))
  env = dict(os.environ, NODE_PATH=args.node_path) if args.node_path else None
  subprocess.run([args.node, "-e", RASTER_JS], input=json.dumps(jobs), text=True, check=True, env=env)
  print(f"{len(codes)} icons x {len(themes())} themes -> {os.path.abspath(out)}")


if __name__ == "__main__":
  main()
