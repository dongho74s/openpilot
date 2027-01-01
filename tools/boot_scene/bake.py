#!/usr/bin/env python3
"""Bake the layers of the loading screen (openpilot/system/ui/boot_scene.py) from the owner's car photos."""
from pathlib import Path

from PIL import Image, ImageChops, ImageDraw, ImageFilter

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "openpilot/selfdrive/carrot/cluster/assets/images"
OUT = ROOT / "openpilot/selfdrive/assets/boot_scene"


def rim(body: Image.Image, width: int, blur: float) -> Image.Image:
  """A thin light line just inside the outline, strongest at the top as if lit from above."""
  # Close the jagged cut-out edge first.
  mask = body.getchannel("A").point(lambda a: 255 if a > 128 else 0).filter(ImageFilter.MedianFilter(9))
  edge = ImageChops.subtract(mask, mask.filter(ImageFilter.MinFilter(width)))
  edge = edge.filter(ImageFilter.GaussianBlur(blur))
  w, h = body.size
  fade = Image.linear_gradient("L").resize((w, h)).point(lambda v: 255 - int(v * 0.6))
  layer = Image.new("RGBA", (w, h), (205, 222, 255, 0))
  layer.putalpha(ImageChops.multiply(edge, fade))
  return layer


def glow(size, draw_shape, color, blurs=((1.2, 1.0), (7, 0.8), (22, 0.6))) -> Image.Image:
  shape = Image.new("L", size, 0)
  draw_shape(ImageDraw.Draw(shape))
  total = Image.new("L", size, 0)
  for radius, gain in blurs:
    total = ImageChops.add(total, shape.filter(ImageFilter.GaussianBlur(radius)).point(lambda v, g=gain: int(v * g)))
  layer = Image.new("RGBA", size, color + (0,))
  layer.putalpha(total)
  return layer


def bake_front():
  photo = Image.open(SRC / "trailblazer_park.png").convert("RGBA")
  pad = 60  # room for the lamp glow
  size = (photo.width + 2 * pad, photo.height + 2 * pad)
  body = Image.new("RGBA", size)
  body.paste(photo, (pad, pad))

  # Cut the studio floor away along the underbody, and drop the loose antenna specks.
  def p(*points):
    return [(x / 2 + pad, y / 2 + pad) for x, y in points]
  keep = Image.new("L", size, 255)
  d = ImageDraw.Draw(keep)
  d.polygon(p((-120, 940), (20, 965), (85, 1010), (110, 1050), (180, 1085), (300, 1075), (350, 1040), (960, 1055), (1020, 1105), (1100, 1128),
              (1160, 1105), (1210, 1020), (1228, 912), (1490, 826), (1520, 880), (1570, 915), (1640, 905), (1680, 840),
              (1694, 730), (1697, 560), (1890, 560), (1890, 1330), (-120, 1330)), fill=0)
  d.rectangle(p((1200, -20), (1260, 66)), fill=0)
  body.putalpha(ImageChops.multiply(body.getchannel("A"), keep.filter(ImageFilter.GaussianBlur(1.2))))
  body.save(OUT / "front_body.png", optimize=True)
  rim(body, 5, 0.9).save(OUT / "front_rim.png", optimize=True)

  def drl(d):
    d.line(p((682, 598), (790, 590), (868, 574), (908, 548), (985, 520)), fill=255, width=5, joint="curve")
    d.line(p((62, 556), (90, 583), (132, 600)), fill=255, width=5, joint="curve")
  glow(size, drl, (225, 238, 255)).save(OUT / "front_drl.png", optimize=True)

  def lamp(d):
    d.ellipse(p((772, 662), (900, 752)), fill=255)
    d.ellipse(p((8, 662), (44, 742)), fill=150)
  glow(size, lamp, (255, 246, 228), ((3, 0.8), (14, 0.9), (30, 0.9))).save(OUT / "front_lamp.png", optimize=True)


def bake_rear():
  # The road scene shows the car small: half the photo size is enough on both screens.
  size = (450, 541)
  body = Image.open(SRC / "trailblazer_vehicle.png").convert("RGBA").resize(size, Image.Resampling.LANCZOS)
  body.save(OUT / "rear_body.png", optimize=True)
  rim(body, 5, 0.8).save(OUT / "rear_rim.png", optimize=True)
  lamp = Image.open(SRC / "trailblazer_lamp_brake.png").convert("RGBA")
  lamp.paste((0, 0, 0, 0), (680, 860, 790, 940))  # the red RS badge is not a lamp
  lamp.resize(size, Image.Resampling.LANCZOS).save(OUT / "rear_lamp.png", optimize=True)


def bake_beam():
  # Headlight pool on the road: two cones opening away from the car (bottom) and fading with distance.
  w, h = 768, 384
  m = Image.new("L", (w, h), 0)
  for x in (318, 450):
    cone = Image.new("L", (w, h), 0)
    ImageDraw.Draw(cone).polygon([(x - 26, h - 30), (x + 26, h - 30), (x + 150, 30), (x - 150, 30)], fill=150)
    m = ImageChops.add(m, cone)
  m = m.filter(ImageFilter.GaussianBlur(24))
  m = ImageChops.multiply(m, Image.linear_gradient("L").resize((w, h)).point(lambda v: min(255, v * 2)))
  border = Image.new("L", (w, h), 0)
  ImageDraw.Draw(border).rectangle((40, 0, w - 40, h - 40), fill=255)
  m = ImageChops.multiply(m, border.filter(ImageFilter.GaussianBlur(14)))
  layer = Image.new("RGBA", (w, h), (214, 228, 255, 0))
  layer.putalpha(m)
  layer.save(OUT / "beam.png", optimize=True)


if __name__ == "__main__":
  OUT.mkdir(parents=True, exist_ok=True)
  bake_front()
  bake_rear()
  bake_beam()
