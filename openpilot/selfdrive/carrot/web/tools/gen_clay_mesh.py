#!/usr/bin/env python3
"""The clay road users of the custom cluster as meshes for FFSD mode's 3D road (ffsd_road3d.js).

  python3 openpilot/selfdrive/carrot/web/tools/gen_clay_mesh.py
(needs numpy). Reads cluster/assets/clay_vehicles.npz, writes assets/pretty/clay_{car,truck,moto,ped}_mesh.bin in the same format
as ego_traverse_mesh.bin: 'HLM1', uint32 header length, JSON header, data. x ahead, y left, z up, from the middle of the road user
on the ground; a vertex has its place and one brightness (`light`), there are no normals.
"""
import json
import struct
from pathlib import Path

import numpy as np

WEB = Path(__file__).resolve().parents[1]
CLAY = WEB.parent / "cluster" / "assets" / "clay_vehicles.npz"
UNIT = 0.0002


def pack(kind, data):
  x, y, z = (data[f"{kind}_points"] * (float(data[f"{kind}_scale"]) / 32767.0)).T     # right, up, ahead of its rear
  points = np.stack([z - (z.min() + z.max()) / 2.0, -x, y], axis=1)
  quads = data[f"{kind}_quads"].astype(int)
  faces = np.concatenate([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
  a, b, c = (points[faces[:, i]] for i in range(3))
  if np.einsum("ij,ij->i", a, np.cross(b, c)).sum() < 0.0:       # its outside is where a triangle turns left
    faces = faces[:, ::-1]
  # triangles that share corners next to each other, for the graphics card's cache
  faces = faces[np.argsort(faces.min(axis=1), kind="stable")]
  parts, at = [], 0

  def add(array):
    nonlocal at
    raw = array.tobytes()
    raw += b"\0" * (-len(raw) % 4)
    parts.append(raw)
    at += len(raw)
    return at - len(raw)
  size = np.ptp(points, axis=0)
  header = {"unit": UNIT, "length": round(float(size[0]), 3), "width": round(float(size[1]), 3), "height": round(float(points[:, 2].max()), 3), "parts": [{
    "name": kind, "color": [1, 1, 1], "gloss": 0, "lamp": None, "vertices": len(points), "triangles": len(faces),
    "pos": add(np.hstack([np.round(points / UNIT), np.zeros((len(points), 1))]).astype("<i2")), "nrm": None,
    "light": add(data[f"{kind}_light"]), "idx": add(faces.astype("<u2"))}]}
  text = json.dumps(header, separators=(",", ":")).encode()
  text += b" " * (-len(text) % 4)
  return b"HLM1" + struct.pack("<I", len(text)) + text + b"".join(parts)


if __name__ == "__main__":
  with np.load(CLAY) as clay:
    for name in ("car", "truck", "moto", "ped"):
      out = WEB / "assets" / "pretty" / f"clay_{name}_mesh.bin"
      out.write_bytes(pack(name, clay))
      print(out.name, out.stat().st_size // 1024, "KB")
