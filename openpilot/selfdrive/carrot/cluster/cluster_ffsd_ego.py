"""Our car as a model for the FFSD cluster (ClusterHudDisplayMode 5): reads the mesh that the web's FFSD mode has too. No raylib
here; cluster_ffsd_draw.py draws it.

The file: b"HLM1", the header's length (uint32), the header (JSON) and the parts' arrays. Its axes are ahead, left and up from
the middle of the car on the road; here a corner is (right, up, ahead), as the clay models' are.

What it looks like is in two pictures beside it: the "skin", with the light and the shade on it, and the "glow" of its lamps when
they are fully on, to be added over it. An older file has no pictures but a colour for each part, which is lit here (shade()).
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

import numpy as np

MESH = Path(__file__).resolve().parents[1] / "web" / "assets" / "pretty" / "ego_traverse_mesh.bin"
SIDES = {"left": 0, "brake": 1, "right": 2}           # which of the lamps' levels a part has (cluster_layout2 ego_lamps)
HEAD = 3                                              # and the headlamps, which only a model with pictures has apart
NIGHT = 0.86                                          # the skin is as bright as by day
SUN = np.array([-0.24, 0.90, -0.36], np.float32)      # where the light comes from: above, behind us and a little to the left
SUN /= np.linalg.norm(SUN)
SKY, UP, SUNNY, SHINE, RIM = 0.74, 0.08, 0.15, 0.08, 0.05
SHADE, SHADE_LIGHT = 0.55, 0.45                       # what is left where it sees no sky, and from how much of it on there is all
LOW, LOW_M = 0.80, (0.25, 1.05)                       # and near the road
LIT = np.array([1.0, 0.035, 0.03], np.float32)        # a lamp's own light


@dataclass(slots=True)
class Part:
  """Corners that are lit alike: all of the car but its lamps, or one lamp."""
  points: np.ndarray      # n x 3, m
  normals: np.ndarray
  color: np.ndarray       # n x 3, linear
  gloss: np.ndarray       # n
  light: np.ndarray       # n, how much light comes there
  faces: np.ndarray       # 3 m, uint16
  lamp: int | None = None
  places: np.ndarray | None = None      # n x 2, 0..1 in the pictures; there is no colour and no light then


@dataclass(slots=True)
class Model:
  parts: list[Part]       # the car's body first, then its lamps
  skin: Path | None = None
  glow: Path | None = None


def soft(v: np.ndarray, lo: float, hi: float) -> np.ndarray:
  t = np.clip((v - lo) / (hi - lo), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def open_to(sky: np.ndarray, up: np.ndarray) -> np.ndarray:
  """How much light comes to a corner: a little less where it sees less of the sky, and towards the road. The file has it for
  the corners of large faces, where as it is it would leave dark blotches on a white car."""
  return (SHADE + (1.0 - SHADE) * soft(sky, 0.0, SHADE_LIGHT)) * (LOW + (1.0 - LOW) * soft(up, *LOW_M))


def read(path: Path = MESH) -> Model:
  """An error if the file is not there or not sound."""
  data = path.read_bytes()
  if data[:4] != b"HLM1":
    raise ValueError("not a mesh")
  size = int(np.frombuffer(data, "<u4", 1, 4)[0])
  head, rest = json.loads(data[8:8 + size]), data[8 + size:]
  pictures = [path.with_name(Path(head[name]).name) for name in ("skin", "glow") if head.get(name)]
  skinned = len(pictures) == 2
  body, lamps = [], []
  for p in head["parts"]:
    n = int(p["vertices"])
    turn = np.array([[0, 0, 1], [-1, 0, 0], [0, 1, 0]], np.float32)      # ahead, left, up -> right, up, ahead
    points = np.frombuffer(rest, "<i2", 4 * n, p["pos"]).reshape(-1, 4)[:, :3].astype(np.float32) * float(head["unit"]) @ turn
    normals = np.frombuffer(rest, np.int8, 4 * n, p["nrm"]).reshape(-1, 4)[:, :3].astype(np.float32) / 127.0 @ turn
    faces = np.frombuffer(rest, "<u2", 3 * int(p["triangles"]), p["idx"])
    if len(faces) and int(faces.max()) >= n:
      raise ValueError("a face without its corner")
    if skinned:
      nothing = np.zeros(n, np.float32)
      gloss = np.frombuffer(rest, np.uint8, n, p["shine"]).astype(np.float32) / 255.0 if "shine" in p else nothing
      part = Part(points, normals, np.zeros((n, 3), np.float32), gloss, nothing, faces, HEAD if p["lamp"] == "head" else SIDES.get(p["lamp"]),
                  np.frombuffer(rest, "<u2", 2 * n, p["uv"]).reshape(-1, 2).astype(np.float32) / 65535.0)
    else:
      part = Part(points, normals, np.tile(np.asarray(p["color"], np.float32) ** 2.2, (n, 1)), np.full(n, p["gloss"], np.float32),
                  open_to(np.frombuffer(rest, np.uint8, n, p["light"]).astype(np.float32) / 255.0, points[:, 1]), faces, SIDES.get(p["lamp"]))
    (body if part.lamp is None else lamps).append(part)
  first = np.cumsum([0, *(len(p.points) for p in body)])
  if first[-1] > 65535:
    raise ValueError("too many corners")
  whole = Part(*(np.concatenate([getattr(p, name) for p in body]) for name in ("points", "normals", "color", "gloss", "light")),
               np.concatenate([p.faces + at for p, at in zip(body, first, strict=False)]).astype(np.uint16),
               places=np.concatenate([p.places for p in body]) if skinned else None)
  return Model([whole, *lamps], *(pictures if skinned else ()))


def shade(part: Part, eye: np.ndarray, level: float = 0.0) -> np.ndarray:
  """n x 4 uint8 as it is seen from eye (right, up, ahead of the car's middle, m). level: how bright the lamp is, 0..1."""
  look = np.asarray(eye, np.float32) - part.points
  look /= np.sqrt(np.einsum("ij,ij->i", look, look))[:, None]
  n = part.normals
  facing = np.einsum("ij,ij->i", n, look)
  diffuse = part.light * (SKY + UP * n[:, 1] + SUNNY * np.maximum(n @ SUN, 0.0))
  # a wide sky in the paint and the glass: a small bright spot would jump from corner to corner
  shine = soft(2.0 * facing * n[:, 1] - look[:, 1], -0.2, 1.0)
  rim = (1.0 - np.maximum(facing, 0.0)) ** 4
  rgb = part.color * diffuse[:, None] + (part.gloss * part.light * (SHINE * shine + RIM * rim))[:, None]
  if level > 0.0:
    rgb = rgb + LIT * float(level)
  out = np.full((len(n), 4), 255, np.uint8)
  out[:, :3] = np.clip(rgb, 0.0, 1.0) ** (1.0 / 2.2) * 255.0
  return out


# --- a model with pictures: on the GPU ---------------------------------------------------------------------------------
SKIN_VERTEX = """
attribute vec3 vertexPosition;
attribute vec3 vertexNormal;
attribute vec2 vertexTexCoord;
attribute vec4 vertexColor;
uniform mat4 mvp;
uniform float over;
varying vec3 place;
varying vec3 normal;
varying vec2 spot;
varying float gloss;
void main() {
    place = vertexPosition + vertexNormal * over;
    normal = vertexNormal;
    spot = vertexTexCoord;
    gloss = vertexColor.r;
    gl_Position = mvp * vec4(place, 1.0);
}
"""
SKIN_FRAGMENT = f"""
#ifdef GL_ES
precision highp float;
#endif
varying vec3 place;
varying vec3 normal;
varying vec2 spot;
varying float gloss;
uniform sampler2D texture0;
uniform vec3 eye;
uniform float level;
void main() {{
    vec3 look = normalize(eye - place);
    vec3 n = normalize(normal);
    float facing = dot(n, look);
    float sky = smoothstep(-0.2, 1.0, 2.0 * facing * n.y - look.y);
    float rim = pow(1.0 - clamp(facing, 0.0, 1.0), 4.0);
    vec3 c = pow(texture2D(texture0, spot).rgb, vec3(2.2)) + gloss * ({SHINE} * sky + {RIM} * rim);
    gl_FragColor = vec4(level * pow(c, vec3(1.0 / 2.2)), 1.0);
}}
"""
