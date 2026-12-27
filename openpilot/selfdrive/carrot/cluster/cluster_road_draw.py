"""Draws the custom cluster's road (cluster_road.py) with what is painted on it and its traffic light (cluster_roadmarks.py),
mixed into ClusterUiRenderer. Only ClusterHudDisplayMode 3 comes here: layout 2, and mode 4 while it has no picture, keep
cluster_layout2_draw._l2_scene.

All flat things go to the GPU in a few calls (cluster_ar_draw.Canvas). The road users are clay models: their corners stay on
the GPU and the projection does the rest. The panel's render target has no depth buffer, so a model's faces are put in order,
the far ones first, once for each direction that it is seen from.
"""
from __future__ import annotations

import math
import traceback
from pathlib import Path

import numpy as np
import pyray as rl

try:
  import cluster_layout2 as L2
  import cluster_layout2_draw as L2D
  import cluster_layout3 as L3
  import cluster_road as R
  from cluster_ar_draw import Canvas
  from cluster_roadmarks import STRANDS, RoadMarksView, SignalView, without
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster import cluster_layout2 as L2
  from openpilot.selfdrive.carrot.cluster import cluster_layout2_draw as L2D
  from openpilot.selfdrive.carrot.cluster import cluster_layout3 as L3
  from openpilot.selfdrive.carrot.cluster import cluster_road as R
  from openpilot.selfdrive.carrot.cluster.cluster_ar_draw import Canvas
  from openpilot.selfdrive.carrot.cluster.cluster_roadmarks import STRANDS, RoadMarksView, SignalView, without

CLAY = Path(__file__).resolve().parent / "assets" / "clay_vehicles.npz"
CLAY_LENGTH_M = {"car": 4.12, "truck": 5.01, "moto": 2.0, "ped": 0.3}
TURN_STEP_DEG = 12           # one order of faces for this much of turning
COVER_CELL_M = 0.11
MARKS_FAR_FADE = (30.0, 74.0)
SOFT_PX = 0.75
RETRY_S = 10.0


def uncovered(places: np.ndarray, look: np.ndarray, right: np.ndarray) -> np.ndarray:
  """Which of a model's faces nothing covers from there, on a coarse grid and in doubt kept: a half transparent car, coming or
  going, must not show what is inside it."""
  up = np.cross(look, right)
  across, high, deep = places @ right, places @ up, places @ look
  col = ((across - across.min()) / COVER_CELL_M).astype(int) + 1
  row = ((high - high.min()) / COVER_CELL_M).astype(int) + 1
  first = np.full((row.max() + 2, col.max() + 2), np.inf)
  np.minimum.at(first, (row, col), deep)
  around = np.full_like(first, -np.inf)
  for i in (-1, 0, 1):
    for j in (-1, 0, 1):
      around[1:-1, 1:-1] = np.maximum(around[1:-1, 1:-1], first[1 + i:first.shape[0] - 1 + i, 1 + j:first.shape[1] - 1 + j])
  return deep <= around[row, col] + 0.10


class ClayModels:
  """The road users' models; one is made ready when it is first seen from a direction."""

  def __init__(self) -> None:
    with np.load(CLAY) as f:
      self.data = {name: f[name] for name in f.files}
    self.kinds = {name.split("_")[0] for name in self.data}
    self.meshes: dict[tuple[str, int], object] = {}
    self.material = None

  def _mesh(self, kind: str, turn: int):
    held = self.meshes.get((kind, turn))
    if held is None:
      held = self.meshes[(kind, turn)] = self._make(kind, math.radians(turn * TURN_STEP_DEG))
    return held

  def _faces(self, kind: str, points: np.ndarray, turn: float) -> np.ndarray:
    """The triangles that can be seen from there, the furthest first."""
    quads = self.data[f"{kind}_quads"].astype(int)
    a, b, c, d = (points[quads[:, i]] for i in range(4))
    normal = np.cross(c - a, d - b)
    middle = points[quads].mean(axis=1)
    half = math.radians(TURN_STEP_DEG * 0.5 + 3.0)
    seen = np.zeros(len(quads), bool)
    for around in (-half, 0.0, half):
      for down in (0.05, 0.28, 0.55):
        s, c = math.sin(turn + around), math.cos(turn + around)
        look = np.array([s * math.cos(down), -math.sin(down), c * math.cos(down)])
        seen |= (normal @ look < 0.0) & uncovered(middle, look, np.array([c, 0.0, -s]))
    quads = quads[seen]
    look = np.array([math.sin(turn), -0.36, math.cos(turn)])
    order = np.argsort(-(points[quads].mean(axis=1) @ look), kind="stable")
    return quads[order][:, [0, 1, 2, 0, 2, 3]].reshape(-1).astype(np.uint16)

  def _make(self, kind: str, turn: float):
    points = (self.data[f"{kind}_points"].astype(np.float32) * (float(self.data[f"{kind}_scale"]) / 32767.0)).astype(np.float32)
    faces = self._faces(kind, points, turn)
    color = np.full((len(points), 4), 255, np.uint8)
    color[:, :3] = self.data[f"{kind}_light"][:, None]
    ffi, mesh = rl.ffi, rl.Mesh()
    mesh.vertexCount, mesh.triangleCount = len(points), len(faces) // 3
    for field, kind_of, values in (("vertices", "float *", points), ("colors", "unsigned char *", color), ("indices", "unsigned short *", faces)):
      memory = rl.mem_alloc(values.nbytes)
      ffi.memmove(memory, ffi.from_buffer(np.ascontiguousarray(values)), values.nbytes)
      setattr(mesh, field, ffi.cast(kind_of, memory))
    held = ffi.new("Mesh *", mesh)
    rl.upload_mesh(held, False)
    return held

  def draw(self, kind: str, x: float, y: float, right: float, ahead: float, color, alpha: float, by_front: bool) -> None:
    if kind not in self.kinds:
      kind = "car"
    if self.material is None:
      self.material = rl.load_material_default()
    # where we look at it from, as the model sees it
    seen = math.atan2(y, x - R.EYE_X) - math.atan2(right, ahead)
    turn = round(math.degrees((seen + math.pi) % (2.0 * math.pi) - math.pi) / TURN_STEP_DEG)
    held = self._mesh(kind, turn)
    self.material.maps[0].color = rl.Color(*(int(v) for v in color), int(round(255 * alpha)))
    back = CLAY_LENGTH_M[kind] if by_front else 0.0
    rl.rl_disable_backface_culling()
    try:
      rl.draw_mesh(held[0], self.material, rl.Matrix(*R.model_matrix(x, y, right, ahead, R.CAR_SCALE, back)))
    finally:
      rl.rl_enable_backface_culling()

  def close(self) -> None:
    for held in self.meshes.values():
      rl.unload_mesh(held[0])
    self.meshes.clear()
    if self.material is not None:
      rl.unload_material(self.material)
      self.material = None


class RoadDrawMixin:
  def _road_scene_safe(self, state, view) -> bool:
    """False: it could not be drawn, and layout 2's road is to be drawn for a while instead."""
    now = self._l2_now()
    if now < self.__dict__.get("_road_off_until", -math.inf):
      return False
    self.__dict__["_road_l3_view"] = view
    try:
      self._road_scene(state)
    except Exception:
      print(f"Custom cluster road failed, drawing the old one for {RETRY_S:.0f} s:\n{traceback.format_exc()}", flush=True)
      self._close_road()
      self.__dict__["_road_off_until"] = now + RETRY_S
      return False
    return True

  def _road_scene(self, state) -> None:
    """The whole drawn road, in panel coordinates."""
    view, now = self._l2_view, self._l2_now()
    canvas = self.__dict__.get("_road_canvas")
    if canvas is None:
      canvas = self.__dict__["_road_canvas"] = Canvas()
      self.__dict__["_road_marks"] = RoadMarksView()
    marks: RoadMarksView = self.__dict__["_road_marks"]
    before = self.__dict__.get("_road_last")
    self.__dict__["_road_last"] = now
    dt = 0.0 if before is None or not 0.0 <= now - before <= 1.0 else now - before
    painted = marks.update(state, now)
    light = marks.light(state, view.path or state.model_path, now, dt)

    lamps = self._l2_exterior_lamps(state)
    told = marks.road if painted else 0.0
    middle = R.Middle(marks.middle()) if told > 0.0 else None
    gaps = marks.open_now() if painted else []
    solid, dashed = R.cut_up(without([(R.NEAR_M, R.FAR_M, 1.0)], gaps)), R.cut_up(without(R.dash_runs(view.travel_m), gaps))
    if told < 1.0:
      self._road_ground(canvas, view, state, 1.0 - told)
    if middle is not None:
      self._road_told_ground(canvas, middle, marks, told)
    if lamps >= 2:
      canvas.grid(*R.beams(lamps))
    if told < 1.0:
      self._road_lines(canvas, view, solid, dashed, 1.0 - told)
    if middle is not None:
      self._road_told_lines(canvas, middle, marks, solid, dashed, told)
    under = self._road_shapes(canvas, marks, marks.paint, R.Way(view.path) if view.path_opacity > 0.0 and len(view.path) > 1 else None) if painted else None
    self._road_path(canvas, view, dt, state)
    if under is not None:
      canvas.add(under)
    self._road_things(canvas, state, view, light, marks if painted else None)
    if painted and marks.strip.alpha > 0.0:
      self._road_lane_strip(canvas, marks.strip)

  def _road_lane_strip(self, canvas, strip) -> None:
    """Under our car: a field for each lane of our way, ours filled, and which one it is in words."""
    a = strip.alpha
    size, gap = 15.0, 9.0
    word_w = [self._l3_measure(word, size, "semibold")[0] for word in strip.words]
    text_w = word_w[0] + (word_w[1] - word_w[0]) * strip.turn if strip.words[0] else word_w[1]
    pitch, field, h = 17.0, 14.0, 8.0
    fields_w = sum(strip.fields) * pitch - (pitch - field)
    width = fields_w + gap + text_w
    x0, cy = R.CENTER_X - width * 0.5, R.LANES_Y
    back, plain, words = (6, 9, 15), (98, 104, 114), (226, 229, 234)
    canvas.add(R.box(x0 + width * 0.5, cy, width + 18.0, 22.0, 11.0, back, 0.75 * a))
    x = x0
    for i, shown in enumerate(strip.fields):
      if shown > 0.02:
        mine = max(0.0, 1.0 - abs(strip.place - i))
        color = [p + (q - p) * mine for p, q in zip(plain, R.PATH, strict=True)]
        canvas.add(R.box(x + field * shown * 0.5, cy, field * shown, h, 2.4 * shown, color, a * shown))
      x += pitch * shown
    canvas.draw()
    tx = x0 + fields_w + gap
    for word, seen in zip(strip.words, (1.0 - strip.turn, strip.turn), strict=True):
      if word and seen > 0.0:
        self._l3_text(word, tx, cy, size, (*words, int(255 * a * seen)), "semibold", anchor="left")

  # --- the ground: as the message has the road, or without one from the model's own lines and edges ------------------
  def _road_told_ground(self, canvas, middle, marks, amount: float) -> None:
    width, fade = marks.width, R.GRID_FADE * R.ROAD_ALPHA * amount
    sides, edges = [], []
    for place, out in zip(marks.sides, (-1.0, 1.0), strict=True):
      line = marks.lines.get(round(place))
      edge = line.edge * line.seen if line is not None else 0.0
      sides.append((middle.side((place - 0.5) * width + out * R.EDGE_OUT_M * edge), out, edge))
    left, right = sides[0][0], sides[1][0]
    canvas.grid(*R.surface(left, right, R.ROAD, fade))
    for y, out, edge in sides:
      if edge < 1.0:
        canvas.grid(*R.band(y[:, None] + out * np.array([0.0, R.OPEN_SIDE_M]), R.ROAD, fade[:, None] * (1.0 - edge) * np.array([1.0, 0.0])))
    for place, line in marks.lines.items():
      if line.edge > 0.0:
        edges.append(((place - 0.5) * width, 1.0 if place > 0 else -1.0, line.edge * line.seen * line.alpha * amount))
    if edges:
      canvas.grid(*R.road_edges(middle, edges))

  def _road_told_lines(self, canvas, middle, marks, solid, dashed, amount: float) -> None:
    strands = []
    for place, line in marks.lines.items():
      at, alpha = (place - 0.5) * marks.width, line.seen * line.alpha * amount * R.LINE_ALPHA
      whole = sum(line.colors.values())
      color = [sum(R.PAINT[name][i] * share for name, share in line.colors.items()) / whole for i in range(3)]
      for style, share in line.styles.items():
        strands += [(at + off * R.DOUBLE_M, dashes, color, alpha * share) for off, dashes in STRANDS[style]]
    for points, tint in R.road_lines(middle, strands, solid, dashed):
      canvas.grid(points, tint)

  def _road_ground(self, canvas, view, state, amount: float) -> None:
    left, right, seen = R.road_sides(view, state)
    fade = R.GRID_FADE * amount
    canvas.grid(*R.surface(left, right, R.ROAD, fade * R.ROAD_ALPHA))
    if seen:
      opacity = max((o for _points, o in view.edges), default=0.0)
      for edge, out in ((left, -1.0), (right, 1.0)):
        canvas.grid(*R.band(edge[:, None] + out * R.EDGE_ACROSS, R.EDGE, opacity * R.EDGE_ALPHA * fade[:, None] * R.EDGE_LIGHT))

  def _road_lines(self, canvas, view, solid, dashed, amount: float) -> None:
    for dashes, runs in ((False, solid), (True, dashed)):
      mine = [(R.Way(points), opacity) for points, style, opacity in view.lanes if (style in ("dashed", "dash", "broken")) == dashes and opacity > 0.0]
      for x, seen in runs if mine else ():
        y = np.concatenate([way.at(x) for way, _opacity in mine])
        alpha = np.concatenate([seen * opacity for _way, opacity in mine]) * (R.LINE_ALPHA * amount)
        canvas.grid(*R.ribbon(np.tile(x, (len(mine), 1)), y, np.array([R.PAINT["white"]], float), np.broadcast_to(alpha[:, None], y.shape)))

  def _road_shapes(self, canvas, marks, layer, way) -> tuple[np.ndarray, np.ndarray] | None:
    """All marks in one go: the surfaces, and their soft edges a little outside. way: the one we are going to drive, drawn over
    them. What of them lies there comes back, to show through it."""
    if layer is None or not len(layer.shapes.points):
      return None
    shapes = layer.shapes
    world = shapes.points + layer.off[shapes.owner]
    place = marks.now.seen(world)
    x = np.maximum(place[:, 0], R.EYE_X + 4.0)
    p = R.project(x, place[:, 1])
    edge = p[:shapes.edge]
    d = edge[shapes.after] - edge[shapes.before]
    size = np.maximum(np.hypot(d[:, 0], d[:, 1]), 1e-6)
    away = np.stack([d[:, 1], -d[:, 0]], axis=1) * (shapes.side * SOFT_PX / size)[:, None]
    base = np.array([paint_color(m) for m in layer.marks], float)
    alpha = marks.amount * layer.shown[shapes.owner] * base[shapes.owner, 3]
    alpha *= (1.0 - R.smooth(x, *MARKS_FAR_FADE)) * R.side_fade(p[:, 0])
    colors = np.empty((len(p), 4))
    colors[:, :3] = base[shapes.owner, :3]
    colors[:, 3] = alpha * 255.0
    rim = colors[:shapes.edge].copy()
    rim[:, 3] = 0.0
    points = np.concatenate([p, edge + away])
    paint = np.concatenate([colors, rim])
    # Shapes.index counts the pushed out points from the end of all points
    canvas.add((points[shapes.index], paint[shapes.index]))
    if way is None:
      return None
    near = np.abs(way.at(place[:, 0]) - place[:, 1]) < R.PATH_HALF_M + 0.1
    if not near.any():
      return None
    index = shapes.index.reshape(-1, 3)
    index = index[np.concatenate([near, near[:shapes.edge]])[index].any(axis=1)].reshape(-1)
    return points[index], paint[index] * (1.0, 1.0, 1.0, R.MARK_UNDER)

  def _road_path(self, canvas, view, dt: float, state) -> None:
    if view.path_opacity <= 0.0 or len(view.path) < 2:
      self.__dict__.pop("_road_path_end", None)
      return
    way = state.model_path
    wanted = min(R.PATH_MAX_M, max(R.PATH_MIN_M, way[-1].forward_m)) if way else R.PATH_MIN_M
    lead = view.lead
    if lead is not None and abs(lead.lateral_m) < 1.8:
      wanted = min(wanted, max(R.PATH_MIN_M, lead.forward_m + R.FRONT_M + 1.0))    # it ends under the car we follow
    end = self.__dict__.get("_road_path_end")
    end = self.__dict__["_road_path_end"] = wanted if end is None else end + (wanted - end) * L2.ease(dt, 0.35)
    canvas.grid(*R.path_strip(R.Way(view.path), end, view.path_opacity))

  # --- what stands on the road -------------------------------------------------------------------------------------
  def _road_things(self, canvas, state, view, light: SignalView | None, marks) -> None:
    pal = L2.layout2_palette(True)
    things = []
    shadows, glows = [], []
    lanes = [R.Way(points) for points, _style, _opacity in view.lanes] if any(abs(car.heading_deg) >= L2.HEADING_MAX_DEG - 0.1 for car in view.cars) else []
    for car in view.cars:
      x = R.car_place(car.forward_m, car.lateral_m)
      right, ahead = R.car_direction(car, lanes)
      alpha, near = car.opacity, float(R.side_fade(R.project(x, car.lateral_m)[0])) * float(R.far_fade(x) ** 0.5)
      if alpha * near <= 0.004:
        continue
      kind = car.kind if car.kind in CLAY_LENGTH_M else "car"
      half = L2.KIND_SIZE_M.get(kind, L2.KIND_SIZE_M["car"])[0] * 0.5 * R.CAR_SCALE
      length = CLAY_LENGTH_M[kind] * R.CAR_SCALE * 0.5
      middle = (x + abs(ahead) * length, car.lateral_m + (right if not car.oncoming else -right) * length, right, ahead, half, length)
      shadows.append((*middle, alpha * near))
      if car.glow > 0.0:
        glows.append((*middle, alpha * near * car.glow))
      things.append((x, "car", (car, kind, right, ahead, alpha, near)))
    if glows:
      canvas.grid(*R.shadow_rings(glows, 0.62, pal.bsm[:3], 1.75))
    ego_middle = ((R.REAR_M + R.FRONT_M) * 0.5, 0.0, 0.0, 1.0, 0.98 * R.EGO_SCALE, 2.5)
    canvas.grid(*R.shadow_rings([*shadows, (*ego_middle, 1.0)], R.SHADOW))
    things.append((R.REAR_M, "ego", None))
    if light is not None:
      things.append((light.forward, "light", light))
    posts = marks.posts if marks is not None else None
    if posts is not None:
      place, alpha = R.post_order(marks)
      seen = np.flatnonzero(alpha > 0.01)
      seen = seen[np.argsort(-place[seen, 0], kind="stable")]
      if len(seen):
        # their feet's shadows, then the posts themselves in runs between what else stands on the road
        canvas.add(R.post_shadows(place[seen], alpha[seen]))
        where = place[seen, 0]
        points, colors = R.post_shapes(place[seen], posts.height[seen], posts.striped[seen], alpha[seen])
        others = sorted((x for x, _name, _thing in things), reverse=True)
        ends = [int(np.searchsorted(-where, -x)) for x in others]
        first = 0
        for x, end in zip([*others, -1e3], [*ends, len(seen)], strict=True):
          if end > first:
            things.append((max(float(where[end - 1]), x + 1e-3), "posts", (points[first:end], colors[first:end])))
          first = max(first, end)
    clay = self.__dict__.get("_road_clay")
    if clay is None:
      clay = self.__dict__["_road_clay"] = ClayModels()
    k = R.FOCAL / R.EGO_BEHIND_M * R.EGO_SCALE       # our car's own contact shadow, and the red of its lamps on the road
    canvas.glow(R.CENTER_X, R.EGO_Y - 1.0, k * 1.10, 5.0, ((0.0, (0, 0, 0, 205)), (1.0, (0, 0, 0, 0))))
    lamps = self._l2_ego_lamp_levels(state, view)
    spill = L2D.EGO_LAMP_SPILL * max(lamps[0], lamps[2])
    if spill > 0.0:
      canvas.glow(R.CENTER_X, R.EGO_Y + k * 0.11, k * 1.3, k * 0.24, ((0.0, (*L2D.TAIL_LIGHT[:3], int(255 * spill))), (1.0, (*L2D.TAIL_LIGHT[:3], 0))))
    canvas.draw()
    rl.rl_draw_render_batch_active()
    for _x, name, thing in sorted(things, key=lambda item: -item[0]):
      if name == "car":
        car, kind, right, ahead, alpha, near = thing
        # towards the dark around the road it gets dark, not transparent: one would see into it
        clay.draw(kind, _x, car.lateral_m, right, ahead, [v * near for v in (R.LEAD if car.lead else R.CAR)], alpha * min(1.0, near * 5.0), car.oncoming)
      elif name == "light":
        self._road_light(canvas, thing, view)
      elif name == "posts":
        canvas.grid(*thing)
        canvas.draw()
      else:
        self._road_ego(state, clay, lamps)

  def _road_ego(self, state, clay, lamps) -> None:
    sprites = self._road_ego_picture(state.ego_model)
    if sprites is None:
      clay.draw("car", R.REAR_M, 0.0, 0.0, 1.0, (255, 255, 255), 1.0, False)
      for side, level in ((-1.0, lamps[0]), (1.0, lamps[2])):
        if level > 0.0:
          x, y = R.project(R.REAR_M, side * 0.66, 0.86)
          rl.draw_ellipse(int(x), int(y), 7.0, 2.4, rl.Color(255, 50, 44, int(255 * min(1.0, level))))
      return
    # layout 2's picture of our car, from its place and size there to ours
    size = R.FOCAL / R.EGO_BEHIND_M * R.EGO_SCALE / (L2.FOCAL / L2.EGO_DEPTH * L2.EGO_SPRITE_SCALE)
    _x, ground = L2.project_depth(0.0, L2.EGO_DEPTH)
    held = self.__dict__.get("_l2_sprites_now")
    self._l2_sprites_now = sprites
    rl.rl_push_matrix()
    rl.rl_translatef(R.CENTER_X, R.EGO_Y, 0.0)
    rl.rl_scalef(size, size, 1.0)
    rl.rl_translatef(-L2.SCENE_CENTER_X, -ground, 0.0)
    try:
      self._l2_sprite(0.0, L2.EGO_DEPTH, L2D.EGO_PAINT, 1.0, lamps=True, kind=L2.EGO_SPRITE_KIND, levels=lamps)
    finally:
      rl.rl_pop_matrix()
      self._l2_sprites_now = held

  def _road_ego_picture(self, model: str):
    """({"ego": frames}, textures) of our car alone: the other pictures of layout 2 are not needed here. None: no picture."""
    held = self.__dict__.get("_road_ego_held")
    if held is not None and held[0] == model:
      return held[1]
    self._close_road_ego()
    sprites = atlas = None
    try:
      frames = L2.load_ego_meta(model=model)
      if frames:
        loaded, atlas = L2D._l2_sprite_atlas(frames.values(), lamps_required=False)
        sprites = ({L2.EGO_SPRITE_KIND: frames}, loaded)
    except Exception as exc:
      print(f"Custom cluster: our car's picture is unavailable: {exc}")
    self.__dict__["_road_ego_held"] = (model, sprites, atlas)
    return sprites

  def _road_light(self, canvas, light: SignalView, view) -> None:
    """A Korean traffic light: red, yellow and green side by side."""
    a = light.alpha
    cx, cy, w = R.signal_box(light.forward, light.lateral, 117.0, L3.NEXT_TAB_W * 0.5 * self._road_next_turn())
    h, r = w * 0.37, w * 0.125
    deep = max(1.5, w * 0.05)
    # its body: the back a little higher and further off, then the face with a light upper edge
    canvas.add(R.box(cx, cy - deep, w - deep * 1.2, h, h * 0.30, (30, 32, 36), a))
    canvas.add(R.box(cx, cy, w, h, h * 0.30, (52, 55, 61), a))
    canvas.add(R.box(cx, cy + 0.1, w - 1.6, h - 1.7, h * 0.27, (20, 21, 24), a))
    for i, lamp in enumerate(R.LAMPS):
      x, on = cx + (i - 1) * w * 0.305, light.lamps[i]
      dim = tuple(v * 0.16 + 14 for v in lamp)
      canvas.glow(x, cy, r, r, ((0.0, (*dim, 255)), (0.86, (*dim, 255)), (1.0, (*dim, 0))), a)
      if on > 0.0:
        hot = tuple(v + (255 - v) * 0.45 for v in lamp)
        canvas.glow(x, cy, r * 3.1, r * 3.1, ((0.0, (*lamp, 150)), (0.34, (*lamp, 92)), (1.0, (*lamp, 0))), a * on)
        canvas.glow(x, cy, r, r, ((0.0, (*hot, 255)), (0.5, (*lamp, 255)), (0.88, (*lamp, 255)), (1.0, (*lamp, 0))), a * on)
      # the hood over it
      canvas.glow(x, cy - r * 0.2, r * 1.16, r * 1.08, ((0.80, (12, 13, 15, 0)), (0.9, (8, 9, 11, 235)), (1.0, (8, 9, 11, 0))), a, 188.0, 352.0)
    canvas.draw()
    if light.seconds > 0:
      self._l3_text(str(light.seconds), cx + w * 0.5 + 7.0, cy, 20.0, L3.with_alpha(L3.WHITE, a), "semibold_num", anchor="left")

  def _road_next_turn(self) -> float:
    """1 while the turn after the next one hangs under the turn pill."""
    guidance = getattr(self.__dict__.get("_road_l3_view"), "guidance", None)
    return self.__dict__["_road_l3_view"].nav if guidance is not None and L2.next_turn(guidance) is not None else 0.0

  # --- resources -----------------------------------------------------------------------------------------------------
  def _close_road_ego(self) -> None:
    held = self.__dict__.pop("_road_ego_held", None)
    if held is not None and held[2] is not None:
      rl.unload_texture(held[2])

  def _close_road(self) -> None:
    self._close_road_ego()
    for name in ("_road_canvas", "_road_clay"):
      held = self.__dict__.pop(name, None)
      if held is not None:
        held.close()
    for name in ("_road_marks", "_road_last", "_road_path_end", "_road_l3_view"):
      self.__dict__.pop(name, None)


def paint_color(mark) -> tuple[float, float, float, float]:
  return (*R.PAINT.get(mark.color, R.PAINT["white"]), R.MARK_ALPHA)
