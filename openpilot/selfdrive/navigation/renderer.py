"""Deterministic CPU rasterization of Protomaps roads and a supplied route.

Styled after the training map renderer: 1 m per pixel, the ego three quarters
down the frame, pure white roads whose casings are part of the stroke, bridges cutting over the roads beneath
them, a grey route and a white ego arrow.
"""
import math
from dataclasses import dataclass
from functools import lru_cache

import numpy as np

try:
  from openpilot.selfdrive.navigation._rasterizer import draw_segments as _native_draw_segments
except ImportError:
  _native_draw_segments = None

from openpilot.selfdrive.navigation.pmtiles import PMTiles
from openpilot.selfdrive.navigation.route import MAX_LATITUDE
from openpilot.selfdrive.navigation.vector_tile import Road, decode_roads

SIZE = 256
PANEL_W = 792  # HUD nav panel width (NAVI_LIVE_PANEL_W); the rectangular preview fills it
PANEL_H = 478  # HUD nav panel height (NAVI_LIVE_PANEL_H)
ZOOM = 15  # tile zoom; the style zoom is derived from METERS_PER_PIXEL
SAT_ZOOM = 17  # Esri imagery zoom; ~1 m per pixel near Seoul
SAT_TILE = 256  # Esri tiles are 256x256, matching the render size
METERS_PER_PIXEL = 1.0
FORWARD_OFFSET = 64.0  # the ego sits three quarters down the frame
EARTH_CIRCUMFERENCE = 40075016.68557849
BACKGROUND = 0
ROAD_INTENSITY = 255
ROUTE_INTENSITY = 128
ROUTE_WIDTH = 5.0  # pixels
CUT_WIDTH = 3.0  # black separator under a bridge, added to the road width
# Color preview (display only; the model map stays grayscale). Dark HUD look:
# a near-black blue-grey background, warm amber major roads, light grey
# minor roads, a cyan route and a white ego arrow.
COLOR_BACKGROUND = (10, 14, 20)
COLOR_OUTLINE = (0, 0, 0)  # dark outline under roads/route on bright imagery
COLOR_ROUTE = (0, 190, 255)  # cyan, distinct from every road color
COLOR_ARROW = (255, 255, 255)
# One color per road style, in STYLES order (MAJOR, MEDIUM, STREET, MINOR, TRACK).
COLOR_ROADS = (
  (255, 170, 0),    # MAJOR: warm amber (motorway, trunk, primary)
  (255, 196, 66),   # MEDIUM: lighter amber (secondary, tertiary)
  (230, 230, 230),  # STREET: near-white (residential, unclassified)
  (170, 170, 170),  # MINOR: light grey (service, driveway)
  (160, 150, 140),  # TRACK: grey-brown
)
MAX_ROAD_DISTANCE = 100.0  # meters from the ego to the nearest road centerline for a valid map
ARROW = np.array([(0, -9), (7, 7), (0, 3), (-7, 7)], dtype=np.float64)  # ego marker, pixels around the ego
ARROW_OUTLINE = 2.0  # pixels


def interpolate_width(zoom: float, *stops: float) -> float:
  """The style's exponential (base 1.5) interpolation between (zoom, width) stops, in screen pixels."""
  zooms, widths = stops[::2], stops[1::2]
  if zoom <= zooms[0]:
    return widths[0]
  if zoom >= zooms[-1]:
    return widths[-1]
  for low_zoom, low, high_zoom, high in zip(zooms, widths, zooms[1:], widths[1:], strict=False):
    if low_zoom <= zoom <= high_zoom:
      fraction = (1.5 ** (zoom - low_zoom) - 1) / (1.5 ** (high_zoom - low_zoom) - 1)
      return low + fraction * (high - low)
  raise ValueError("Unsorted width stops")


@dataclass(frozen=True)
class Style:
  interior: tuple[float, ...]  # (zoom, width, ...) stops
  casing: tuple[float, ...]  # one side, in pixels


# The training style's road classes. Casings are white there too, so they only widen the stroke.
MAJOR = Style((5, 0.75, 18, 32), (10, 1, 18, 2))  # motorway, trunk, primary
MEDIUM = Style((5, 0.1, 18, 26), (10, 0.75, 18, 2))  # secondary, tertiary
STREET = Style((12, 0.5, 14, 2, 18, 18), (12, 0.75, 20, 2))  # residential, unclassified, living streets, major links
MINOR = Style((14, 0.5, 18, 12), (12, 0.75, 20, 2))  # service roads and minor links
TRACK = Style((14, 1, 18, 12), (12, 0.75, 20, 2))
STYLES = (MAJOR, MEDIUM, STREET, MINOR, TRACK)


def road_style(road: Road) -> Style | None:
  """The style for a road, or None when hidden. Protomaps kind_detail is the underlying OSM highway type."""
  detail = road.detail
  if detail in ('platform', 'pier', 'raceway'):
    return None
  if detail in ('motorway', 'trunk', 'primary') or (not detail and road.kind == 'highway'):
    return MAJOR
  if detail in ('secondary', 'tertiary') or (not detail and road.kind == 'major_road'):
    return MEDIUM
  if detail == 'track':
    return TRACK
  if detail in ('secondary_link', 'tertiary_link', 'service', 'driveway', 'parking_aisle', 'alley') or (
    road.kind == 'other' and detail != 'living_street'):
    return MINOR
  return STREET


def road_level(road: Road) -> int:
  """Draw order: tunnels, then ground roads, then bridges, each cutting over the levels beneath."""
  return 1 if road.bridge else -1 if road.tunnel else 0


@dataclass(frozen=True)
class Position:
  latitude: float
  longitude: float
  bearing: float  # degrees clockwise from north

  def __post_init__(self):
    if not all(math.isfinite(v) for v in (self.latitude, self.longitude, self.bearing)):
      raise ValueError("Non-finite position")
    if abs(self.latitude) > MAX_LATITUDE or abs(self.longitude) > 180:
      raise ValueError("Position outside Web Mercator bounds")


@dataclass
class RenderResult:
  image: np.ndarray
  complete: bool  # every tile covering the view was present
  route_present: bool = False
  road_distance: float = math.inf  # meters from the ego to the nearest drawn road centerline

  @property
  def valid(self) -> bool:
    return self.complete and self.route_present and self.road_distance <= MAX_ROAD_DISTANCE


def mercator(coordinates: np.ndarray) -> np.ndarray:
  """Longitude/latitude -> normalized Web Mercator, x east / y south."""
  longitude, latitude = coordinates.T
  y = (1.0 - np.arcsinh(np.tan(np.deg2rad(latitude))) / np.pi) / 2.0
  return np.column_stack(((longitude + 180.0) / 360.0, y))


def project(points: np.ndarray, position: Position, width: int = SIZE, height: int = SIZE) -> np.ndarray:
  origin = mercator(np.array([[position.longitude, position.latitude]]))[0]
  delta = points - origin
  delta[:, 0] = (delta[:, 0] + 0.5) % 1.0 - 0.5  # wrap across the antimeridian
  delta *= EARTH_CIRCUMFERENCE * math.cos(math.radians(position.latitude))
  east, north = delta[:, 0], -delta[:, 1]
  angle = math.radians(position.bearing)
  right = east * math.cos(angle) - north * math.sin(angle)
  forward = east * math.sin(angle) + north * math.cos(angle)
  return np.column_stack((width / 2 + right / METERS_PER_PIXEL,
                          height / 2 - (forward - FORWARD_OFFSET) / METERS_PER_PIXEL))


def draw_segments(image: np.ndarray, starts: np.ndarray, ends: np.ndarray, radii: np.ndarray | float, intensity: int,
                  *, overlay: bool = False, caps: np.ndarray | None = None):
  if _native_draw_segments is None:
    return draw_segments_reference(image, starts, ends, radii, intensity, overlay=overlay, caps=caps)
  radii = np.ascontiguousarray(np.broadcast_to(np.asarray(radii, dtype=np.float64), (len(starts),)))
  round_caps = np.ones((len(starts), 2), dtype=np.uint8) if caps is None else np.ascontiguousarray(caps, dtype=np.uint8)
  _native_draw_segments(image, np.ascontiguousarray(starts, dtype=np.float64), np.ascontiguousarray(ends, dtype=np.float64),
                        radii, intensity, overlay, round_caps)


def draw_segments_reference(image: np.ndarray, starts: np.ndarray, ends: np.ndarray, radii: np.ndarray | float, intensity: int,
                  *, overlay: bool = False, caps: np.ndarray | None = None):
  """Strokes with round joins and one pixel of analytic edge antialiasing.

  caps is (segments, 2): whether each segment's start/end gets a round cap; without it every end is round.
  Max blending (the default) makes draw order irrelevant; overlay replaces the pixels beneath.
  """
  radii = np.broadcast_to(np.asarray(radii, dtype=np.float64), (len(starts),))
  reach = radii[:, None] + 1
  low = np.maximum(np.floor(np.minimum(starts, ends) - reach), 0).astype(int)
  high = np.minimum(np.ceil(np.maximum(starts, ends) + reach), [image.shape[1] - 1, image.shape[0] - 1]).astype(int)
  # Cull offscreen segments in one pass, then loop over plain Python floats.
  visible = np.flatnonzero((high >= low).all(axis=1))
  round_caps = np.ones((len(starts), 2), dtype=bool) if caps is None else caps
  for i, (sx, sy), (ex, ey), (x0, y0), (x1, y1), radius in zip(visible.tolist(), starts[visible].tolist(), ends[visible].tolist(),
                                                               low[visible].tolist(), high[visible].tolist(), radii[visible].tolist(),
                                                               strict=True):
    dx, dy = ex - sx, ey - sy
    px = np.arange(x0, x1 + 1) + (0.5 - sx)
    py = (np.arange(y0, y1 + 1) + (0.5 - sy))[:, None]
    along = (px * dx + py * dy) / max(dx * dx + dy * dy, 1e-12)
    t = np.clip(along, 0, 1)
    alpha = np.clip(radius + 0.5 - np.hypot(px - t * dx, py - t * dy), 0, 1)
    if not round_caps[i, 0]:
      alpha = alpha * (along >= 0)
    if not round_caps[i, 1]:
      alpha = alpha * (along <= 1)
    view = image[y0:y1 + 1, x0:x1 + 1]
    if overlay:
      view[:] = np.rint(view * (1 - alpha) + intensity * alpha).astype(np.uint8)
    else:
      np.maximum(view, np.rint(alpha * intensity).astype(np.uint8), out=view)


def draw_line(image: np.ndarray, points: np.ndarray, intensity: int, width: float, *, overlay: bool = False):
  draw_segments(image, points[:-1], points[1:], np.full(len(points) - 1, width / 2.0), intensity, overlay=overlay)


def draw_segments_color(image: np.ndarray, starts: np.ndarray, ends: np.ndarray, radii: np.ndarray | float,
                        color: tuple[int, int, int], *, overlay: bool = False, caps: np.ndarray | None = None):
  """Draw segments in RGB color on a (H, W, 3) uint8 image.

  The 2D rasterizer (native when compiled, reference otherwise) only draws a
  single intensity, so each channel is drawn separately on a contiguous copy
  of that channel. Max/overlay blending is preserved per channel, so the
  result matches drawing the color directly.
  """
  for c in range(3):
    channel = np.ascontiguousarray(image[:, :, c])
    draw_segments(channel, starts, ends, radii, int(color[c]), overlay=overlay, caps=caps)
    image[:, :, c] = channel


def draw_line_color(image: np.ndarray, points: np.ndarray, color: tuple[int, int, int], width: float, *,
                    overlay: bool = False):
  draw_segments_color(image, points[:-1], points[1:], np.full(len(points) - 1, width / 2.0), color, overlay=overlay)


def draw_vehicle(image: np.ndarray, center: np.ndarray):
  """The training ego marker: a white arrow with a black outline, drawn over everything else."""
  arrow = ARROW + center
  x0, y0 = np.maximum(np.floor(arrow.min(axis=0)) - 2, 0).astype(int)
  x1, y1 = np.minimum(np.ceil(arrow.max(axis=0)) + 2, [image.shape[1], image.shape[0]]).astype(int)
  if x1 <= x0 or y1 <= y0:
    return
  px, py = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
  inside = np.zeros(px.shape, dtype=bool)
  for a, b, c in ((arrow[0], arrow[1], arrow[2]), (arrow[0], arrow[2], arrow[3])):  # the concave arrow as two triangles
    sides = [(q[0] - p[0]) * (py - p[1]) - (q[1] - p[1]) * (px - p[0]) for p, q in ((a, b), (b, c), (c, a))]
    inside |= ((sides[0] >= 0) & (sides[1] >= 0) & (sides[2] >= 0)) | ((sides[0] <= 0) & (sides[1] <= 0) & (sides[2] <= 0))
  image[y0:y1, x0:x1][inside] = 255
  draw_segments(image, arrow, np.roll(arrow, -1, axis=0), ARROW_OUTLINE / 2, 0, overlay=True)


def draw_vehicle_color(image: np.ndarray, center: np.ndarray):
  """The ego marker in RGB: a white arrow with a black outline, over everything else."""
  arrow = ARROW + center
  x0, y0 = np.maximum(np.floor(arrow.min(axis=0)) - 2, 0).astype(int)
  x1, y1 = np.minimum(np.ceil(arrow.max(axis=0)) + 2, [image.shape[1], image.shape[0]]).astype(int)
  if x1 <= x0 or y1 <= y0:
    return
  px, py = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
  inside = np.zeros(px.shape, dtype=bool)
  for a, b, c in ((arrow[0], arrow[1], arrow[2]), (arrow[0], arrow[2], arrow[3])):  # the concave arrow as two triangles
    sides = [(q[0] - p[0]) * (py - p[1]) - (q[1] - p[1]) * (px - p[0]) for p, q in ((a, b), (b, c), (c, a))]
    inside |= ((sides[0] >= 0) & (sides[1] >= 0) & (sides[2] >= 0)) | ((sides[0] <= 0) & (sides[1] <= 0) & (sides[2] <= 0))
  image[y0:y1, x0:x1][inside] = COLOR_ARROW
  draw_segments_color(image, arrow, np.roll(arrow, -1, axis=0), ARROW_OUTLINE / 2, COLOR_OUTLINE, overlay=True)


class MapRenderer:
  def __init__(self, archive: PMTiles, satellite=None):
    self.archive = archive
    self.satellite = satellite  # EsriTiles or None; raster background for the satellite style
    self.zoom = min(max(ZOOM, archive.min_zoom), archive.max_zoom)
    self._decoded = lru_cache(maxsize=128)(self._load_decoded_roads)
    self.roads = lru_cache(maxsize=128)(self._load_roads)

  def _load_decoded_roads(self, x: int, y: int) -> list[Road] | None:
    tile = self.archive.get(self.zoom, x, y)
    if tile is None:
      return None
    return [road for road in decode_roads(tile) if road_style(road) is not None and len(road.points) >= 2]

  def _load_roads(self, x: int, y: int):
    """A tile's visible road segments as flat arrays: mercator starts/ends, style index, level and polyline end flags."""
    decoded = self._decoded(x, y)
    if decoded is None:
      return None
    starts, ends, styles, levels, caps = [], [], [], [], []
    for road in decoded:
      style = road_style(road)
      if style is None:
        continue
      points = (road.points / road.extent + np.array([x, y])) / (1 << self.zoom)
      n = len(points) - 1
      starts.append(points[:-1])
      ends.append(points[1:])
      styles.append(np.full(n, STYLES.index(style)))
      levels.append(np.full(n, road_level(road)))
      ends_of_line = np.zeros((n, 2), dtype=bool)
      ends_of_line[0, 0] = ends_of_line[-1, 1] = True
      caps.append(ends_of_line)
    if not starts:
      return np.empty((0, 2)), np.empty((0, 2)), np.empty(0, dtype=int), np.empty(0, dtype=int), np.empty((0, 2), dtype=bool)
    return np.concatenate(starts), np.concatenate(ends), np.concatenate(styles), np.concatenate(levels), np.concatenate(caps)

  def view_roads(self, longitude: float, latitude: float) -> tuple[list[tuple[np.ndarray, Road]], bool]:
    """Decoded visible road polylines in normalized Web Mercator for the current view."""
    wanted, complete = self.view_tiles(longitude, latitude)
    scale = 1 << self.zoom
    result: list[tuple[np.ndarray, Road]] = []
    for x, y in wanted:
      decoded = self._decoded(x, y)
      if decoded is None:
        complete = False
        continue
      offset = np.array([x, y], dtype=np.float64)
      for road in decoded:
        points = (road.points / road.extent + offset) / scale
        result.append((points, road))
    return result, complete

  def view_tiles(self, longitude: float, latitude: float, width: int = SIZE, height: int = SIZE) -> tuple[list[tuple[int, int]], bool]:
    """Tiles covering the view at a point for every heading, and whether the view stays within the map."""
    origin = mercator(np.array([[longitude, latitude]]))[0]
    # A bounding circle includes all headings, forward offset and road stroke widths.
    # The half-diagonal covers a square view (SIZE/sqrt(2)) and a rectangular one alike.
    radius = (math.hypot(width, height) * METERS_PER_PIXEL / 2 + FORWARD_OFFSET + 16) / (EARTH_CIRCUMFERENCE * math.cos(math.radians(latitude)))
    count = 1 << self.zoom
    low = np.floor((origin - radius) * count).astype(int)
    high = np.floor((origin + radius) * count).astype(int)
    if (high[0] - low[0] + 1) * (high[1] - low[1] + 1) > 256:
      raise ValueError("View requires more than 256 tiles; use a lower zoom")
    tiles = [(x % count, y) for y in range(low[1], high[1] + 1) for x in range(low[0], high[0] + 1) if 0 <= y < count]
    return tiles, len(tiles) == (high[0] - low[0] + 1) * (high[1] - low[1] + 1)

  def satellite_tiles(self, longitude: float, latitude: float, width: int = SIZE, height: int = SIZE) -> list[tuple[int, int]]:
    """Esri tiles covering the view at the satellite zoom, for every heading."""
    origin = mercator(np.array([[longitude, latitude]]))[0]
    radius = (math.hypot(width, height) * METERS_PER_PIXEL / 2 + FORWARD_OFFSET + 16) / (EARTH_CIRCUMFERENCE * math.cos(math.radians(latitude)))
    count = 1 << SAT_ZOOM
    low = np.floor((origin - radius) * count).astype(int)
    high = np.floor((origin + radius) * count).astype(int)
    if (high[0] - low[0] + 1) * (high[1] - low[1] + 1) > 256:
      raise ValueError("Satellite view requires more than 256 tiles; use a lower zoom")
    return [(x % count, y) for y in range(low[1], high[1] + 1) for x in range(low[0], high[0] + 1) if 0 <= y < count]

  def _satellite_background(self, position: Position, width: int = SIZE, height: int = SIZE) -> np.ndarray | None:
    """Grayscale imagery under the view, or None if any tile covering it is unavailable.

    The caller falls back to the vector-only render, so a missing tile never
    blanks the map. Sampling is the inverse of project(): screen pixels back
    to Web Mercator, then into the covering Esri tiles.
    """
    if self.satellite is None:
      return None
    wanted = self.satellite_tiles(position.longitude, position.latitude, width, height)
    tiles = {}
    for x, y in wanted:
      tile = self.satellite.get(SAT_ZOOM, x, y)
      if tile is None:
        return None
      tiles[(x, y)] = tile
    ys, xs = np.mgrid[0:height, 0:width]
    right = (xs + 0.5 - width / 2) * METERS_PER_PIXEL
    forward = (height / 2 - (ys + 0.5)) * METERS_PER_PIXEL + FORWARD_OFFSET
    angle = math.radians(position.bearing)
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    east = right * cos_a + forward * sin_a
    north = -right * sin_a + forward * cos_a
    scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(position.latitude))
    origin = mercator(np.array([[position.longitude, position.latitude]]))[0]
    count = 1 << SAT_ZOOM
    fx = (origin[0] + east / scale) * count
    fy = (origin[1] - north / scale) * count
    tile_x = np.floor(fx).astype(np.int64) % count
    tile_y = np.floor(fy).astype(np.int64)
    px = np.clip(((fx - np.floor(fx)) * SAT_TILE).astype(np.int64), 0, SAT_TILE - 1)
    py = np.clip(((fy - np.floor(fy)) * SAT_TILE).astype(np.int64), 0, SAT_TILE - 1)
    background = np.zeros((height, width), dtype=np.uint8)
    for (x, y), tile in tiles.items():
      mask = (tile_x == x) & (tile_y == y)
      if mask.any():
        background[mask] = tile[py[mask], px[mask]]
    return background

  def _satellite_background_color(self, position: Position, width: int = SIZE, height: int = SIZE) -> np.ndarray | None:
    """RGB imagery under the view, or None if any tile covering it is unavailable.

    Same inverse-projection sampling as _satellite_background, but the Esri
    tiles stay in color. The caller falls back to the vector-only render, so
    a missing tile never blanks the map.
    """
    if self.satellite is None:
      return None
    wanted = self.satellite_tiles(position.longitude, position.latitude, width, height)
    tiles = {}
    for x, y in wanted:
      tile = self.satellite.get(SAT_ZOOM, x, y, color=True)
      if tile is None:
        return None
      tiles[(x, y)] = tile
    ys, xs = np.mgrid[0:height, 0:width]
    right = (xs + 0.5 - width / 2) * METERS_PER_PIXEL
    forward = (height / 2 - (ys + 0.5)) * METERS_PER_PIXEL + FORWARD_OFFSET
    angle = math.radians(position.bearing)
    cos_a, sin_a = math.cos(angle), math.sin(angle)
    east = right * cos_a + forward * sin_a
    north = -right * sin_a + forward * cos_a
    scale = EARTH_CIRCUMFERENCE * math.cos(math.radians(position.latitude))
    origin = mercator(np.array([[position.longitude, position.latitude]]))[0]
    count = 1 << SAT_ZOOM
    fx = (origin[0] + east / scale) * count
    fy = (origin[1] - north / scale) * count
    tile_x = np.floor(fx).astype(np.int64) % count
    tile_y = np.floor(fy).astype(np.int64)
    px = np.clip(((fx - np.floor(fx)) * SAT_TILE).astype(np.int64), 0, SAT_TILE - 1)
    py = np.clip(((fy - np.floor(fy)) * SAT_TILE).astype(np.int64), 0, SAT_TILE - 1)
    background = np.zeros((height, width, 3), dtype=np.uint8)
    for (x, y), tile in tiles.items():
      mask = (tile_x == x) & (tile_y == y)
      if mask.any():
        background[mask] = tile[py[mask], px[mask]]
    return background

  def route_tiles(self, route: np.ndarray, width: int = SIZE, height: int = SIZE) -> set[tuple[int, int]]:
    """Every tile the view can show while the pose is snapped onto the route."""
    tiles: set[tuple[int, int]] = set()
    for a, b in zip(route[:-1], route[1:], strict=True):
      meters = np.hypot(*((b - a) * [111320.0 * math.cos(math.radians(a[1])), 110540.0]))
      for t in np.linspace(0, 1, int(meters / 100) + 2):
        tiles.update(self.view_tiles(*(a + (b - a) * t), width=width, height=height)[0])
    return tiles

  def prefetch(self, route: np.ndarray, width: int = SIZE, height: int = SIZE):
    self.archive.prefetch((self.zoom, x, y) for x, y in self.route_tiles(route, width, height))

  def render(self, position: Position, route: np.ndarray | None = None, satellite: bool = False,
             width: int = SIZE, height: int = SIZE) -> RenderResult:
    """Render the view at (width, height) pixels with the same meters-per-pixel.

    The default is the 256x256 square the model consumes. A wider rectangle
    (PANEL_W x PANEL_H) shows the same scale with a wider field of view
    left/right — the image is rendered natively, never stretched.
    """
    image = np.full((height, width), BACKGROUND, dtype=np.uint8)
    satellite_bg = self._satellite_background(position, width, height) if satellite else None
    if satellite_bg is not None:
      image = satellite_bg
    wanted, complete = self.view_tiles(position.longitude, position.latitude, width, height)
    loaded = [self.roads(x, y) for x, y in wanted]
    tiles = [tile for tile in loaded if tile is not None]
    complete = complete and len(tiles) == len(loaded)
    # The training renderer's latitude-dependent style zoom: the web mercator zoom with METERS_PER_PIXEL
    # at this latitude, under the 512-pixel tile convention. Tile zoom and style zoom are independent.
    style_zoom = math.log2(math.cos(math.radians(position.latitude)) * EARTH_CIRCUMFERENCE / (256 * METERS_PER_PIXEL)) - 1
    ego = np.array([width / 2, height / 2 + FORWARD_OFFSET / METERS_PER_PIXEL])
    road_distance = math.inf
    if tiles:
      starts, ends, styles, levels, caps = (np.concatenate(column) for column in zip(*tiles, strict=True))
      starts, ends = project(starts, position, width, height), project(ends, position, width, height)
      # Tunnels are drawn at their interior width; everywhere else the white casing widens the stroke.
      table = np.array([[interpolate_width(style_zoom, *style.interior), interpolate_width(style_zoom, *style.casing)]
                        for style in STYLES])
      widths = table[styles, 0] + np.where(levels < 0, 0, 2 * table[styles, 1])
      road_distance = nearest_distance(ego, starts, ends) * METERS_PER_PIXEL
      for level in np.unique(levels):
        chosen = levels == level
        if level > levels.min():
          # Cut the roads beneath, open at way endpoints so a bridge does not end in a black oval.
          draw_segments(image, starts[chosen], ends[chosen], (widths[chosen] + CUT_WIDTH) / 2, BACKGROUND,
                        overlay=True, caps=~caps[chosen])
        if satellite_bg is not None:
          # A dark outline keeps the white roads readable on bright imagery.
          draw_segments(image, starts[chosen], ends[chosen], (widths[chosen] + 2.0) / 2, BACKGROUND, overlay=True)
        draw_segments(image, starts[chosen], ends[chosen], widths[chosen] / 2, ROAD_INTENSITY)
    route_present = route is not None and len(route) >= 2
    if route_present:
      projected = project(mercator(route), position, width, height)
      if satellite_bg is not None:
        # A dark outline keeps the grey route readable on bright imagery.
        draw_line(image, projected, BACKGROUND, ROUTE_WIDTH + 2.0, overlay=True)
      draw_line(image, projected, ROUTE_INTENSITY, ROUTE_WIDTH, overlay=True)
    draw_vehicle(image, ego)
    return RenderResult(image, complete, route_present, road_distance)

  def render_color(self, position: Position, route: np.ndarray | None = None, satellite: bool = False,
                   width: int = SIZE, height: int = SIZE) -> RenderResult:
    """Color render for the display preview only; the model map stays grayscale.

    Same geometry and scale as render() (same meters-per-pixel, same pose).
    Normal mode: dark background, colored roads, cyan route, white arrow.
    Satellite mode: pure color imagery as the background — the vector road
    network is NOT drawn (the photo already shows the real roads, so the
    overlay is redundant clutter); only the route line and the ego arrow
    are drawn on top. road_distance is still measured from the vector tiles
    in both modes, so validity means the same as in render().
    """
    image = np.full((height, width, 3), COLOR_BACKGROUND, dtype=np.uint8)
    satellite_bg = self._satellite_background_color(position, width, height) if satellite else None
    if satellite_bg is not None:
      image = satellite_bg
    wanted, complete = self.view_tiles(position.longitude, position.latitude, width, height)
    loaded = [self.roads(x, y) for x, y in wanted]
    tiles = [tile for tile in loaded if tile is not None]
    complete = complete and len(tiles) == len(loaded)
    style_zoom = math.log2(math.cos(math.radians(position.latitude)) * EARTH_CIRCUMFERENCE / (256 * METERS_PER_PIXEL)) - 1
    ego = np.array([width / 2, height / 2 + FORWARD_OFFSET / METERS_PER_PIXEL])
    road_distance = math.inf
    if tiles:
      starts, ends, styles, levels, caps = (np.concatenate(column) for column in zip(*tiles, strict=True))
      starts, ends = project(starts, position, width, height), project(ends, position, width, height)
      road_distance = nearest_distance(ego, starts, ends) * METERS_PER_PIXEL
      if satellite_bg is None:
        # Normal mode only: the road network, one color per road style.
        # Tunnels are drawn at their interior width; everywhere else the
        # background-colored casing widens the stroke. Roads are drawn with
        # overlay blending (exact colors, antialiased edges), least important
        # first so major roads sit on top at crossings.
        table = np.array([[interpolate_width(style_zoom, *style.interior), interpolate_width(style_zoom, *style.casing)]
                          for style in STYLES])
        widths = table[styles, 0] + np.where(levels < 0, 0, 2 * table[styles, 1])
        for level in np.unique(levels):
          chosen = levels == level
          if level > levels.min():
            # Cut the roads beneath, open at way endpoints so a bridge does not end in a dark oval.
            draw_segments_color(image, starts[chosen], ends[chosen], (widths[chosen] + CUT_WIDTH) / 2,
                                COLOR_BACKGROUND, overlay=True, caps=~caps[chosen])
          for style_idx in reversed(range(len(COLOR_ROADS))):
            mask = chosen & (styles == style_idx)
            if mask.any():
              draw_segments_color(image, starts[mask], ends[mask], widths[mask] / 2, COLOR_ROADS[style_idx],
                                  overlay=True)
    route_present = route is not None and len(route) >= 2
    if route_present:
      projected = project(mercator(route), position, width, height)
      if satellite_bg is not None:
        # A dark outline keeps the cyan route readable on bright imagery.
        draw_line_color(image, projected, COLOR_OUTLINE, ROUTE_WIDTH + 2.0, overlay=True)
      draw_line_color(image, projected, COLOR_ROUTE, ROUTE_WIDTH, overlay=True)
    draw_vehicle_color(image, ego)
    return RenderResult(image, complete, route_present, road_distance)


def nearest_distance(point: np.ndarray, starts: np.ndarray, ends: np.ndarray) -> float:
  """Distance from a point to the closest of the segments."""
  if not len(starts):
    return math.inf
  delta = ends - starts
  length2 = np.maximum((delta * delta).sum(axis=1), 1e-12)
  t = np.clip(((point - starts) * delta).sum(axis=1) / length2, 0, 1)
  return float(np.linalg.norm(starts + t[:, None] * delta - point, axis=1).min())
