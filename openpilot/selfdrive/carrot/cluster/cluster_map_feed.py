"""The road map's feed (cluster_map_draw.RoadFeed): the tiles around the car, its position and the way on, and their reading.

Hyuk's tools/jetlink/hud_map.py, where the comma hands these messages to a Jetson. Here both ends are on the comma. Ours is
that the way outlasts short gaps (_way): one late route message or position took the line off the map for 2 s or more.
"""
from collections import deque
import math
import struct
import threading
import time
import zlib

TILE, HERE, WAY = b'Tile', b'Here', b'Way '  # a camera picture begins with four zeros (one capnp segment)
TILE_HEAD, HERE_BODY = struct.Struct('<2I'), struct.Struct('<5d')
ZOOM = 15  # the only one in the file, 970 m wide in Korea
MAX_TILE = 4 << 20
AGAIN_S = 2.  # the way, and one of the tiles
BEHIND_M, AHEAD_M = 60., 1500.
WAY_HOLD_S, BLIND_HOLD_S = 10., 30.  # the last way stays: without its message or beside it; without a position (cluster_map.HOLD_S)
SERVICES = ('carrotMan', 'gpsLocation', 'gpsLocationExternal', 'navRoute')


def tile_place(latitude, longitude):
  """Where it is on the map, in tiles from its north-west corner."""
  return ((longitude + 180) / 360 * (1 << ZOOM),
          (1 - math.asinh(math.tan(math.radians(latitude))) / math.pi) / 2 * (1 << ZOOM))


class MapSource:
  """On the comma, in a thread of its own: a long route takes a while to read, and the car's data must not wait for it."""
  def __init__(self, start=True):
    self.ready = deque(maxlen=64)
    self.archive, self.archive_file, self.open_at = None, None, 0.
    self.sent, self.told, self.again_at, self.turn = set(), None, 0., 0
    self.route_id, self.tracker, self.way_at = 0, None, 0.
    self.part, self.part_at = b'', -math.inf  # the last one that was found
    self.stopped = threading.Event()
    self.thread = threading.Thread(target=self._run, name='hud-map', daemon=True)
    if start:
      self.thread.start()

  def take(self):
    """The next message or None."""
    try:
      return self.ready.popleft()
    except IndexError:
      return None

  def _run(self):
    from openpilot.cereal import messaging
    sm = messaging.SubMaster(list(SERVICES))
    said = None
    try:
      while not self.stopped.wait(.1):
        sm.update(0)
        try:
          self.step(sm, time.monotonic())
        except Exception as exc:  # the map is an extra: the pictures go on without it
          if str(exc) != said:
            said = str(exc)
            print(f'Road map for the panel: {exc!r}', flush=True)
    finally:
      self._shut()

  def step(self, sm, now):
    from openpilot.selfdrive.navigation.helpers import navigation_position
    position = navigation_position(sm)
    if position is not None:
      if position.time != self.told:
        self.told = position.time
        self.ready.append(HERE + HERE_BODY.pack(position.time, position.latitude, position.longitude, position.bearing, position.speed))
      self._tiles(position, now)
    self._way(sm, position, now)

  def _tiles(self, position, now):
    px, py = tile_place(position.latitude, position.longitude)
    around = sorted(((x, y) for x in range(int(px) - 1, int(px) + 2) for y in range(int(py) - 1, int(py) + 2)),
                    key=lambda tile: math.hypot(tile[0] + .5 - px, tile[1] + .5 - py))
    self.sent.intersection_update(around)
    tile = next((tile for tile in around if tile not in self.sent), None)
    if tile is None:
      if now < self.again_at:
        return
      self.turn += 1
      tile = around[self.turn % len(around)]
    if not self._open(position, now):
      return
    try:
      found = self.archive.locate(ZOOM, *tile)
      data = self.archive.read(*found) if found else b''
    except (OSError, ValueError, EOFError, zlib.error):  # the file is being replaced, or damaged
      self._shut()
      self.open_at = now + 30.
      return
    self.sent.add(tile)
    self.again_at = now + AGAIN_S
    self.ready.append(TILE + TILE_HEAD.pack(*tile) + data)

  def _open(self, position, now):
    from openpilot.selfdrive.navigation.local_roads import KOREA_ROADS, local_roads
    if now >= self.open_at:
      self.open_at = now + 30.
      try:
        st = KOREA_ROADS.stat()
        file = st.st_ino, st.st_size, st.st_mtime_ns
      except OSError:
        file = None
      if file != self.archive_file or self.archive is None:
        self._shut()
        self.archive, self.archive_file = local_roads(position.latitude, position.longitude), file
    return self.archive is not None

  def _shut(self):
    if self.archive is not None:
      self.archive.close()
    self.archive = None

  def _way(self, sm, position, now):
    from openpilot.selfdrive.navigation.provenance import ROUTE_MAX_AGE, fresh, route_point_limit
    from openpilot.selfdrive.navigation.route import RouteTracker, route_coordinates
    import numpy as np
    route = sm['navRoute']
    route_id = (route.carrotRouteId if sm.valid['navRoute'] and fresh(sm.recv_time['navRoute'], now, ROUTE_MAX_AGE)
                and 2 <= len(route.coordinates) <= route_point_limit(route.navigationSource) else 0)
    if route_id and route_id != self.route_id:  # without one the old way goes on for WAY_HOLD_S
      points = route_coordinates(route) if route_id else None
      self.tracker = RouteTracker(points) if points is not None and np.isfinite(points).all() else None
      self.route_id, self.way_at = route_id, 0.
    if now < self.way_at:
      return
    self.way_at = now + AGAIN_S
    part = b''
    if self.tracker is not None and position is not None and route_id:
      here = position.longitude, position.latitude
      on_it = self.tracker.update_pose(*here) is not None
      if not on_it:
        self.tracker.progress = -math.inf  # it may be at any place of it: one position too far ahead must not hide it
        on_it = self.tracker.update_pose(*here) is not None
      if on_it:
        ends = self.tracker.progress - BEHIND_M, self.tracker.progress + AHEAD_M
        first, last = np.searchsorted(self.tracker.distance, ends)
        part = self.tracker.route[max(0, first - 1):last + 1].astype('<f8').tobytes()
    if part:
      self.part, self.part_at = part, now
    elif now - self.part_at >= (BLIND_HOLD_S if route_id and position is None else WAY_HOLD_S):
      self.part = b''
      if not route_id:
        self.route_id, self.tracker = 0, None
    self.ready.append(WAY + self.part)

  def close(self):
    self.stopped.set()
    if self.thread.is_alive():
      self.thread.join(timeout=.3)  # it may be at a long route, and ends by itself then


def is_map(raw):
  return raw[:4] in (TILE, HERE, WAY)


def read(raw, road_map, now):
  """On the display host: a message of MapSource into a cluster_map.RoadMap. ValueError: it makes no sense."""
  import numpy as np
  kind, body = raw[:4], raw[4:]
  try:
    if kind == HERE:
      stamp, latitude, longitude, bearing, speed = HERE_BODY.unpack(body)
      if not all(map(math.isfinite, (stamp, latitude, longitude, bearing, speed))) or abs(latitude) > 85 or abs(longitude) > 180:
        raise ValueError('Position')
      road_map.here(stamp, tile_place(latitude, longitude), latitude, bearing, speed, now)
    elif kind == WAY:
      points = np.frombuffer(body, '<f8').reshape(-1, 2)
      if not np.isfinite(points).all() or (np.abs(points) > (180, 85)).any():
        raise ValueError('Route')
      road_map.way(np.array([tile_place(latitude, longitude) for longitude, latitude in points]).reshape(-1, 2), now)
    elif kind == TILE:
      from openpilot.selfdrive.navigation.vector_tile import decode_roads
      place, data = TILE_HEAD.unpack_from(body), body[TILE_HEAD.size:]
      if not road_map.has(place, data):
        if data:
          unpack = zlib.decompressobj(wbits=31)
          data, packed = unpack.decompress(data, MAX_TILE), data
          if not unpack.eof:
            raise ValueError('Tile')
        else:
          packed = data
        road_map.tile(place, packed, decode_roads(data) if data else [])
  except (struct.error, zlib.error, IndexError, UnicodeDecodeError) as exc:
    raise ValueError(f'Map message: {exc!r}') from exc
