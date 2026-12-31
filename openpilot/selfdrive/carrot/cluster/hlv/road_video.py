"""The comma's own road camera and road map for the HLV screens. On Hyuk's side a Jetson decodes a recording for them instead.

Not a copied file (tools/sync_hlv.py).
"""
from __future__ import annotations

import math

import pyray as rl

HOLD_S = 0.45        # a picture may stand still for so long
PAUSE_S = 1.0        # a longer gap, and the pictures count as new ones
SETTLED_S = 0.5      # nothing is drawn on the road until they have come for so long
SAID: set[str] = set()   # each failure once, not every time the video is opened


class RoadVideo:
  """What cluster_ar.open_video gives: the newest picture (it stays on the GPU), and the roads around with the way on.

  pictures: False reads only the map; the camera is not touched then."""
  shift = 0.0        # this is the comma's own clock

  def __init__(self, pictures: bool = True, camera=None, feed=None) -> None:
    self.camera = self.feed = None
    self.since = self.last_at = -math.inf
    self.picture = None
    if pictures:
      if camera is None:
        from cluster_live_camera import ArRoadVideo
        camera = ArRoadVideo()
      self.camera = camera
    if feed is None:
      try:
        from cluster_map_draw import RoadFeed
        feed = RoadFeed()
      except Exception as exc:     # the map is an extra
        if repr(exc) not in SAID:
          SAID.add(repr(exc))
          print(f"Road map unavailable: {exc!r}", flush=True)
    self.feed = feed

  @property
  def failed(self) -> bool:
    return self.camera is not None and self.camera.failed

  @property
  def map(self):
    return self.feed.map if self.feed is not None else None

  @map.setter
  def map(self, known) -> None:
    if self.feed is not None:
      self.feed.map = known

  def latest(self):
    if self.camera is None:
      return None
    frame = self.camera.latest()
    if frame is None or (self.picture is not None and frame.frame_id == self.picture.frame_id):
      return self.picture
    try:
      from hlv.cluster_ar import Picture
    except ModuleNotFoundError:
      from openpilot.selfdrive.carrot.cluster.hlv.cluster_ar import Picture
    if not 0.0 <= frame.taken - self.last_at < PAUSE_S:
      self.since = frame.taken
    self.last_at = frame.taken
    self.picture = Picture(frame.frame_id, frame.t, frame.size, (), (), taken=frame.taken, until=frame.taken + HOLD_S,
                           settled=frame.taken - self.since >= SETTLED_S)
    return self.picture

  def draw(self, destination, alpha: float) -> bool:
    return self.camera is not None and self.camera.draw(destination, alpha)

  def close(self) -> None:
    for one in (self.camera, self.feed):
      if one is not None:
        one.close()
    self.camera = self.feed = self.picture = None


def open_video(pictures: bool = True) -> RoadVideo:
  try:
    return RoadVideo(pictures)
  except Exception as exc:
    raise OSError(repr(exc)) from exc


class CommaPicture:
  """In the place of cluster_ar_draw.CameraPicture: the camera draws its picture itself."""

  def __init__(self, ar) -> None:
    self.ar = ar

  def prepare(self, _picture) -> None:
    pass

  def show(self, _picture, view, alpha: float) -> None:
    if self.ar.video is not None:
      self.ar.video.draw(rl.Rectangle(*view.picture()), alpha)

  def close(self) -> None:
    pass

