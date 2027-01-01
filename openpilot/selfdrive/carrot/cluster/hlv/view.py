"""The HLV cluster beside our own renderer: Hyuk's drawing mixins in an object of their own, so that nothing of our layouts changes.

What they do not have themselves (fonts, sizes, the shared helpers) comes from the renderer. Not a copied file (tools/sync_hlv.py).
"""
from __future__ import annotations

try:
  from hlv import cluster_ar as AR
  from hlv import cluster_ar_draw as AR_DRAW
  from hlv.cluster_ar_draw import ArDrawMixin, ArView, Canvas
  from hlv.cluster_config import CLUSTER_DISPLAY_MODE_LAYOUT3
  from hlv import cluster_ffsd_draw as FFSD_DRAW
  from hlv.cluster_ffsd_draw import FfsdDrawMixin
  from hlv.cluster_layout2_draw import Layout2DrawMixin
  from hlv.cluster_layout3_draw import Layout3DrawMixin
  from hlv import cluster_reverse_draw as REVERSE_DRAW
  from hlv.cluster_reverse_draw import ReverseDrawMixin
  from hlv.cluster_road_draw import RoadDrawMixin
  from hlv.cluster_sport_draw import SportDrawMixin
  from hlv.cluster_window_draw import WindowDrawMixin
  from hlv.road_video import CommaPicture, open_video
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.hlv import cluster_ar as AR
  from openpilot.selfdrive.carrot.cluster.hlv import cluster_ar_draw as AR_DRAW
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_ar_draw import ArDrawMixin, ArView, Canvas
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_config import CLUSTER_DISPLAY_MODE_LAYOUT3
  from openpilot.selfdrive.carrot.cluster.hlv import cluster_ffsd_draw as FFSD_DRAW
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_ffsd_draw import FfsdDrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_layout2_draw import Layout2DrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_layout3_draw import Layout3DrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv import cluster_reverse_draw as REVERSE_DRAW
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_reverse_draw import ReverseDrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_road_draw import RoadDrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_sport_draw import SportDrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.cluster_window_draw import WindowDrawMixin
  from openpilot.selfdrive.carrot.cluster.hlv.road_video import CommaPicture, open_video

AR.open_video = open_video
# our own car: its model is made by web/tools/gen_ego_trailblazer.py
FFSD_DRAW.EGO.MESHES["trailblazer"] = FFSD_DRAW.EGO.PRETTY / "ego_trailblazer_mesh.bin"
FFSD_DRAW.TAIL_LEVEL["trailblazer"] = 0.5
TRAILBLAZER = REVERSE_DRAW.RV.TopCar("ego_top_trailblazer.png", 4.41, 0.91, 2.64, 0.92, 16.3)      # as in our cluster_reverse.py
TOP_CAR = REVERSE_DRAW.RV.top_car
REVERSE_DRAW.RV.top_car = lambda state: TRAILBLAZER if state.ego_model == "trailblazer" else TOP_CAR(state)
ROUTE_AHEAD = AR_DRAW.MAP.route_ahead


def set_map_route(color, steady) -> None:
  """The route on the map as in our own modes (our cluster_map's), set from here because the copied files stay as they are."""
  AR_DRAW.MAP_ROUTE, AR_DRAW.MAP.route_ahead = color, steady(ROUTE_AHEAD)


class FadingCanvas(Canvas):
  """Surfaces that were made before come with whole numbers for colours, which draw() cannot fade: the whole picture was left out then."""

  def add(self, triangles) -> None:
    super().add((triangles[0], triangles[1].astype(float)) if self.alpha < 1.0 else triangles)


class HlvView(WindowDrawMixin, ReverseDrawMixin, SportDrawMixin, ArDrawMixin, FfsdDrawMixin, RoadDrawMixin, Layout3DrawMixin,
              Layout2DrawMixin):
  def __init__(self, host) -> None:
    self.host = host
    self.display_layout = CLUSTER_DISPLAY_MODE_LAYOUT3

  def __getattr__(self, name: str):
    """Only for what is not here."""
    if name == "host" or name.startswith("__"):
      raise AttributeError(name)
    return getattr(self.__dict__["host"], name)

  def draw(self, state, camera: bool) -> None:
    """camera: the comma's picture for the drawn road (HLV + AR)."""
    self.set_ar_mode(camera)
    self.__dict__["cluster_screen"] = self.host.__dict__.get("cluster_screen")
    self._draw_layout3(state)

  def _l2_ego_lamp_levels(self, state, view, tail_level=None) -> tuple[float, ...]:
    """A Trailblazer's turn signals are amber lamps of their own, as the Elantra's are, and it brakes beside them."""
    levels = super()._l2_ego_lamp_levels(state, view, tail_level)
    if state.ego_model != "trailblazer" or not tail_level:
      return levels
    stop, tail = levels[1], tail_level if self._l2_exterior_lamps(state) >= 1 else 0.0
    return stop, stop, stop, tail, float(state.gear_text == "R"), *view.ego_turns

  def _draw_cluster_screen(self, state, screen, view) -> None:
    """The welcome and the drive summary are the ones of layout 3."""
    self.host._l3_scale = self._l3_scale
    self.host.__dict__["_l3_drawing"] = True
    try:
      self.host._draw_cluster_screen(state, screen, view)
    finally:
      self.host.__dict__["_l3_drawing"] = False

  def _ar_begin(self, state) -> None:
    if not state.onroad:       # the car is off: neither the camera nor the map is read
      self._ar_close()
      return
    if "_ar" not in self.__dict__:
      ar = self.__dict__["_ar"] = ArView()
      ar.picture, ar.canvas = CommaPicture(ar), FadingCanvas()
    super()._ar_begin(state)

  def _close_screen_resources(self) -> None:
    """They are the renderer's, which closes them itself."""

  def close(self) -> None:
    self._ar_close()
    self._window_close()
    self._close_layout2_resources()
    self._close_layout3_resources()
