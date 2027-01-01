"""Display modes 11 (HLV cluster) and 12 (HLV + AR): Hyuk's drawing code in cluster/hlv beside our own renderer."""
from dataclasses import replace
from pathlib import Path
import re
import sys
from types import SimpleNamespace as NS

import pytest

CLUSTER = Path(__file__).resolve().parents[1] / "cluster"
sys.path[:0] = [str(CLUSTER)]
pytest.importorskip("numpy")

from cluster_config import CLUSTER_LAYOUT_HLV, CLUSTER_SCREEN_MODES_WITH_SCREENS, cluster_screen_layout, normalize_cluster_screen_mode
from cluster_models import CameraObject, HudLaunchCar, HudTrafficSignal
from cluster_simulator import ClusterSimulator, SimulatorInput


def live_source(speed=10.0):
  try:
    from cluster_live import OpenpilotLiveSource
  except Exception as exc:
    pytest.skip(f"live source import unavailable: {exc}")

  class Sub(dict):
    pass
  live = object.__new__(OpenpilotLiveSource)
  from openpilot.cereal import car
  message = car.CarState.new_message(vEgo=speed, vEgoRaw=speed, vEgoCluster=speed, gearShifter="drive",
                                     wheelSpeeds={wheel: speed for wheel in ("fl", "fr", "rl", "rr")})
  live.sm = Sub(carState=message, selfdriveState=NS(enabled=True), carControl=NS(latActive=True))
  live.services = tuple(live.sm)
  live.sm.alive, live.sm.valid = dict.fromkeys(live.sm, True), dict.fromkeys(live.sm, True)
  live.sm.logMonoTime = dict.fromkeys(live.sm, 100_000_000_000)
  live.parser = NS(gm_camera=NS(trail=None), car_brand="gm", launch_car=HudLaunchCar("gm", "CHEVROLET_TRAILBLAZER"), selfdrive_enabled=True)
  return live


def state(**changes):
  return replace(ClusterSimulator().update(SimulatorInput(), 0.05), **{"cruise_display_state": "engaged", "lfa_active": True, "gear_text": "D", **changes})


def test_the_modes():
  for mode in (11, 12):
    assert normalize_cluster_screen_mode(mode) == mode and cluster_screen_layout(mode) == CLUSTER_LAYOUT_HLV
    assert mode in CLUSTER_SCREEN_MODES_WITH_SCREENS
  assert normalize_cluster_screen_mode("hlv") == 11 and normalize_cluster_screen_mode("hlv-ar") == 12


def test_the_copied_files_only_know_each_other():
  """What layouts 2 and 3 of ours are must not get in there: the two have the same file names."""
  copied = {path.stem for path in (CLUSTER / "hlv").glob("cluster_*.py")}
  for path in (CLUSTER / "hlv").glob("*.py"):
    for name in re.findall(r"^\s*(?:import|from) (cluster_\w+)", path.read_text(), re.M):
      assert name not in copied or path.stem == name == "cluster_config", (path.name, name)


def test_the_other_modes_are_not_told_anything():
  live, now = live_source(), state()
  assert live._with_hlv(now) is now
  live.hlv_mode = True
  got = live._with_hlv(now)
  assert got.steer_assist == "on" and got.ffsd.car[1] == 10.0 and got.launch.car == "CHEVROLET_TRAILBLAZER"
  live.hlv_mode = False
  assert live._with_hlv(now) is now and "_hlv_inputs" not in vars(live)


def test_what_is_not_valid_is_not_shown_as_on(monkeypatch):
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  live = live_source()
  live.hlv_mode = True
  assert live._with_hlv(state()).cruise_display_state == "engaged"
  live.sm.valid.update(selfdriveState=False, carControl=False)
  clock[0] += 0.1                                       # one bad message changes nothing
  assert live._with_hlv(state()).steer_assist == "on"
  clock[0] += 0.4
  got = live._with_hlv(state())
  assert (got.cruise_display_state, got.lfa_active, got.steer_assist) == ("off", None, "off")


def test_cars_placed_from_the_picture_go_with_the_road(monkeypatch):
  """The Trailblazer reports none itself."""
  clock = [100.0]
  monkeypatch.setattr("time.monotonic", lambda: clock[0])
  live = live_source()
  live.hlv_mode = True
  car = CameraObject(3, 30.0, 0.2, 1.8, "car", False, True)
  told = []
  for _ in range(20):
    clock[0] += 0.05
    told.append(live._with_hlv(state(camera_objects=(car, replace(car, object_id=4, estimated=False)))).ffsd.objects)
  objects = [one for some in told for one in some]
  assert {one[2] for one in objects} == {car} and 6 <= len(objects) <= 11


def test_a_signal_counts_down_from_when_it_was_first_told():
  signal = HudTrafficSignal("red", 20, 100.0, ("red",))
  assert signal.remaining(101.2) == 19 and signal.remaining(103.0) == 0 and not signal.fresh(103.0)
  assert replace(signal, counted_at=95.0).remaining(101.2) == 14


def test_the_commas_picture():
  pytest.importorskip("pyray")
  from hlv.road_video import RoadVideo

  class Camera:
    failed, closed, frame = False, False, None

    def latest(self):
      return self.frame

    def close(self):
      self.closed = True
  camera, feed = Camera(), NS(map="roads", close=lambda: None)
  video = RoadVideo(True, camera, feed)
  assert video.latest() is None and video.map == "roads"
  got = []
  for i in range(12):
    camera.frame = NS(frame_id=i, t=50.0 + i * 0.05, size=(1928, 1208), taken=100.0 + i * 0.05)
    got.append(video.latest())
    assert video.latest() is got[-1]                     # the same one is the same
  assert not got[0].settled and got[-1].settled and got[-1].until == pytest.approx(got[-1].taken + 0.45)
  camera.frame = NS(frame_id=99, t=60.0, size=(1928, 1208), taken=110.0)
  assert not video.latest().settled                      # after a gap they count as new
  video.close()
  assert camera.closed and video.latest() is None


def test_the_renderer_makes_the_view_for_these_modes_only(monkeypatch):
  pytest.importorskip("pyray")
  try:
    from cluster_renderer import ClusterUiRenderer
    from hlv import view
  except Exception as exc:
    pytest.skip(f"renderer import unavailable: {exc}")
  drawn, closed = [], []
  monkeypatch.setattr(view.HlvView, "draw", lambda self, state, camera: drawn.append(camera))
  monkeypatch.setattr(view.HlvView, "close", lambda self: closed.append(1))
  renderer = object.__new__(ClusterUiRenderer)
  renderer._turn_signal_lights = lambda state: (False, False)
  renderer._profile_start, renderer._profile_add = lambda: 0.0, lambda *a: None
  renderer._draw_layout3 = lambda state: drawn.append("layout3")
  for mode in (11, 12, 10, 11):
    renderer.screen_mode = mode
    renderer.render(state(onroad=True))
  assert drawn == [False, True, "layout3", False] and closed == [1]
  renderer._close_hlv()
  assert closed == [1, 1] and "_hlv_view" not in vars(renderer)


def test_a_trailblazer_has_its_own_model_and_amber_turn_signals():
  from hlv import cluster_ffsd_ego as EGO
  from hlv import cluster_reverse as RV
  from hlv.view import HlvView
  model = EGO.read(EGO.MESHES["trailblazer"])
  assert model.skin.is_file() and model.glow.is_file() and sum(part.hub is not None for part in model.parts) == 3
  assert {part.lamp for part in model.parts} == {None, *range(8)}
  state = NS(ego_model="trailblazer", exterior_lamps=2, gear_text="R", rear_park=None)
  lit = NS(ego_lamps=(1.0, 0.0, 0.0), ego_turns=(1.0, 0.0))      # turning left without braking
  view = HlvView(None)
  assert view._l2_ego_lamp_levels(state, lit, 0.5) == (0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 0.0)
  assert view._l2_ego_lamp_levels(state, lit) == (1.0, 0.0, 0.38)
  picture = RV.top_car(state).picture
  assert picture == "ego_top_trailblazer.png" and (EGO.PRETTY.parents[2] / "cluster" / "assets" / "images" / picture).is_file()
  assert RV.top_car(NS(ego_model="generic")) is RV.CAR
