"""ClusterHudDisplayMode 4: the custom cluster over the comma's camera picture, on a Jetson only."""
import math
import os
import sys
import time
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CARROT_DIR / "cluster"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import cluster_ar as AR
from cluster_map_draw import RoadFeed, RoadMapView
from cluster_models import ClusterAlert, HudRouteGuidance
from test_cluster_layout3 import base_state, renderer_class  # noqa: F401  (the fixture)

RENDER = pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
XS = np.array([192.0 * (i / 32.0) ** 2 for i in range(33)])


def seen(n: int, *, curve=0.0, side=0.0, speed=15.0, noise=None, lead=None, stop=None, probs=(0.6, 0.95, 0.95, 0.6), end=192.0, dt=0.05):
  """What the model sees at frame n of a road of one curvature, the car `side` m right of the middle of its lane."""
  xs = XS * end / 192.0
  wiggle = (lambda: noise.normal(0.0, 0.05) + noise.normal(0.0, 0.004) * xs) if noise is not None else (lambda: 0.0)
  middle = curve * xs ** 2 / 2.0 - side
  def line(off):
    return (xs, middle + off + wiggle(), np.zeros_like(xs))
  return AR.ArInput(n, 100.0 + n * dt, (xs, middle + side + wiggle(), np.zeros_like(xs)), tuple(line(off) for off in (-5.1, -1.7, 1.7, 5.1)),
                    probs, (0.0, 0.03, 0.0), 1.36, speed, curve * speed, 0.0, lead, stop=stop)


# --- steady, and not late ---------------------------------------------------------------------------------------------------
def test_the_noise_of_the_lines_is_taken_out():
  noise, roads = np.random.default_rng(4), AR.RoadFilter()
  raw, steady = [], []
  for n in range(160):
    new = seen(n, noise=noise)
    road = roads.update(new)
    raw.append(np.interp(20.0, *new.lanes[1][:2]))
    steady.append(np.interp(20.0, AR.X, road.left))
  assert np.std(np.diff(raw[40:])) > 0.06 and np.std(np.diff(steady[40:])) < 0.012
  assert abs(np.mean(steady[40:]) + 1.7) < 0.03


def test_the_lines_are_not_late_into_a_curve():
  """A road that begins to bend 60 m ahead comes nearer at 20 m/s: only smoothed, its line would trail behind."""
  roads, worst = AR.RoadFilter(), 0.0
  for n in range(200):                              # and it goes on bending: nothing may add up on the way
    begin = 60.0 - n * 20.0 * 0.05

    def bend(x, begin=begin):
      return 0.004 * np.maximum(0.0, x - begin) ** 2 / 2.0 - 0.004 * max(0.0, -begin) ** 2 / 2.0 - 0.004 * max(0.0, -begin) * x
    yaw = 0.004 * 20.0 if begin < 0.0 else 0.0
    new = replace(seen(n, speed=20.0), path=(XS, bend(XS), 0 * XS), lanes=tuple((XS, bend(XS) + off, 0 * XS) for off in (-5.1, -1.7, 1.7, 5.1)),
                  yaw_rate=yaw)
    road = roads.update(new)
    miss = np.abs(road.right - bend(AR.X) - 1.7)
    worst = max(worst, float(miss[AR.X <= 40.0].max()))
  assert worst < 0.25 and miss.max() < 0.15


def test_a_lane_change_keeps_every_line_in_its_place():
  """The model numbers the lines anew when the car crosses one: the drawn ones must not jump with that."""
  roads, last = AR.RoadFilter(), None
  for n in range(120):
    side = 3.4 * float(AR.smoothstep((n - 20) / 80.0))
    crossed = side > 1.7
    drift = 3.4 / 4.0 * (0.5 if 20 < n < 100 else 0.0) * 1.5
    new = replace(seen(n, side=side - (3.4 if crossed else 0.0)), side_speed=drift)
    road = roads.update(new)
    if last is not None and not crossed:
      assert abs(road.lanes[2][4] - last) < 0.25
    last = road.lanes[2][4]


def ahead(road, s):
  """Where the drawn path is, s metres on."""
  return np.array([np.interp(s, AR.S, road.way[:, k]) for k in (0, 1)])


def test_the_path_is_not_late_into_another_lane():
  """The model's path swings over to the next lane within 2 s. It is what the comma's own screen shows, and shows at once."""
  roads, worst = AR.RoadFilter(), 0.0
  for n in range(100):
    over = 3.4 * float(np.clip((n - 20) / 40.0, 0.0, 1.0))
    path = over * AR.smoothstep(XS / 25.0)
    road = roads.update(replace(seen(n), path=(XS, path, 0 * XS)))
    worst = max(worst, abs(float(ahead(road, 25.5)[1]) - float(np.interp(25.0, XS, path))))
  assert worst < 0.35


def test_the_path_shakes_less_than_the_model_s():
  noise, roads, raw, steady = np.random.default_rng(6), AR.RoadFilter(), [], []
  for n in range(200):
    new = seen(n, noise=noise)
    raw.append(np.interp(20.0, *new.path[:2]))
    steady.append(ahead(roads.update(new), 20.0)[1])
  assert np.std(np.diff(steady[40:], 2)) < 0.35 * np.std(np.diff(raw[40:], 2))


def turning(n, *, radius=8.0, straight=False):
  """On a circle to the left at 4 m/s: the path the model sees goes sideways and then back."""
  s = np.linspace(0.0, 20.0, 33)
  arc = (s, 0 * s, 0 * s) if straight else (radius * np.sin(s / radius), -radius * (1.0 - np.cos(s / radius)), 0 * s)
  return replace(seen(n, speed=4.0), path=arc, yaw_rate=-4.0 / radius)


def test_a_sharp_turn_keeps_its_shape():
  roads = AR.RoadFilter()
  for n in range(40):
    road = roads.update(turning(n))
  for s in (4.0, 9.0, 15.0, 19.0):
    assert np.hypot(*(ahead(road, s) - (8.0 * math.sin(s / 8.0), -8.0 * (1.0 - math.cos(s / 8.0))))) < 0.25
  assert road.length == pytest.approx(20.0, abs=0.3) and np.isfinite(road.path).all()


def test_a_path_that_jumps_for_a_frame_or_two_is_not_followed():
  """Turning at a crossing, the model now and then says "straight on" for a moment."""
  roads = AR.RoadFilter()
  for n in range(60):
    before = roads.way
    road = roads.update(turning(n, straight=n in (30, 31, 40)))
    if before is not None:
      assert np.hypot(*(ahead(road, 10.0) - (8.0 * math.sin(1.25), -8.0 * (1.0 - math.cos(1.25))))) < 0.4
  for n in range(60, 80):                           # and what stays is followed
    road = roads.update(replace(turning(n, straight=True), yaw_rate=0.0))
  assert abs(ahead(road, 10.0)[1]) < 0.1


def test_one_wrong_path_after_a_gap_is_not_followed():
  """The time without pictures before it does not make it last."""
  roads = AR.RoadFilter()
  for n in range(60):
    road = roads.update(turning(n))
  before = ahead(road, 10.0)
  road = roads.update(turning(62, straight=True))   # 150 ms later
  assert np.hypot(*(ahead(road, 10.0) - before)) < 0.3


def test_how_far_a_place_is_from_the_path():
  """Between two of its points as well as at one: the path ends at the car ahead in both."""
  way = np.stack([AR.S, 0.0 * AR.S], axis=1)
  for x in np.linspace(5.0, 40.0, 71):
    away, at = AR.nearest(way, x, 1.3)
    assert away == pytest.approx(1.3) and at == pytest.approx(x)


def test_a_car_that_stands_has_a_path_too():
  roads = AR.RoadFilter()
  for n in range(20):
    road = roads.update(replace(seen(n, speed=0.0), path=(0 * XS, 0 * XS, 0 * XS)))
  assert np.isfinite(road.way).all() and np.isfinite(road.path).all() and road.length == 0.0
  assert np.isfinite(roads.at(roads.last.t + 0.05).way).all()


def test_the_road_is_moved_to_the_time_of_the_picture():
  roads = AR.RoadFilter()
  for n in range(30):
    roads.update(seen(n, lead=(30.0, 0.0, -4.0), stop=None))
  now = roads.at(roads.last.t)
  later = roads.at(roads.last.t + 0.05)
  assert later.lead[0] == pytest.approx(now.lead[0] - 0.2, abs=0.03)
  assert roads.at(roads.last.t + 5.0) is None and roads.at(roads.last.t - 5.0) is None
  assert roads.lead.d == pytest.approx(now.lead[0])   # and the filter is as it was


def test_a_road_that_is_not_there_yet_or_no_more():
  assert AR.RoadFilter().at(100.0) is None


def test_on_an_older_picture_only_what_was_known_then():
  """The model goes on while the picture stands still or lags: a car it sees later is not in that picture."""
  roads = AR.RoadFilter()
  for n in range(20):
    roads.update(seen(n, lead=(15.0, 0.0, 0.0) if n > 9 else None))
  assert roads.at(100.0 + 19 * 0.05).lead_m == 15
  old = roads.at(100.0 + 9 * 0.05)
  assert old.lead is None and old.lead_alpha == 0.0
  between = roads.at(100.0 + 9.4 * 0.05)            # by the frame before, moved on
  assert between.lead is None
  assert roads.at(100.0) is None                    # longer ago than it is kept
  roads = AR.RoadFilter()
  roads.update(seen(0))
  road = roads.update(replace(seen(400), rpy=(0.0, 0.06, 0.0)))   # after 20 s it begins anew
  assert road.rpy[1] == pytest.approx(0.06)


# --- what it warns of ------------------------------------------------------------------------------------------------------
def test_coming_too_fast_at_the_car_ahead():
  def drive(distance, closing, frames=60):
    roads, flags = AR.RoadFilter(), []
    for n in range(frames):
      d = distance + closing * n * 0.05
      if d < 4.0:
        break
      flags.append(roads.update(seen(n, lead=(d, 0.0, closing))).close)
    return flags
  assert not any(drive(60.0, -5.0))                 # 0.2 m/s^2 are enough
  assert not any(drive(12.0, -1.0))                 # creeping up in a queue
  hot = drive(30.0, -14.0)
  assert any(hot) and not hot[0]
  roads = AR.RoadFilter()                           # a single wrong reading is not a warning
  flags = [roads.update(seen(n, lead=(30.0, 0.0, -14.0 if n == 30 else -1.0))).close for n in range(60)]
  assert not any(flags)


def test_the_middle_of_the_car_changes_its_mark_and_no_warning():
  """The model begins to see the car while we close in on it: its mark moves over, and the warning comes when it would have."""
  def drive(middle):
    roads, out = AR.RoadFilter(), []
    for n in range(60):
      d = 45.0 - 10.0 * n * 0.05
      new = replace(seen(n, speed=22.0, lead=(d, 1.0, -10.0)), lead_middle=middle if d < 30.0 else None)
      out.append(roads.update(new))
    return out
  plain, moved = drive(None), drive(1.0)
  assert [road.close for road in plain] == [road.close for road in moved] and any(road.close for road in plain)
  assert [road.lead_alpha for road in plain] == [road.lead_alpha for road in moved]
  assert plain[-1].lead[1] == pytest.approx(-1.0, abs=0.05) and moved[-1].lead[1] == pytest.approx(1.0, abs=0.15)


def test_the_stop_line_is_where_the_plan_stops():
  roads = AR.RoadFilter()
  for n in range(40):
    road = roads.update(seen(n, speed=10.0, stop=40.0 - n * 0.5, end=40.0 - n * 0.5))
  assert road.stop_alpha == 1.0 and road.stop == pytest.approx(20.5, abs=0.6)
  for n in range(40, 60):                           # a car stands before it: its own mark is the one that counts
    road = roads.update(seen(n, speed=5.0, stop=20.0, lead=(12.0, 0.0, -5.0)))
  assert road.stop_alpha == 0.0


@pytest.mark.parametrize("name, status, light", [
  ("fcw/permanent", 2, "red"), ("stockAeb/warning", 2, "red"), ("promptDriverDistracted/permanent", 1, "orange"),
  ("driverUnresponsive3/warning", 2, "orange"), ("steerSaturated/warning", 1, "orange"), ("controlsMismatch/immediateDisable", 2, "red"),
  ("laneChangeBlocked/warning", 1, None), ("", 0, None),
])
def test_the_light_of_an_alert(name, status, light):
  assert AR.alert_light(ClusterAlert("a", "b", 1, status, name)) == light


def test_no_alert_no_light():
  assert AR.alert_light(None) is None


# --- from openpilot's messages -----------------------------------------------------------------------------------------------
def messages(**changes):
  def line(y):
    return SimpleNamespace(x=list(XS), y=[y] * 33, z=[1.2] * 33)
  parts = {"model": SimpleNamespace(frameId=7, timestampEof=5_000_000_000, position=line(0.0), laneLines=[line(y) for y in (-5.0, -1.7, 1.7, 5.0)],
                                     laneLineProbs=[0.1, 0.9, 0.9, 0.1]),
               "radar": SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=20.0, yRel=0.4, vRel=-1.0)),
               "calibration": SimpleNamespace(rpyCalib=[0.0, 0.03, 0.01], height=[1.4]),
               "odometry": SimpleNamespace(trans=[15.0, 0.1, 0.0], rot=[0.0, 0.0, 0.02]), "plan": SimpleNamespace(trafficState=0), "speed": 15.0}
  return {**parts, **changes}


def test_what_is_read_from_the_messages():
  new = AR.read_input(**messages())
  assert (new.frame_id, new.t, new.lead, new.stop, new.yaw_rate, new.side_speed) == (7, 5.0, (20.0, 0.4, -1.0), None, 0.02, 0.1)
  assert AR.read_input(**messages(plan=SimpleNamespace(trafficState=1))).stop == pytest.approx(XS[31])
  alone = AR.read_input(**messages(radar=None, odometry=None, plan=None))
  assert alone.lead is None and alone.yaw_rate == 0.0


def test_the_car_ahead_is_where_the_model_sees_its_middle():
  """The radar tells the place of what reflects, often a corner of the car."""
  def middle(**lead):
    model = SimpleNamespace(**vars(messages()["model"]), leadsV3=[SimpleNamespace(**{"prob": 0.95, "x": [21.5], "y": [0.5], **lead})])
    new = AR.read_input(**messages(model=model))
    assert new.lead == (20.0, 0.4, -1.0)            # what the radar says stays as it is
    return new.lead_middle
  assert middle() == 0.5
  assert middle(prob=0.3) is middle(x=[30.0]) is middle(y=[3.0]) is middle(y=[math.nan]) is None   # not seen, or another car


def test_messages_that_say_nothing_usable():
  model = messages()["model"]
  bad = SimpleNamespace(**{**vars(model), "laneLineProbs": [0.1, math.nan, 0.9, 0.1]})
  empty = SimpleNamespace(**{**vars(model), "position": SimpleNamespace(x=[], y=[], z=[])})
  for changes in ({"calibration": None}, {"calibration": SimpleNamespace(rpyCalib=[], height=[])}, {"model": bad}, {"model": empty},
                  {"speed": math.nan}, {"radar": SimpleNamespace(leadOne=SimpleNamespace(status=True, dRel=math.inf, yRel=0.0, vRel=0.0))}):
    assert AR.read_input(**messages(**changes)) is None


# --- the mode ----------------------------------------------------------------------------------------------------------------
def test_the_messages_are_read_only_in_that_mode():
  from cluster_live import OpenpilotLiveSource
  live = object.__new__(OpenpilotLiveSource)
  parts = messages()
  live.sm = {"modelV2": parts["model"], "radarState": parts["radar"], "liveCalibration": parts["calibration"],
             "cameraOdometry": parts["odometry"], "longitudinalPlan": parts["plan"], "carState": SimpleNamespace(vEgo=15.0)}
  alive = dict.fromkeys(live.sm, True)
  live._service_alive = live._service_valid = alive.get
  state = base_state()
  assert live._with_ar(state).ar is None
  live.ar_mode = True
  assert live._with_ar(state).ar.frame_id == 7
  assert live._with_ar(state).ar is live._with_ar(state).ar   # read once per frame of the model
  alive["modelV2"] = False
  assert live._with_ar(state).ar is None


# --- drawn --------------------------------------------------------------------------------------------------------------------
class Video:
  def __init__(self):
    self.frame, self.closed = None, False

  def latest(self):
    return self.frame

  def close(self):
    self.closed = True

  def show(self, n, light=90.0, size=(1344, 760)):
    w, h = size
    luma = np.tile(np.linspace(40, 200, w, dtype=np.uint8), (h, 1))
    chroma = np.full((h // 2, w // 2), 128, np.uint8)
    self.frame = AR.Picture(n, 100.0 + n * 0.05, size, (luma, chroma, chroma), (w, w // 2, w // 2), 0.0, light, time.monotonic())


@pytest.fixture
def screen(renderer_class, monkeypatch):  # noqa: F811
  made, videos = [], []

  def make(video=True):
    def open_video():
      if not video:
        raise OSError("no camera")
      videos.append(Video())
      return videos[-1]
    monkeypatch.setattr(AR, "open_video", open_video)
    renderer = renderer_class(1920, 480)
    renderer.set_screen_mode(10)
    renderer.__dict__["_l3_roads"] = RoadMapView(RoadFeed(start=False))
    clock, asked = [100.0], [False]
    renderer.ask = lambda on: asked.__setitem__(0, on)     # ClusterHudCameraViewMode
    renderer._l2_now, renderer._l3_epoch = lambda: clock[0], lambda: 1766685600.0
    renderer.open(hidden=True)
    made.append(renderer)

    def draw(state, frames=1, show=None):
      for _ in range(frames):
        clock[0] += 0.05
        state = replace(state, onroad=True, camera_view_mode=2 if asked[0] else 0)
        if show is not None:
          videos[-1].show(show)
        with renderer.render_to_rgba_buffer(state) as (buffer, w, h):
          picture = np.frombuffer(buffer, np.uint8, w * h * 4).reshape(h, w, 4)[..., :3].astype(int)
      return picture
    return renderer, draw, videos
  yield make
  for renderer in made:
    renderer.close()


@RENDER
def test_without_a_picture_the_mode_is_the_custom_cluster(screen):
  state = base_state(speed_kph=50.0, right_blindspot=True)
  renderer, draw, _ = screen(video=False)
  plain = draw(state, 30)
  renderer.ask(True)
  assert np.abs(draw(state, 30) - plain).max() <= 1
  assert renderer._ar.video is None


@RENDER
def test_the_picture_comes_and_goes(screen):
  state = base_state(speed_kph=50.0)
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.ask(True)
  assert np.abs(draw(state, 3) - plain).max() <= 1  # asked for, but none there yet
  withit = draw(replace(state, ar=seen(1)), 20, show=1)
  assert np.abs(withit - plain)[150:300, 700:1200].mean() > 20 and renderer._ar_amount() == 1.0
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 5.0)
  assert np.abs(draw(state, 20) - plain).max() <= 1  # no pictures any more: the drawn scene is back
  draw(replace(state, ar=seen(2)), 20, show=2)
  renderer.ask(False)
  assert np.abs(draw(state, 20) - plain).max() <= 1 and videos[0].closed
  renderer.ask(True)
  draw(state)
  assert len(videos) == 2


@RENDER
def test_the_pictures_colours(screen):
  """BT.601, limited range: 235/128/128 is white, 81/90/240 red."""
  renderer, draw, videos = screen()
  renderer.ask(True)
  draw(base_state())
  for yuv, rgb in (((235, 128, 128), (240, 240, 240)), ((81, 90, 240), (240, 0, 0)), ((16, 128, 128), (0, 0, 0))):
    for _ in range(12):
      videos[-1].show(1)
      planes = tuple(np.full_like(plane, value) for plane, value in zip(videos[-1].frame.planes, yuv, strict=True))
      videos[-1].frame = replace(videos[-1].frame, frame_id=sum(yuv), planes=planes)
      picture = draw(base_state())
    assert np.abs(picture[215, 960] - rgb).max() <= 8, yuv


@RENDER
def test_the_warnings_are_seen(screen):
  renderer, draw, _ = screen()
  renderer.ask(True)
  state = base_state(speed_kph=50.0, cruise_display_state="engaged", ar=seen(1, lead=(20.0, 0.0, -1.0)))
  draw(state)
  calm = draw(state, 25, show=1)
  blind = draw(replace(state, left_blindspot=True), 25, show=1)
  change = (blind - calm)[380:470, 420:640].mean(axis=(0, 1))
  assert change[0] > 15 > change[2]                 # orange, on that side only
  assert np.abs(blind - calm)[380:470, 1300:1500].mean() < 2
  crash = draw(replace(state, alert=ClusterAlert("BRAKE!", "Risk of Collision", 2, 2, "fcw/permanent")), 25, show=1)
  assert (crash - calm)[200:400, :60, 0].mean() > 60 and (crash - calm)[200:400, -60:, 0].mean() > 60
  look = draw(replace(state, alert=ClusterAlert("Pay Attention", "", 1, 1, "promptDriverDistracted/permanent")), 25, show=1)
  assert (look - calm)[200:400, :60, 0].mean() > 40


@RENDER
def test_every_state_draws_over_the_picture(screen):
  """Any of them with the other: nothing raises, whatever the model, the radar and the navigation say."""
  renderer, draw, _ = screen()
  renderer.ask(True)
  turn = HudRouteGuidance(60, 2, "국제대로", 12466, 1127, "navdy", turn_type=13)
  draw(base_state())
  for n, changes in enumerate((
      {"ar": None}, {"ar": seen(1, probs=(0.0, 0.0, 0.0, 0.0))}, {"ar": seen(2, end=0.5, stop=0.0, speed=0.0)},
      {"ar": seen(3, stop=25.0)}, {"ar": seen(4, lead=(0.0, 0.0, 0.0))}, {"ar": seen(5, lead=(150.0, 9.0, -30.0))},
      {"ar": seen(6), "route_guidance": turn}, {"ar": seen(7, lead=(15.0, 0.0, 0.0)), "route_guidance": replace(turn, turn_info=1, turn_distance_m=1)},
      {"ar": seen(8, curve=0.03), "left_signal": True, "right_signal": True, "left_blindspot": True, "right_blindspot": True},
      {"ar": replace(seen(9), rpy=(0.1, 0.3, -0.3))}, {"ar": seen(10), "gear_text": "R"}, {"ar": seen(11), "lane_change": "left"})):
    draw(base_state(speed_kph=40.0, **changes), 4, show=n + 1)


@RENDER
def test_a_picture_of_a_camera_it_does_not_know_is_not_drawn(screen):
  renderer, draw, videos = screen()
  renderer.ask(True)
  draw(base_state())
  videos[-1].show(1, size=(640, 480))
  draw(base_state(ar=seen(1)), 15)
  assert renderer._ar_amount() == 0.0


def test_a_reader_that_has_ended_is_made_anew(monkeypatch):
  import cluster_ar_draw as D
  made, now = [], [500.0]
  monkeypatch.setattr(AR, "open_video", lambda: made.append(Video()) or made[-1])
  monkeypatch.setattr(D.time, "monotonic", lambda: now[0])
  view, state = D.ArView(), base_state()
  view.update(state, 1.0, True)
  made[0].failed = True
  for n in range(210):
    now[0] += 0.05
    view.update(state, 1.0 + n * 0.05, True)
    assert made[0].closed and (len(made) == 1 or now[0] > 509.9)
  assert len(made) == 2 and view.video is made[1] and not made[1].closed


@RENDER
def test_a_picture_that_stands_still_or_lags_is_not_shown_as_if_it_were_now(screen):
  state = base_state(speed_kph=50.0)
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.ask(True)
  draw(state)
  for n in range(20):
    draw(replace(state, ar=seen(n, lead=(30.0, 0.0, 0.0))), show=n)
  ar = renderer._ar
  assert renderer._ar_amount() == 1.0 and ar.on_road == 1.0
  for n in range(20, 23):                           # 0.15 s without a new one, while the car ahead brakes hard
    draw(replace(state, ar=seen(n, lead=(12.0, 0.0, 0.0))))
    assert ar.on_road == 1.0 and ar.road.lead_m == 30
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 0.32)
  draw(replace(state, ar=seen(23, lead=(12.0, 0.0, 0.0))))
  assert renderer._ar_amount() == 1.0 and ar.on_road == 0.0 and not ar.marks           # at once
  videos[0].frame = replace(videos[0].frame, taken=time.monotonic() - 0.48)
  assert np.abs(draw(state, 10) - plain).max() <= 1
  for n in range(30, 60):                           # they come 0.4 s late: the road behind the panel, nothing drawn on it
    videos[0].show(n - 8)
    draw(replace(state, ar=seen(n, lead=(12.0, 0.0, 0.0))))
  assert renderer._ar_amount() == 1.0 and ar.on_road == 0.0 and not ar.marks
  for n in range(60, 90):                           # they come, but 1.75 s late
    videos[0].show(n - 35)
    draw(replace(state, ar=seen(n)))
  assert renderer._ar_amount() == 0.0


@RENDER
def test_a_car_beside_us_is_shown_without_the_model_too(screen):
  renderer, draw, _ = screen()
  renderer.ask(True)
  state = base_state(speed_kph=50.0)
  draw(state)
  free = draw(state, 30, show=1)
  beside = draw(replace(state, left_blindspot=True), 30, show=1)
  assert (beside - free)[200:280, 5:60, 0].mean() > 15 and np.abs(beside - free)[200:280, 1800:].max() <= 1
  hit = draw(replace(state, left_blindspot=True, left_signal=True), 30, show=1)
  assert (hit - free)[0:5, 200:900, 0].mean() > 40


@RENDER
def test_another_layout_ends_the_camera(screen):
  renderer, draw, videos = screen()
  renderer.ask(True)
  state = base_state(speed_kph=50.0, ar=seen(1))
  draw(state)
  draw(state, 15, show=1)
  renderer.set_screen_mode(8)
  draw(state)
  assert videos[0].closed and "_ar" not in vars(renderer)
  renderer.set_screen_mode(10)
  draw(state)
  draw(state, 15, show=1)
  assert len(videos) == 2 and renderer._ar_amount() == 1.0


@RENDER
def test_a_graphics_card_that_cannot_draw_it_keeps_the_drawn_road(screen, monkeypatch):
  import cluster_ar_draw as D
  state = base_state(speed_kph=50.0, ar=seen(1))
  renderer, draw, videos = screen()
  plain = draw(state, 30)
  renderer.ask(True)
  draw(state)
  draw(state, 15, show=1)
  assert renderer._ar_amount() == 1.0
  renderer._ar.picture.close()
  monkeypatch.setattr(D, "PICTURE_FRAGMENT", D.PICTURE_FRAGMENT.replace("night", "other"))
  assert np.abs(draw(state, 5, show=2) - plain).max() <= 1
  monkeypatch.undo()
  renderer._ar.broken = 0.0
  draw(state, 15, show=3)
  assert renderer._ar_amount() == 1.0


@RENDER
def test_more_than_one_buffer_of_triangles_is_drawn_to_the_last(screen):
  import cluster_ar_draw as D
  import pyray as rl
  renderer, draw, _ = screen(video=False)
  draw(base_state())
  canvas = D.Canvas()

  def scene(state, view):
    y = np.linspace(0.0, 100.0, 2 * D.MAX_VERTICES // 6 + 2)
    canvas.grid(np.stack(np.meshgrid([0.0, 100.0], y), axis=2), np.full((len(y), 2, 4), (9.0, 9.0, 9.0, 255.0)))
    canvas.grid(np.array([[[300.0, 200.0], [400.0, 200.0]], [[300.0, 300.0], [400.0, 300.0]]]), np.full((2, 2, 4), (255.0, 0.0, 0.0, 255.0)))
    canvas.draw()
  renderer._l3_alert = scene
  assert tuple(draw(base_state())[250, 350]) == (255, 0, 0)
  canvas.close()
  del renderer._l3_alert
  draw(base_state())
  assert rl.is_window_ready()




def test_the_comma_s_own_camera_is_drawn_where_it_is_told(monkeypatch):
  """ArRoadVideo: the picture stays on the GPU, and what latest() told of is what draw() shows."""
  rl = pytest.importorskip("pyray")
  import cluster_live_camera as CAM
  frame = SimpleNamespace(width=1344, height=760)
  polls, drawn = [], []

  class Camera:
    _zero_copy, _frame, _frame_id, _frame_eof, _last_frame_at, _last_frame_poll = True, None, None, 0.0, 0.0, 9e9

    def _ensure_connection(self, now):
      return True

    def _poll_frame(self, now):
      polls.append(self._last_frame_poll)
      self._frame, self._frame_id, self._frame_eof, self._last_frame_at = frame, 7, 12.5, now

    def _draw_zero_copy(self, source, destination, tint):
      drawn.append((source.width, source.height, destination.x, tint.a))
      return True
  monkeypatch.setattr(CAM, "LiveRoadCamera", Camera)
  video = AR.open_video()
  assert not video.draw(rl.Rectangle(0, 0, 1, 1), 1.0)
  picture = video.latest()
  assert (picture.frame_id, picture.t, picture.size, picture.planes) == (7, 12.5, (1344, 760), ()) and polls == [0.0]
  assert video.latest() is picture
  assert video.draw(rl.Rectangle(-5, 0, 1930, 900), 0.5) and drawn == [(1344.0, 760.0, -5.0, 127)]


def test_the_camera_is_asked_for_by_the_view_mode_and_only_while_the_car_is_on(renderer_class):  # noqa: F811
  renderer = object.__new__(renderer_class)
  wanted = [renderer._ar_wanted(base_state(onroad=on, camera_view_mode=mode)) for on in (True, False) for mode in range(5)]
  assert wanted == [False, False, True, True, True] + [False] * 5


@RENDER
def test_a_picture_from_camerad_reaches_the_panel(screen, monkeypatch):
  """The real reader over a camerad that is made up: NV12 with a stride, half faded in and whole."""
  import cluster_live_camera as CAM
  w, h, stride = 1344, 760, 1408
  data = np.full(stride * h * 3 // 2, 128, np.uint8)
  data[: stride * h] = 200
  sent = [0]

  class Client:
    num_buffers, width, height, timestamp_eof, frame_id = 4, w, h, 0, 0

    def __init__(self, *_args, **_kwargs):
      self.on = False

    def is_connected(self):
      return self.on

    def connect(self, _block):
      self.on = True
      return True

    @staticmethod
    def available_streams(*_args, **_kwargs):
      return {0}

    def recv(self, timeout_ms=0):
      sent[0] += 1
      self.frame_id, self.timestamp_eof = sent[0], int((100.0 + sent[0] * 0.05) * 1e9)
      return SimpleNamespace(idx=sent[0] % 4, width=w, height=h, stride=stride, uv_offset=stride * h, data=data)
  monkeypatch.setitem(sys.modules, "msgq.visionipc", SimpleNamespace(
    VisionIpcClient=Client, VisionStreamType=SimpleNamespace(VISION_STREAM_ROAD=0, VISION_STREAM_WIDE_ROAD=1)))
  renderer, draw, _ = screen()
  monkeypatch.setattr(AR, "open_video", CAM.ArRoadVideo)
  state = base_state(speed_kph=50.0)
  plain = draw(state, 20)[215, 960]
  renderer.ask(True)
  part = draw(state, 6)[215, 960]
  assert 0.0 < renderer._ar_amount() < 1.0
  whole = draw(state, 20)[215, 960]
  assert renderer._ar_amount() == 1.0 and np.abs(whole - 204).max() <= 12, whole
  assert (plain < part).all() and (part < whole).all()
