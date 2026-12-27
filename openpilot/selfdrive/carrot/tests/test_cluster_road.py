"""ClusterHudDisplayMode 3's own road: what is painted on it (roadMarks), the traffic light, the lanes and the posts."""
import json
import math
import os
import sys
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

CARROT_DIR = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(CARROT_DIR / "cluster"), str(CARROT_DIR / "cluster/tests"), str(Path(__file__).resolve().parent)]

import cluster_road as R
import cluster_roadmarks as M
from cluster_models import HudRouteGuidance, HudTrafficSignal, LaneMarking, ModelPathPoint
from roadmarks_recording import Recording
from test_cluster_layout3 import base_state, renderer_class  # noqa: F401  (the fixture)

RENDER = pytest.mark.skipif(os.environ.get("CLUSTER_RENDER_TESTS") != "1", reason="needs a GL window; set CLUSTER_RENDER_TESTS=1")
SIDES = (-5.25, -1.75, 1.75, 5.25)
WIDTH = 3.5


def box(x0, x1, y0, y1):
  return [x0, y0, x1, y0, x1, y1, x0, y1]


def mark(name, kind, xy, color="white", alpha=1.0):
  return dict(id=name, kind=kind, color=color, alpha=alpha, xy=xy)


def line(place, style="solid", color="white", alpha=1.0, edge=False):
  return dict(place=place, style=style, color=color, alpha=alpha, edge=edge)


# the second of four lanes, the center line left of the first, one oncoming lane
ROAD = (line(-2, edge=True), line(-1, "doubleSolid", "yellow"), line(0, "dashed"), line(1, "dashed"), line(2, "solid", "blue"), line(3, edge=True))


def middle(offset=0.0, curve=0.0):
  return [v for x in range(-10, 101, 5) for v in (float(x), offset + curve * x * x)]


def message(eof=100.0, speed=0.0, yaw=0.0, marks=(), lines=(), count=0, index=0, posts=(), valid=True, center=None, gaps=()):
  return dict(frameId=1, timestampEof=int(eof * 1e9), valid=valid, speed=speed, yawRate=yaw, marks=list(marks), lines=list(lines),
              laneCount=count, laneIndex=index, posts=list(posts), laneWidth=WIDTH, center=(middle() if center is None else center) if lines else [],
              open=list(gaps))


def told(eof=100.0, lag=0.0, **parts):
  return M.read_message(message(eof, **parts), eof + lag, lag)


def straight(y, far=100):
  return tuple(ModelPathPoint(float(x), y) for x in range(0, far + 1, 5))


def road(**changes):
  lanes = tuple(LaneMarking(0.0, style="solid", model_points=straight(y)) for y in SIDES)
  return base_state(**{"lanes": lanes, "model_path": straight(0.0), **changes})


def run(view, state, start, seconds, dt=0.02):
  """The frames until then."""
  now = start
  for _ in range(round(seconds / dt)):
    now += dt
    view.update(state, now)
  return now


# --- the message -----------------------------------------------------------------------------------------------------
def test_the_message_is_read_the_same_from_capnp_and_from_a_dict():
  from openpilot.cereal import log
  data = message(speed=12.5, yaw=0.01, marks=[mark(7, "crosswalk", box(10, 14, -1, -0.5)), mark(8, "arrow", box(5, 9, 0, 1), "yellow", 0.5)],
                 lines=ROAD, center=middle(0.2), gaps=(9.6, 14.4), count=4, index=2, posts=[dict(id=3, x=9.0, y=-5.0, height=0.75, alpha=1.0, striped=True)])
  sent = log.Event.new_message(roadMarks=data).to_bytes()
  with log.Event.from_bytes(sent) as event:
    a = M.read_message(event.roadMarks, 5.0, 0.08, 4.9)
  b = M.read_message(json.loads(json.dumps(data)), 5.0, 0.08, 4.9)
  for got in (a, b):
    assert (got.lane_count, got.lane_index, got.received, got.at) == (4, 2, 5.0, pytest.approx(4.82))
    assert [(m.id, m.kind, m.color, m.alpha) for m in got.marks] == [(7, "crosswalk", "white", 1.0), (8, "arrow", "yellow", 0.5)]
    assert [(v.place, v.style, v.color, v.edge) for v in got.lines][:2] == [(-2, "solid", "white", True), (-1, "doubleSolid", "yellow", False)]
    assert got.lane_width == WIDTH and got.center[[0, -1], 0].tolist() == [-10.0, 100.0] and np.allclose(got.center[:, 1], 0.2)
    assert got.open == (pytest.approx((9.6, 14.4)),)
    assert got.posts[0].striped and got.posts[0].height == 0.75
  assert np.allclose(a.marks[0].xy, b.marks[0].xy) and (b.marks[0].cx, b.marks[0].cy) == (12.0, -0.75)


def test_what_is_not_sound_is_left_out():
  assert told(valid=False) is None and told(speed=math.nan) is None
  got = told(marks=[mark(1, "crosswalk", [1.0, 2.0, 3.0]), mark(2, "arrow", box(1, math.nan, 0, 1)), mark(3, "arrow", box(1, 2, 0, 1), alpha=0.0),
                    mark(4, "unheardOf", box(1, 2, 0, 1)), mark(5, "arrow", box(1, 2, 0, 1))], count=4, index=5)
  assert [m.id for m in got.marks] == [5]
  assert (got.lane_count, got.lane_index) == (0, 0)            # no number rather than a wrong one
  assert told(lines=[line(0, "unheardOf"), line(1), line(1, "dashed"), line(2, alpha=0.0)]).lines == (M.LineTold(1, "solid", "white", 1.0, False),)
  for center in ([], [0.0, 0.0, 5.0, math.nan], [0.0, 0.0, 3.0, 0.0]):       # no way to put the lines beside
    assert told(lines=ROAD, center=center).lines == ()


def test_the_middle_of_the_lane_is_made_smooth():
  got = told(lines=ROAD, center=middle(curve=0.004)).center
  assert np.abs(got[:, 1] - 0.004 * got[:, 0] ** 2)[4:-4].max() < 0.02 and np.diff(got[:, 0]).max() < 2.6


# --- it moves with the car, and it goes ------------------------------------------------------------------------------
def test_between_two_messages_the_marks_come_nearer_by_the_speed():
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))]))
  assert view.update(state, 100.0)
  assert view.now.seen(view.paint.shapes.points)[:, 0].min() == pytest.approx(30.0)
  run(view, state, 100.0, 0.1)
  seen = view.now.seen(view.paint.shapes.points)
  assert seen[:, 0].min() == pytest.approx(29.0, abs=0.01) and np.abs(seen[:, 1]).max() == pytest.approx(1.0, abs=0.01)


def test_in_a_left_turn_they_go_to_the_right():
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, yaw=0.5, marks=[mark(1, "stopLine", box(20, 20.5, -1, 1))]))
  view.update(state, 100.0)
  run(view, state, 100.0, 0.2)
  assert view.now.seen(view.paint.shapes.points)[:, 1].mean() > 1.5


def test_the_next_message_does_not_make_them_jump():
  """Told 0.6 m from where it was drawn, it glides there."""
  view = M.RoadMarksView()
  view.update(road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))])), 100.0)
  run(view, road(road_marks=told(speed=10.0, marks=[mark(1, "crosswalk", box(30, 34, -1, 1))])), 100.0, 0.1)

  def nearest():
    layer = view.paint
    return float(view.now.seen(layer.shapes.points + layer.off[layer.shapes.owner])[:, 0].min())
  was = nearest()
  state = road(road_marks=told(100.1, speed=10.0, marks=[mark(1, "crosswalk", box(29.6, 33.6, -1, 1))]))
  places = [was]
  for i in range(40):
    view.update(state, 100.1 + 0.01 * (i + 1))
    places.append(nearest())
  steps = -np.diff(places)
  assert np.abs(steps - 0.1).max() < 0.07 and places[-1] == pytest.approx(29.6 - 4.0, abs=0.1)


def test_without_new_messages_all_of_it_goes():
  view = M.RoadMarksView()
  state = road(road_marks=told(marks=[mark(1, "crosswalk", box(30, 34, -1, 1))], lines=ROAD, count=3, index=1))
  now = run(view, state, 100.0, 0.45)
  assert view.amount == view.road == 1.0 and len(view.lines) == 6
  now = run(view, state, now, 0.15)
  assert 0.0 < view.amount < 1.0                              # softly
  run(view, state, now, 0.5)
  assert view.amount == 0.0 and view.paint is None and not view.update(state, 101.2)
  assert not M.RoadMarksView().update(road(), 100.0)      # and there was nothing without one


# --- the lines -------------------------------------------------------------------------------------------------------
def strands(view, travel=0.0):
  """What cluster_road_draw paints beside the middle: ({off: (dashed, colour, alpha)}, solid runs, dashed runs)."""
  from cluster_road_draw import RoadDrawMixin
  got = []
  keep = R.road_lines
  R.road_lines = lambda _middle, given, _solid, _dashed: got.extend(given) or []
  try:
    RoadDrawMixin._road_told_lines(None, None, None, view, None, None, view.road)
  finally:
    R.road_lines = keep
  runs = [[(a, b, seen) for a, b, seen in M.without(whole, view.open_now())] for whole in ([(R.NEAR_M, R.FAR_M, 1.0)], R.dash_runs(travel))]
  return {round(off, 3): (dashed, tuple(round(v) for v in color), round(alpha, 3)) for off, dashed, color, alpha in got}, *runs


def after(seconds=0.4, **parts):
  view = M.RoadMarksView()
  run(view, road(road_marks=told(**parts)), 100.0 - 0.02, seconds + 0.02)
  return view


def test_the_lines_stand_a_lane_apart_in_their_colours():
  got, _solid, _dashed = strands(after(lines=ROAD))
  half = 0.5 * R.DOUBLE_M
  assert sorted(got) == pytest.approx([-8.75, -5.25 - half, -5.25 + half, -1.75, 1.75, 5.25, 8.75], abs=1e-3)
  assert got[-1.75] == (True, R.PAINT["white"], R.LINE_ALPHA) and got[5.25] == (False, R.PAINT["blue"], R.LINE_ALPHA)
  assert got[round(-5.25 - half, 3)][:2] == got[round(-5.25 + half, 3)][:2] == (False, R.PAINT["yellow"])


def test_a_style_has_its_strands_from_left_to_right():
  got, *_ = strands(after(lines=[line(0, "solidDashed"), line(1, "dashedSolid")]))
  assert [got[off][0] for off in sorted(got)] == [False, True, True, False]


def test_all_dashes_are_alike_and_level_and_only_follow_the_way_driven():
  for travel in (0.0, 3.7, 1234.5):
    runs = R.dash_runs(travel)
    assert np.allclose([b - a for a, b, _seen in runs], 3.0) and np.allclose(np.diff([a for a, _b, _seen in runs]), 8.0)
    assert runs[0][0] < R.NEAR_M and runs[-1][1] > R.FAR_M - 8.0 and ((runs[0][0] + travel) / 8.0) % 1.0 == pytest.approx(0.0, abs=1e-6)
  curve = R.Middle(np.array(middle(curve=0.004)).reshape(-1, 2))
  s = np.array([5.0, 30.0, 60.0])
  left, right = curve.beside(s, np.float64(-1.75)), curve.beside(s, np.float64(1.75))
  assert np.allclose(np.hypot(right[0] - left[0], right[1] - left[1]), WIDTH)          # truly parallel in a bend
  own = curve.beside(s, np.float64(0.0))
  assert np.allclose((left[0] + right[0]) * 0.5, own[0]) and np.allclose(own[1], 0.004 * own[0] ** 2, atol=0.03)


def test_no_line_runs_where_the_road_is_open():
  _got, solid, dashed = strands(after(lines=ROAD, gaps=(19.6, 24.4)))
  assert solid == [(R.NEAR_M, pytest.approx(19.6), 1.0), (pytest.approx(24.4), R.FAR_M, 1.0)]
  assert all(b <= 19.61 or a >= 24.39 for a, b, _seen in dashed) and len(dashed) > 14
  view = after(0.1, lines=ROAD, gaps=(19.6, 24.4))
  assert any(0.3 < seen < 0.9 for _a, _b, seen in strands(view)[1])                    # they go softly
  view = after(lines=ROAD, speed=10.0, gaps=(19.6, 24.4))
  assert strands(view)[1][0][1] == pytest.approx(15.6, abs=0.05)                       # and it comes nearer


def test_another_style_or_colour_takes_over_softly():
  view = after(lines=ROAD)
  other = [*ROAD[:2], line(0, "solid", "yellow"), *ROAD[3:5]]
  view.update(road(road_marks=told(100.4, lines=other)), 100.41)
  run(view, road(road_marks=told(100.4, lines=other)), 100.41, 0.14)
  _strands, *_ = strands(view)
  assert set(view.lines[0].styles) == {"solid", "dashed"} and 0.3 < view.lines[0].styles["solid"] < 0.7
  assert R.PAINT["blue"][2] > 0 and 0.0 < view.lines[3].seen < 1.0                     # one that is gone
  run(view, road(road_marks=told(100.4, lines=other)), 100.55, 0.3)
  assert view.lines[0].styles == {"solid": 1.0} and view.lines[0].colors == {"yellow": 1.0} and 3 not in view.lines


def places(view):
  """{colour or edge: metres to the right} 10 m ahead."""
  own = R.Middle(view.middle())
  return {(line.told.color if line.told else None, place): float(own.beside(np.array([10.0]), np.float64((place - 0.5) * view.width))[1][0])
          for place, line in view.lines.items()}


def test_over_into_the_next_lane_the_lines_stay_where_they_are():
  """The car drifts right; from the middle of the line on the message counts from the next lane."""
  view = M.RoadMarksView()
  now, seen = 100.0, []
  for i in range(30):
    side = 0.14 * i                                       # m to the right of the first lane's middle
    over = side > WIDTH * 0.5
    lines = [{**v, "place": v["place"] - over} for v in ROAD]
    state = road(road_marks=told(100.0 + 0.1 * i, speed=10.0, lines=lines, center=middle(WIDTH * over - side)))
    for _ in range(5):
      now += 0.02
      view.update(state, now)
      blue = [y for (color, _place), y in places(view).items() if color == "blue"]
      seen.append((blue[0], len(view.lines), min(line.seen for line in view.lines.values())))
  y = np.array([v[0] for v in seen])
  assert np.abs(np.diff(y)).max() < 0.06 and y[0] == pytest.approx(5.25, abs=0.01) and y[-1] == pytest.approx(5.25 - 4.06, abs=0.25)
  assert {v[1] for v in seen} == {6} and min(v[2] for v in seen) == 1.0                 # and none of them went or came
  assert 1 in view.lines and view.lines[1].told.color == "blue" and view.sides == pytest.approx([-3.0, 2.0], abs=0.01)


def test_the_road_comes_nearer_and_turns_with_the_car():
  view = after(0.3, lines=ROAD, speed=10.0, yaw=0.2)
  y = R.Middle(view.middle()).beside(np.array([30.0]), np.float64(0.0))[1][0]
  assert y == pytest.approx(30.0 * math.tan(0.06), abs=0.3)                             # to the left: the lane goes off to the right


def test_without_a_lane_the_models_own_lines_come_back():
  view = after(lines=ROAD)
  state = road(road_marks=told(100.4, marks=[mark(1, "crosswalk", box(10, 14, 0, 1))]))
  now = run(view, state, 100.4, 0.14)
  assert 0.3 < view.road < 0.7 and view.amount == 1.0
  now = run(view, state, now, 0.3)
  assert view.road == 0.0 and view.paint is not None
  assert run(view, road(road_marks=told(now, lines=ROAD[2:4], center=middle(1.0))), now, 0.1) and 0.0 < view.road < 1.0
  assert set(view.lines) == {0, 1} and places(view)["white", 0] == pytest.approx(1.0 - 1.75, abs=0.02)      # afresh, from nowhere


# --- the traffic light -----------------------------------------------------------------------------------------------
def test_green_is_shown_only_when_it_is_known_to_be_one():
  """trafficState 2 only says that the model means to drive on, on an open road nearly always."""
  rule = M.SignalRule()
  assert all(rule.lamp(2, 0, None, t * 0.1) is None for t in range(100))
  assert rule.lamp(1, 0, None, 10.0) == M.RED                             # at once
  assert rule.lamp(2, 0, None, 10.1) == M.GREEN and rule.lamp(2, 0, None, 12.0) == M.GREEN       # just after red, for 2 s
  assert rule.lamp(2, 0, None, 12.2) is None
  assert rule.lamp(2, 2, None, 13.0) == M.GREEN                           # the camera sees it
  assert rule.lamp(0, 0, "green", 14.0) == M.GREEN                        # the navigation says so
  assert rule.lamp(0, 0, "red", 15.0) is None and rule.lamp(0, 1, None, 15.1) is None
  assert rule.lamp(2, 0, None, 16.0) is None


def lit(view, state, now, seconds):
  light = None
  for _ in range(round(seconds / 0.02)):
    now += 0.02
    view.update(state, now)
    light = view.light(state, state.model_path, now, 0.02)
  return light, now


def test_the_light_fades_and_stands_over_the_stop_line():
  view = M.RoadMarksView()
  state = road(road_marks=told(marks=[mark(1, "stopLine", box(24, 24.5, -5, 5))]), road_signal=(1, 0))
  light, now = lit(view, state, 100.0, 0.1)
  assert 0.1 < light.alpha < 0.6
  light, now = lit(view, state, now, 0.3)
  assert light.alpha == 1.0 and light.lamps == (1.0, 0.0, 0.0) and light.forward == pytest.approx(24.25, abs=0.1)
  light, now = lit(view, replace(state, road_signal=(0, 0)), now, 0.4)
  assert light is None


def test_the_light_needs_no_road_marks():
  state = road(road_signal=(1, 0), model_path=straight(0.0, 40), speed_kph=0.0)
  light, _now = lit(M.RoadMarksView(), state, 100.0, 0.5)
  assert light.alpha == 1.0 and 38.0 < light.forward < 45.0               # where the model means to stop


def test_the_seconds_left_are_the_navigations():
  state = road(road_signal=(1, 1), nav_signal=HudTrafficSignal("red", 12, 100.0))
  light, _now = lit(M.RoadMarksView(), state, 100.0, 0.4)
  assert light.seconds == 12
  light, _now = lit(M.RoadMarksView(), replace(state, nav_signal=HudTrafficSignal("green", 12, 100.0)), 100.0, 0.4)
  assert light.lamps[0] == 1.0 and light.seconds == 0                     # not the seconds of another lamp


# --- which lane ------------------------------------------------------------------------------------------------------
def test_the_lane_is_shown_only_when_both_numbers_are_known():
  strip = M.LaneStrip()
  assert not strip.update(0, 0, 0.1)
  for _ in range(20):
    strip.update(4, 2, 0.05)
  assert strip.alpha == 1.0 and strip.words[1] == "2차로 / 4" and strip.fields[:4] == [1.0] * 4 and strip.place == pytest.approx(1.0)
  strip.update(4, 3, 0.1)
  assert 1.0 < strip.place < 2.0                                          # it goes over in 0.3 s
  for _ in range(5):
    strip.update(4, 3, 0.1)
  assert strip.place == pytest.approx(2.0) and strip.words[1] == "3차로 / 4"
  for _ in range(5):
    strip.update(0, 0, 0.1)
  assert strip.alpha == 0.0


# --- posts, and the way it is projected ------------------------------------------------------------------------------
def test_the_posts_move_and_go_like_the_marks():
  def post(name, x):
    return dict(id=name, x=x, y=-5.0, height=0.75, alpha=1.0, striped=True)
  view = M.RoadMarksView()
  state = road(road_marks=told(speed=10.0, posts=[post(1, 12.0), post(2, 15.0)]))
  run(view, state, 100.0 - 0.02, 0.32)
  place, alpha = R.post_order(view)
  assert place[:, 0].tolist() == pytest.approx([9.0, 12.0], abs=0.05) and alpha.min() > 0.9
  state = road(road_marks=told(100.3, speed=10.0, posts=[post(2, 12.0)]))
  run(view, state, 100.3, 0.4)
  place, alpha = R.post_order(view)
  assert view.posts.ids[0] == 2 and alpha[0] > 0.95 and (len(alpha) == 1 or alpha[1] < 0.2)


def test_the_road_is_seen_from_high_behind_with_our_car_small():
  x, y = R.project(np.array([R.REAR_M, 60.0, 1e6]), np.array([0.0, 0.0, 0.0]))[..., 0], R.project(np.array([R.REAR_M, 60.0, 1e6]), np.zeros(3))[..., 1]
  assert np.allclose(x, 960.0) and y[0] == pytest.approx(R.EGO_Y) and 0.2 < y[2] / 462.0 < 0.3 and y[2] < y[1] < y[0]


def test_every_outline_is_covered_once():
  arrow = np.array([(0, -.08), (3.0, -.08), (3.0, -.38), (5.0, 0), (3.0, .38), (3.0, .08), (0, .08)])
  rings = [np.array(box(10, 14, 0, 0.45)).reshape(-1, 2), arrow + (20, 1), arrow[::-1] + (30, 1), np.array(box(0, 30, -8, -5)).reshape(-1, 2),
           np.array([(0, 0), (8, 0), (8, 3), (5, 3), (5, 1), (3, 1), (3, 3), (0, 3)], float) + (40, 0)]
  shapes = M.Shapes(rings)

  def area(ring):
    after = np.roll(ring, -1, axis=0)
    return abs(np.sum(ring[:, 0] * after[:, 1] - ring[:, 1] * after[:, 0])) * 0.5
  surface = shapes.index[(shapes.index < len(shapes.points)).reshape(-1, 3).all(axis=1).repeat(3)].reshape(-1, 3)
  corners = shapes.points[surface]
  a, b = corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
  sizes = np.abs(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]) * 0.5
  for i, ring in enumerate(rings):
    assert sizes[shapes.owner[surface[:, 0]] == i].sum() == pytest.approx(area(ring), rel=0.04), i


# --- live and from the comma -----------------------------------------------------------------------------------------
def live_source(data, **plan):
  from cluster_live import OpenpilotLiveSource
  live = object.__new__(OpenpilotLiveSource)

  class Sub(dict):
    pass
  live.sm = Sub(roadMarks=SimpleNamespace(**data) if data else None, longitudinalPlan=SimpleNamespace(**plan))
  live.sm.logMonoTime = {"roadMarks": int(100.08e9)}
  live.sm.recv_time = {"roadMarks": 100.09}
  live.sm.alive, live.sm.valid = dict.fromkeys(live.sm, True), dict.fromkeys(live.sm, True)
  return live


def as_objects(data):
  return {**data, "marks": [SimpleNamespace(**m) for m in data["marks"]], "lines": [SimpleNamespace(**v) for v in data["lines"]],
          "posts": [SimpleNamespace(**v) for v in data["posts"]]}


def test_the_messages_are_read_only_in_that_mode():
  live = live_source(as_objects(message(marks=[mark(1, "arrow", box(1, 2, 0, 1))], speed=5.0)), trafficState=1, signalObservationColor=2)
  state = base_state()
  assert live._with_road_marks(state) is state
  live.road_marks_mode = True
  got = live._with_road_marks(state)
  assert got.road_signal == (1, 2) and got.road_marks.received == 100.09 and got.road_marks.at == pytest.approx(100.0)
  assert live._with_road_marks(state).road_marks is got.road_marks                 # read once
  live.sm.logMonoTime["roadMarks"] = int(100.18e9)
  assert live._with_road_marks(state).road_marks is not got.road_marks
  live.sm.alive["roadMarks"] = False
  assert live._with_road_marks(state).road_marks is None and live._with_road_marks(state).road_signal == (1, 2)


def test_a_message_that_cannot_be_read_leaves_the_road(capsys):
  live = live_source({"valid": True, "timestampEof": 0}, trafficState=0)
  live.road_marks_mode = True
  for _ in range(3):
    assert live._with_road_marks(base_state()).road_marks is None
  live.sm.logMonoTime["roadMarks"] += 1
  live._with_road_marks(base_state())
  assert capsys.readouterr().out.count("roadMarks cannot be read") == 1


def test_the_live_source_subscribes():
  import cluster_live
  assert "roadMarks" in cluster_live.LIVE_SERVICES_BASE


def test_on_a_jetson_the_picture_has_its_time_by_the_jetsons_clock():
  """There generations has the comma's stamp and logMonoTime the same moment by the Jetson's own clock."""
  live = live_source(as_objects(message(eof=5000.0, speed=5.0)), trafficState=0)
  live.road_marks_mode = True
  live.sm.generations = {"roadMarks": int(5000.3e9)}              # 0.3 s after the picture
  live.sm.logMonoTime, live.sm.recv_time = {"roadMarks": int(100.3e9)}, {"roadMarks": 100.31}
  got = live._with_road_marks(base_state()).road_marks
  assert got.eof == 5000.0 and got.at == pytest.approx(100.0) and got.received == 100.31
  assert live._with_road_marks(base_state()).road_marks is got
  live.sm.generations["roadMarks"] += 1
  assert live._with_road_marks(base_state()).road_marks is not got


# --- drawn -----------------------------------------------------------------------------------------------------------
@pytest.fixture
def screen(renderer_class):  # noqa: F811
  made = []

  def make(layout=3, theme="dark"):
    while made:                         # one window at a time
      made.pop().close()
    renderer = renderer_class(1920, 480, theme_mode=theme)
    renderer.set_display_layout(layout)
    clock = [100.0]
    renderer._l2_now, renderer._l3_epoch = lambda: clock[0], lambda: 1766685600.0
    renderer.open(hidden=True)
    made.append(renderer)

    def draw(state, frames=1, dt=0.05):
      for _ in range(frames):
        clock[0] += dt
        with renderer.render_to_rgba_buffer(state(clock[0]) if callable(state) else state) as (buffer, w, h):
          picture = np.frombuffer(buffer, np.uint8, w * h * 4).reshape(h, w, 4)[..., :3].astype(int)
      assert renderer._ambient_step_errors_logged == set() and "_road_off_until" not in vars(renderer)
      return picture
    return renderer, draw
  yield make
  for renderer in made:
    renderer.close()


def crossing(now, **changes):
  """A new message ten times a second, of a standing car before a crosswalk."""
  eof = math.floor(now * 10.0) / 10.0
  walk = [mark(10 + i, "crosswalk", box(16, 20, -5 + 0.9 * i, -4.55 + 0.9 * i)) for i in range(12)]
  parts = told(eof, marks=[*walk, mark(1, "stopLine", box(13, 13.45, -5, 5))],
               lines=ROAD, gaps=(15.6, 20.4),
               count=4, index=2, posts=[dict(id=100 + i, x=3.0 * i + 4, y=-5.25, height=0.75, alpha=1.0, striped=True) for i in range(10)])
  return road(road_marks=parts, road_signal=(1, 1), cruise_display_state="engaged", left_road_edge_points=straight(-9.0), right_road_edge_points=straight(9.0),
              **changes)


@RENDER
def test_all_of_it_is_on_the_screen_and_goes_again(screen):
  _renderer, draw = screen()
  plain = draw(road(cruise_display_state="engaged", left_road_edge_points=straight(-9.0), right_road_edge_points=straight(9.0)), 30)
  got = draw(crossing, 30)

  def pixel(picture, x, y, up=0.0):
    px, py = R.project(x, y, up)
    return picture[int(round(float(py))), int(round(float(px)))]
  r, g, b = pixel(got, 18.0, -5 + 0.9 * 9 + 0.22)
  assert min(r, g, b) > 180 and pixel(plain, 18.0, -5 + 0.9 * 9 + 0.22).max() < 60        # a bar of the crosswalk
  assert pixel(got, 18.0, -5 + 0.9 * 9 + 0.67).max() < 60                                 # and between two of them
  blue = pixel(got, 4.0, 5.25)
  assert blue[2] > 1.7 * blue[0] and blue[2] > 150
  assert pixel(got, 12.0, 8.75).min() > 100 and pixel(got, 18.0, 8.75).max() < 60          # no line level with the crosswalk
  beam = pixel(got, 8.0, 8.75 + R.EDGE_OUT_M + 0.45)
  assert beam[0] > 40 and beam[0] > beam[2] + 5
  for post in (4.0, 7.0):
    around = [pixel(got, post, -5.25, up) for up in np.linspace(0.05, 0.7, 14)]
    assert any(c[0] > 150 and c[0] > 2 * c[2] for c in around) and any(c.min() > 140 for c in around)     # red and white
  again = draw(replace(crossing(0.0), road_marks=None, road_signal=(0, 0)), 40)
  assert np.abs(again - plain).max() <= 1


@RENDER
def test_the_other_parts_of_the_panel_stay(screen):
  """Nothing outside of the middle field changes with it."""
  _renderer, draw = screen()
  nav = HudRouteGuidance(130, 2, "국제대로", 38900, 2820, "navdy", turn_type=13)
  plain = draw(road(cruise_display_state="engaged", route_guidance=nav), 30)
  got = draw(lambda now: crossing(now, route_guidance=nav), 30)
  other = np.abs(got - plain).max(axis=2)
  other[:, int(R.LEFT) - 1:int(R.RIGHT) + 2] = 0
  assert other.max() <= 1
  assert np.abs(got - plain)[20:110, 790:1130].max() <= 1                                   # the turn


@RENDER
@pytest.mark.parametrize("layout,camera", [(2, False), (3, True)])
def test_layout_2_and_the_camera_mode_know_nothing_of_it(screen, layout, camera):
  renderer, draw = screen(layout)
  renderer.set_ar_mode(camera)
  # they read neither the messages nor the new road
  plain = draw(lambda now: replace(crossing(now), road_marks=None, road_signal=(0, 0)), 20)
  got = draw(crossing, 20)
  assert np.abs(got - plain).max() <= 1 and "_road_canvas" not in vars(renderer)


@RENDER
def test_the_road_is_the_same_dark_one_by_day(screen):
  """All else of this cluster is always dark."""
  pictures = []
  for theme in ("dark", "light"):
    _renderer, draw = screen(theme=theme)
    pictures.append(draw(lambda now: crossing(now, exterior_lamps=2), 20))
  assert np.abs(pictures[0] - pictures[1])[120:462, 604:1316].max() <= 1


@RENDER
def test_a_road_that_cannot_be_drawn_is_layout_2s(screen, capsys):
  renderer, draw = screen()
  draw(crossing, 3)
  renderer._road_things = lambda *_a: 1 / 0
  with pytest.raises(AssertionError):
    draw(crossing)                                            # the panel goes on, with the road off for a while
  assert renderer._ambient_step_errors_logged == set() and "_road_off_until" in vars(renderer)
  assert "Custom cluster road failed" in capsys.readouterr().out


def test_recordings_can_be_played(tmp_path):
  path = tmp_path / "marks.json"
  path.write_text(json.dumps([{"t": 0.2 * i, "msg": message(50.0 + 0.2 * i, marks=[mark(i, "arrow", box(1, 2, 0, 1))])} for i in range(5)]))
  recording = Recording(path)
  assert recording.at(0.0) is None and recording.at(0.5).marks[0].id == 2 and recording.at(100.5, start=100.0).received == pytest.approx(100.48)
