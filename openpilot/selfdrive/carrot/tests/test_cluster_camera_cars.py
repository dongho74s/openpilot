"""The cars around us from the road camera's picture: placing a box on the road, and following it for the monitor."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

CLUSTER = Path(__file__).resolve().parents[1] / "cluster"
sys.path.insert(0, str(CLUSTER))

import cluster_layout2 as L2
from cluster_camera_cars import CameraCars, KEEP_NS, _into
from cluster_models import DetectedVehicle
from cluster_scene import detected_vehicles_with_camera_kinds
from openpilot.selfdrive.carrot.tests.test_cluster_layout2 import base_state
from openpilot.selfdrive.carrot.vehicle_class_shadow import (
  FOCAL_FRACS, LENGTH_M, OVERHANG_M, WHOLE, WIDE_FOCAL_FRACS, WIDE_PART, WIDTH_M, KindTracker, place)

S = 1_000_000_000
CAMERAS = ((1928, 1208), (1344, 760))


def box(forward, lateral, size, pitch=0.0, yaw=0.0, height=1.22, kind="car", wide=False, part=WHOLE):
  """The box a car would have, from the corners of its body and its wheels; the forward transform of place()."""
  w, h = size
  frac, half, us, vs = (WIDE_FOCAL_FRACS if wide else FOCAL_FRACS)[w], WIDTH_M[kind] / 2, [], []
  for x, low in ((forward, height - 0.35), (forward + OVERHANG_M[kind], height), (forward + LENGTH_M[kind], height - 0.35)):
    for y in (lateral - half, lateral + half):
      for z in (low, height - 1.5):
        a, c = x * math.cos(pitch) + z * math.sin(pitch), z * math.cos(pitch) - x * math.sin(pitch)
        a, b = a * math.cos(yaw) - y * math.sin(yaw), a * math.sin(yaw) + y * math.cos(yaw)
        us.append(0.5 + frac * b / a)
        vs.append(0.5 + frac * c / a * w / h)
  l, r, b = max(part[0], min(us)), min(part[0] + part[2], max(us)), min(part[1] + part[2], max(vs))
  return {"kind": kind, "cx": (l + r) / 2, "w": r - l, "bottom": b}


@pytest.mark.parametrize("size", CAMERAS)
@pytest.mark.parametrize("forward,lateral", [(12, 0), (15, 3.5), (15, -3.5), (30, 3.5), (30, -7), (60, -3.5), (60, 0)])
@pytest.mark.parametrize("pitch,yaw", [(0, 0), (0.03, -0.02), (-0.02, 0.03)])
def test_place_finds_the_car(size, forward, lateral, pitch, yaw):
  d = box(forward, lateral, size, pitch, yaw)
  x, y = place(d, *size, (0.0, pitch, yaw), 1.22)
  assert x == pytest.approx(forward, rel=0.08)
  assert y == pytest.approx(lateral, abs=0.6)


def test_a_hill_moves_a_far_car_little():
  d = box(60, 3.5, CAMERAS[0], pitch=0.01)            # 0.6 degrees the calibration knows nothing of
  assert place(d, *CAMERAS[0])[0] == pytest.approx(60, rel=0.2)


def test_place_refuses_what_it_cannot_tell():
  assert place({"kind": "car", "cx": 0.5, "w": 1.0, "bottom": 0.9}, *CAMERAS[0]) is None
  assert place({"kind": "car", "cx": 0.507, "w": 0.982, "bottom": 0.97}, *CAMERAS[0]) is None   # our own hood
  assert place({"kind": "car", "cx": 0.507, "w": 0.982, "bottom": 0.97}, *CAMERAS[1]) is None
  assert place(box(20, 0, CAMERAS[0]), 640, 480) is None                                  # unknown camera
  assert place({"kind": "car", "cx": 0.5, "w": 0.005, "bottom": 0.51}, *CAMERAS[0]) is None   # too far


def record(t, *cars):
  return {"mode": "display_only", "timestamp_eof": int(t * S), "recorded_monotonic_ns": int(t * S), "detections": [
    {"id": i, "voted_kind": kind, "conf": 0.8, "forward": x + 1.52, "lateral": y} for i, kind, x, y in cars]}


def test_shown_from_the_second_sighting_and_moves_between_pictures():
  cars = CameraCars()
  assert cars.update(record(10, (1, "car", 30, 3.5)), 10 * S, 20) == ()
  for k in range(1, 9):
    cars.update(record(10 + k / 2, (1, "car", 30 - k, 3.5)), int((10 + k / 2) * S), 20)   # closing at 2 m/s
  last = record(14, (1, "car", 22, 3.5))
  a, = cars.update(last, 14 * S, 20)
  b, = cars.update(last, int(14.4 * S), 20)
  assert a.estimated and not a.oncoming and a.forward_m == pytest.approx(22, abs=1.0)
  assert a.forward_m - b.forward_m == pytest.approx(0.8, abs=0.3)
  assert cars.update(last, 14 * S + KEEP_NS + 1, 20) == (), "gone from the picture"
  assert cars.update(None, 20 * S, 20) == ()


def lead(x=30.0, y=0.0):
  return DetectedVehicle("L1", x, y, source="radarState", primary=True, absolute_speed_kph=60.0)


def shown(vehicles, *places):
  cars = CameraCars()
  for t in (10, 10.5):
    out = cars.update(record(t, *((i, "car", *p) for i, p in enumerate(places))), int(t * S), 16.7, vehicles)
  return out


def test_the_lead_is_not_drawn_twice():
  assert shown((lead(),), (38, 0.2)) == ()                         # the same car, ranged 8 m off
  assert [o.lateral_m for o in shown((lead(),), (32, 0), (25, 3.6), (40, -3.6))] == [3.6, -3.6]


def state(**kw):
  return base_state(speed_kph=60.0, detected_vehicles=(lead(),), radar_points=(), **kw)


def test_both_monitor_layouts_draw_them():
  objects = shown((lead(),), (25, 3.6), (40, -3.6))
  drawn = {c.key: c for c in L2.car_candidates(state(camera_objects=objects))}
  assert len(drawn) == 3 and drawn["L1"].lead
  assert all(c.estimated for k, c in drawn.items() if k != "L1")
  assert len(detected_vehicles_with_camera_kinds((lead(),), objects)) == 3


@pytest.mark.parametrize("ahead", [False, True])
def test_a_car_ahead_does_not_hide_the_one_beside_us(ahead):
  """The blind-spot car stays: the estimated car 10 m ahead in the same lane is another one."""
  objects = shown((lead(),), (10, 3.6)) if ahead else ()
  smoother = L2.Layout2Smoother()
  view = None
  for k in range(60):
    view = smoother.update(state(camera_objects=objects, right_blindspot=k > 20), 100 + k / 20)
  beside = [c for c in view.cars if c.blindspot and c.forward_m < 5]
  assert len(beside) == 1 and beside[0].lateral_m > 1.6
  assert len(view.cars) == (3 if ahead else 2)


def test_live_source_leaves_cars_with_their_own_sensors_alone():
  import cluster_live
  source = SimpleNamespace(_camera_cars=CameraCars())
  add = cluster_live.OpenpilotLiveSource._with_camera_cars
  radar = state(camera_objects=shown((), (25, 3.6)))
  assert add(source, radar, SimpleNamespace(record=None)) is radar


@pytest.mark.parametrize("period,late", [(0.5, 0.2), (1.3, 0.45), (2.4, 0.7)])
def test_followed_at_the_speed_of_a_comma(period, late):
  """On 2026-12-29 a comma took a picture only every ~3 s, longer than a car was followed: nothing was ever shown.
  With the smaller input about 1.3 s is expected; 2.4 s leaves room for a busy one."""
  tracker, cars, shown, waiting, newest = KindTracker(), CameraCars(), [], None, None
  steps = round(period * 20)
  for i in range(600):
    t = 100 + i / 20
    if i % steps == 0:
      d = {"kind": "car", "conf": 0.9, "cx": 0.7, "w": 0.1, "h": 0.1, "bottom": 0.6, "forward": 21.52, "lateral": 3.5}
      waiting = (t + late, {"mode": "display_only", "timestamp_eof": int(t * S), "detections": tracker.update([d], t)})
    if waiting and t >= waiting[0]:
      newest = waiting[1]
    shown.append(len(cars.update(newest, int(t * S), 16.7)))
  first = shown.index(1)
  assert first <= (period + late) * 20 + 2
  assert all(shown[first:]), "shown without a gap from the second sighting on"


def test_gone_after_two_pictures_without_it():
  cars = CameraCars()
  for t in (10, 11):
    cars.update(record(t, (1, "car", 25, 3.6)), t * S, 16.7)
  assert len(cars.update(record(12), 12 * S, 16.7)) == 1
  assert cars.update(record(13), 13 * S, 16.7) == ()


def car_park(ego_mps=0.0, lead_x=14.1, track_id=None, places=((6.27, -2.71), (6.98, 1.78))):
  """The two cars and the lead of 2026-12-29."""
  first = DetectedVehicle("L1", lead_x, 0.35, source="radarState", primary=True, absolute_speed_kph=0.0, radar_track_id=track_id)
  vehicles = (first, DetectedVehicle("M1", lead_x + 0.2, 0.3, source="modelV2.leadsV3", probability=0.8, absolute_speed_kph=0.0))
  cars = CameraCars()
  for t in (10, 11.5):
    out = cars.around(record(t, *((i, "car", *p) for i, p in enumerate(places))), int(t * S), ego_mps, vehicles)
  return out


def test_the_lead_in_a_car_park_is_drawn_where_the_car_is():
  objects, vehicles = car_park()
  drawn = L2.car_candidates(base_state(speed_kph=0.0, detected_vehicles=vehicles, radar_points=(), camera_objects=objects))
  assert len(drawn) == 2, "two cars, not three"
  right = next(c for c in drawn if c.lead)
  assert (right.forward_m, right.lateral_m) == (pytest.approx(6.98), pytest.approx(1.78))
  assert next(c for c in drawn if not c.lead).lateral_m == pytest.approx(-2.71)


@pytest.mark.parametrize("case", [{"ego_mps": 16.7}, {"track_id": 3}, {"places": ((6.27, -2.71), (7, 3.5))},
                                  {"places": ((14, 0.4), (6.98, 1.78))}])
def test_any_other_lead_stays_where_it_is(case):
  """While driving, seen by a radar, with only next-lane cars about, or with a car in the picture at its place."""
  _objects, vehicles = car_park(**case)
  assert vehicles[0].longitudinal_m == 14.1 and len(vehicles) == 2


@pytest.mark.parametrize("size", CAMERAS)
@pytest.mark.parametrize("forward,lateral", [(6, -3.3), (6, 3.3), (5, -3.3), (8, 6.5), (12, -3.5), (20, 3.5)])
def test_the_wide_camera_finds_the_car_beside_the_lead(size, forward, lateral):
  d = box(forward, lateral, size, 0.02, 0.01, wide=True, part=WIDE_PART)
  x, y = place(d, *size, (0.0, 0.02, 0.01), 1.22, True, WIDE_PART)
  assert x == pytest.approx(forward, abs=max(1.0, 0.08 * forward))
  assert y == pytest.approx(lateral, abs=1.0)


@pytest.mark.parametrize("inside", [0.0, 0.006, 0.012])
def test_a_truck_cut_off_beside_us_is_not_the_lead(inside):
  """At a red light on 2026-12-29 the lead was drawn as the truck in the next lane, and that lane empty: the box ended
  a little inside the picture, was taken for whole, and came out 1.7 m to the side."""
  d = box(5, -3.3, CAMERAS[1], kind="truck")
  right = d["cx"] + d["w"] / 2
  d.update(cx=(inside + right) / 2, w=right - inside)
  forward, lateral = place(d, *CAMERAS[1])
  ahead = DetectedVehicle("L1", 4.8, 0.0, source="radarState", primary=True, absolute_speed_kph=0.0)
  cars = CameraCars()
  for t in (10, 11.5):
    objects, vehicles = cars.around(record(t, (1, "truck", forward - 1.52, lateral)), int(t * S), 0.0, (ahead,))
  drawn = {c.lead: c for c in L2.car_candidates(
    base_state(speed_kph=0.0, detected_vehicles=vehicles, radar_points=(), camera_objects=objects))}
  assert (drawn[True].kind, drawn[True].lateral_m) == ("car", 0.0)
  assert drawn[False].kind == "truck" and -5.5 < drawn[False].lateral_m < -2.4


def two_cameras(t, camera, *cars):
  return {**record(t, *cars), "camera": camera, "both_cameras": True}


def test_two_cameras_in_turn():
  """Each every 3 s: nothing blinks, a car both see is drawn once, near us where the wide one has it, and the road
  camera's pictures without the car beside us do not take it away."""
  cars, seen = CameraCars(), []
  beside, ahead = (4.5, -3.3), (25.0, 3.5)
  for i in range(300):
    t = 100 + i / 10
    n = i // 15
    r = (two_cameras(100 + n * 1.5, "wide", (1, "car", *beside), (2, "car", 23.0, 3.3)) if n % 2 else
         two_cameras(100 + n * 1.5, "road", (1, "car", *ahead)))
    seen.append(cars.update(r, int(t * S), 0.0))
  first = next(i for i, o in enumerate(seen) if len(o) == 2)
  assert first < 70
  assert all(len(o) == 2 for o in seen[first:])
  assert sorted(round(o.forward_m, 1) for o in seen[-1]) == [4.5, 25.0]


def test_the_wide_cameras_cars_go_when_we_drive_off():
  cars = CameraCars()
  for t in (10, 13):
    cars.update(two_cameras(t, "wide", (1, "car", 4.5, -3.3)), t * S, 2.0)
  assert len(cars.update(None, 13 * S, 2.0)) == 1
  cars.update({**record(14), "camera": "road"}, 14 * S, 9.0)
  assert cars.update({**record(15), "camera": "road"}, 15 * S, 9.0) == ()


@pytest.mark.parametrize("ego,speed,period,kind", [(14, 14, 1.3, "moto"), (14, 10, 0.5, "moto"), (8, 8, 2.4, "moto"), (14, 0, 1.3, "ped"),
                                                   (14, 1.5, 0.5, "ped"), (25, 0, 0.5, "ped"), (0, 1.5, 1.3, "ped"), (5, 1.5, 1.3, "ped")])
def test_who_keeps_up_with_us_is_no_pedestrian(ego, speed, period, kind):
  cars, shown, n = CameraCars(), set(), 0
  last, latest = None, None
  for i in range(int(8 / 0.05)):
    t = 100 + i * 0.05
    x = (20 if speed else 75) + (speed - ego) * (t - 100) + (20 if speed < ego else 0)
    if x < 6:
      break
    if last is None or t - last >= period:
      last, n = t, n + 1
      latest = record(t - 0.0, (1, "ped", x * (1.08 if n % 2 else 0.92), 3.0))      # far off by some metres, as an estimate is
    shown = {c.kind for c in cars.update(latest, int((t + 0.02) * S), ego)} or shown
  assert shown == {kind}


def test_a_person_at_a_fast_leads_place_rides():
  from cluster_scene import detected_vehicles_with_shadow_kinds
  from cluster_models import VehicleClassDetection
  seen = (VehicleClassDetection("ped", 0.5, 0.6 / 15 * 2648 / 1928, 0.8),)
  for kph, kind in ((40.0, "moto"), (3.0, "ped")):
    lead = DetectedVehicle("L1", 15.0, 0.0, source="radarState", primary=True, absolute_speed_kph=kph)
    assert detected_vehicles_with_shadow_kinds((lead,), seen)[0].kind == kind
    state = base_state(speed_kph=40.0, detected_vehicles=(lead,), radar_points=(), camera_objects=(), vehicle_class_detections=seen)
    assert {c.kind for c in L2.car_candidates(state)} == {kind}


def test_no_car_stands_in_another():
  both = shown((), (8.0, -4.4), (8.3, -3.0))                # the photo of 2027-01-01, 17:04
  assert len(both) == 2 and not _into(*both)
  near, far = sorted(both, key=lambda o: o.forward_m)
  assert near.forward_m == pytest.approx(8.0) and far.lateral_m / (far.forward_m + 1.52) == pytest.approx(-3.0 / 9.82)
  aside = shown((), (8.0, -3.4), (8.3, 3.4), (20.0, -3.4))
  assert sorted(round(o.forward_m, 1) for o in aside) == [8.0, 8.3, 20.0], "the others stay where they are"
  beside_lead = shown((lead(3.9),), (4.5, 1.5))
  assert all(not _into(o, lead_car) for o in beside_lead for lead_car in shown((), (3.9, 0.0)))


def test_people_and_motorcycles_go_between_cars():
  cars = CameraCars()
  for t in (10, 10.5):
    out = cars.update(record(t, (1, "car", 10, -3.4), (2, "moto", 10.5, -2.0), (3, "ped", 11, -5.2)), int(t * S), 0.0)
  assert sorted(o.kind for o in out) == ["car", "moto", "ped"]


def test_one_car_placed_twice_by_two_cameras_is_one():
  cars = CameraCars()
  for i, t in enumerate((10, 10.5, 11, 11.5)):
    one = record(t, (1, "car", 9.0 if i % 2 else 7.5, -4.6 if i % 2 else -3.1))
    out = cars.update({**one, "camera": "wide" if i % 2 else "road", "both_cameras": True}, int(t * S), 0.0)
  assert len(out) == 1
