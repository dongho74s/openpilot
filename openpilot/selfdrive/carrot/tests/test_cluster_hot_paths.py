"""The comma 4 HUD's per-frame hot paths, rewritten for speed, against their earlier point-by-point forms."""
import math
import random
import sys
from dataclasses import replace
from pathlib import Path

import pytest

CLUSTER_DIR = Path(__file__).resolve().parents[1] / "cluster"
if str(CLUSTER_DIR) not in sys.path:
  sys.path.insert(0, str(CLUSTER_DIR))

import cluster_route_replay as RR  # noqa: E402
from cluster_models import ModelPathPoint  # noqa: E402
from cluster_utils import clamp  # noqa: E402


def finite_float(value):
  try:
    parsed = float(value)
  except (TypeError, ValueError):
    return None
  return parsed if math.isfinite(parsed) else None


def reference_line_points(line):
  xs, ys = getattr(line, "x", None), getattr(line, "y", None)
  if xs is None or ys is None:
    return ()
  points, previous = [], -1.0
  for i in range(min(len(xs), len(ys))):
    f, lat = finite_float(xs[i]), finite_float(ys[i])
    if f is None or lat is None or not 0.0 <= f <= 160.0 or abs(lat) > 24.0 or f <= previous + 0.01:
      continue
    points.append(ModelPathPoint(forward_m=f, lateral_m=lat))
    previous = f
  return tuple(points)


def reference_lateral_at(points, forward_m):
  if not points:
    return None
  previous = points[0]
  if forward_m <= previous.forward_m:
    return previous.lateral_m
  for point in points[1:]:
    if forward_m <= point.forward_m:
      span = max(0.001, point.forward_m - previous.forward_m)
      return previous.lateral_m + (point.lateral_m - previous.lateral_m) * clamp((forward_m - previous.forward_m) / span, 0.0, 1.0)
    previous = point
  return None


def reference_smooth(previous_points, current_points):
  if len(previous_points) < 2 or len(current_points) < 2:
    return current_points
  smoothed, changed = [], False
  for point in current_points:
    prev = reference_lateral_at(previous_points, point.forward_m)
    if prev is None:
      smoothed.append(point)
      continue
    delta = point.lateral_m - prev
    if abs(delta) > RR.MODEL_LANE_LINE_TEMPORAL_RESET_DELTA_M:
      return current_points
    lat = prev + delta * RR.MODEL_LANE_LINE_TEMPORAL_SMOOTH_ALPHA
    changed = changed or abs(lat - point.lateral_m) > 0.001
    smoothed.append(replace(point, lateral_m=lat))
  return tuple(smoothed) if changed else current_points


class Line:
  def __init__(self, x, y):
    self.x, self.y = x, y


def random_line(rng, n=33):
  x, f = [], rng.uniform(-2.0, 2.0)
  for _ in range(n):
    f += rng.choice([rng.uniform(0.0, 8.0), 0.005, -1.0])
    x.append(rng.choice([f, f, f, float("nan"), "bad", 200.0]) if rng.random() < 0.1 else f)
  base = rng.uniform(-4.0, 4.0)
  y = [rng.choice([base + rng.uniform(-0.5, 0.5), float("inf"), 30.0]) if rng.random() < 0.05 else base + 0.01 * i * rng.uniform(-1, 1)
       for i in range(n)]
  return Line(x, y)


def test_model_line_points_matches_the_point_by_point_form():
  rng = random.Random(7)
  for _ in range(500):
    line = random_line(rng, rng.randint(0, 40))
    assert RR.model_line_points(line) == reference_line_points(line)
  assert RR.model_line_points(Line(None, [1.0])) == ()


def test_temporal_smoothing_matches_the_point_by_point_form():
  rng = random.Random(11)
  for _ in range(2000):
    prev = reference_line_points(random_line(rng, rng.randint(0, 36)))
    cur = list(reference_line_points(random_line(rng, rng.randint(0, 36))))
    if cur and rng.random() < 0.5:   # the next frame of the same line: small moves, the case that smooths
      prev = tuple(ModelPathPoint(p.forward_m + rng.uniform(-0.3, 0.3), p.lateral_m + rng.uniform(-0.4, 0.4)) for p in cur)
      prev = tuple(sorted(prev, key=lambda p: p.forward_m)) if rng.random() < 0.8 else prev
    if cur and rng.random() < 0.1:
      rng.shuffle(cur)   # out of order: never produced, still handled the same
    cur = tuple(cur)
    got, want = RR.smooth_temporal_model_line_points(prev, cur), reference_smooth(prev, cur)
    assert len(got) == len(want)
    for a, b in zip(got, want, strict=True):
      assert a.forward_m == b.forward_m and a.lateral_m == pytest.approx(b.lateral_m, abs=1e-12)
    assert (got is cur) == (want is cur)


def test_temporal_smoothing_keeps_the_other_fields():
  prev = (ModelPathPoint(0.0, 0.0), ModelPathPoint(10.0, 0.0))
  cur = (ModelPathPoint(5.0, 1.0, 0.2, 3.0, 0.1, 0.01, 0.02), ModelPathPoint(9.0, 1.0, 0.3))
  got = RR.smooth_temporal_model_line_points(prev, cur)
  assert got[0] == replace(cur[0], lateral_m=0.35) and got[1].lateral_std_m == 0.3


def test_ellipse_gradient_sends_what_the_triangle_fan_sent(monkeypatch):
  import cluster_layout2_draw as D

  log, color = [], [None]

  def set_color(r, g, b, a):
    color[0] = (r, g, b, a)

  def vertex(x, y):
    log.append((x, y, color[0]))

  monkeypatch.setattr(D, "_COLOR4UB", set_color)
  monkeypatch.setattr(D, "_VERTEX2F", vertex)
  monkeypatch.setattr(D.rl, "rl_end", lambda: None)

  class Host(D.Layout2DrawMixin if hasattr(D, "Layout2DrawMixin") else object):
    def _l2_begin(self, triangles):
      pass

  host = Host()
  fan = D.__dict__["_emit_tri"]

  def reference(cx, cy, rx, ry, inner, outer, segments):
    pts = [(cx + rx * math.cos(2 * math.pi * i / segments), cy + ry * math.sin(2 * math.pi * i / segments)) for i in range(segments)]
    for i in range(segments):
      fan((cx, cy), pts[i], pts[(i + 1) % segments], inner, outer, outer)

  ellipse = next(v for k, v in vars(D).items() if isinstance(v, type) and hasattr(v, "_l2_ellipse_gradient"))._l2_ellipse_gradient
  for args in [(960.0, 552.0, 840.0, 364.0, (10, 20, 30, 255), (1, 2, 3, 0), 64), (100.5, 40.0, 12.0, 12.0, (5, 5, 5, 115), (5, 5, 5, 0), 24),
               (300.0, 200.0, -30.0, 10.0, (1, 1, 1, 1), (2, 2, 2, 2), 40), (300.0, 200.0, 0.0, 10.0, (1, 1, 1, 1), (2, 2, 2, 2), 40)]:
    log.clear()
    reference(*args)
    want = list(log)
    log.clear()
    ellipse(host, *args)
    assert log == want
