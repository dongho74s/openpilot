// FFSD mode's motion: one clock, one road on the ground, and the shutter's blur (ffsd_motion.js, ffsd_clock.js, ffsd_lines.js, ffsd_tracks.js, ffsd_blur.js)
import assert from "node:assert/strict";
import test from "node:test";

import { prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { DASH_GLSL, dashAlpha, dashSoft, dashWide, edgeSoft, sweep, tailOf } from "../src/features/drive/contents/traverse_live/ffsd_blur.js";
import { EgoClock } from "../src/features/drive/contents/traverse_live/ffsd_clock.js";
import { curveThrough, rounded } from "../src/features/drive/contents/traverse_live/ffsd_lines.js";
import { ffsdLayout } from "../src/features/drive/contents/traverse_live/ffsd_layout.js";
import { FFSD_SHAPE } from "../src/features/drive/contents/traverse_live/ffsd_look.js";
import { FfsdMotion } from "../src/features/drive/contents/traverse_live/ffsd_motion.js";
import { eventTime } from "../src/features/drive/contents/traverse_live/link.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import "../js/realtime/raw_capnp.js";

const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e, FPS = 60;
const XS = Array.from({ length: 33 }, (_, i) => 192 * (i / 32) ** 2), line = (y) => ({ x: XS, y: XS.map((x) => (typeof y === "function" ? y(x) : y)) });
const LINES = [-1, 0, 1, 2, 3].map((place) => ({ place, style: "dashed", color: "white", alpha: 1, edge: false }));
/** Drives for `seconds`: messages every 0.05 or 0.1 s, a picture 60 times a second. told(t): what roadMarks says besides, or null for none. */
function drive(seconds, { v = 15, told = () => ({}), model = () => ({}), late = () => 0, each = () => {} } = {}) {
  const st = new LiveState(), motion = new FfsdMotion(), due = [];
  let next = 0;
  for (let i = 0; i <= seconds * FPS; i++) {
    const t = 50 + i / FPS;
    for (; 50 + next * 0.05 <= t; next++) {
      const at = 50 + next * 0.05, marks = next % 2 ? null : told(at - 50);
      due.push([at + late(next), (now) => {
        st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive", cruiseState: { enabled: true } }, now);
        st.onCarControl({ latActive: true, longActive: true }); st.onSelfdrive({ enabled: true });
        st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0), ...model(at - 50) }, now);
        if (marks) st.onRoadMarks({ valid: true, timestampEof: at * 1e9, speed: v, yawRate: 0, marks: [], posts: [], laneCount: 4, laneIndex: 2, laneWidth: 3.4, center: [-10, 0, 0, 0, 50, 0, 100, 0], open: [], lines: LINES, ...marks }, now);
      }]);
    }
    while (due.length && due[0][0] <= t) due.shift()[1](t);
    st.advance(t);
    const input = prettyInput(st, t, [2, 2, 2, 1], 0, {}, null), view = motion.update(input, st, t, [2, 2, 2, 1]);
    each(view, t - 50, motion);
  }
}

test("a dash is whole only in its middle; the paint is all still there, however long the shutter is open", () => {
  assert.deepEqual([0, 14, 22, 28, 60].map((v) => Math.round(dashSoft(v) * 100) / 100), [0.9, 1.47, 2.04, 2.4, 2.4]);
  const { length, period } = FFSD_SHAPE.dark.dash;
  for (const soft of [0.9, 2.4, 7, 40]) {
    let sum = 0, step = 0, was = dashAlpha(0, soft, length, period);
    for (let i = 1; i <= 6400; i++) { const a = dashAlpha(i / 1000, soft, length, period); sum += a / 1000; step = Math.max(step, Math.abs(a - was)); was = a; }
    assert.ok(near(sum, length, 0.01), `${soft}: ${sum} m of paint`); assert.ok(step < 0.0025, "no edge");
  }
  assert.ok(near(dashAlpha(0, 2, length, period), 0.5) && dashAlpha(2, 2, length, period) === 1 && dashAlpha(5.2, 2, length, period) === 0 && near(dashAlpha(-0.3, 2, length, period), dashAlpha(6.1, 2, length, period), 1e-9));
  assert.ok(near(dashWide(0), 0.35) && dashWide(1) === 1);
  assert.match(DASH_GLSL(length, period), /mod\(s, 6\.4000\)/);
  assert.ok(edgeSoft(0) === 0.25 && edgeSoft(100) === 1.2 && edgeSoft(14) > 0.9);
  assert.ok(tailOf(3).alpha === 0 && tailOf(-20).alpha === 0.25 && tailOf(-60).long === 1.5);
});

test("an outline through the shutter: as much of it as before, soft in front and behind only", () => {
  for (const [pts, area] of [[[0, 0, 4, 0, 4, 0.5, 0, 0.5], 2], [[0, 0, 3, 1, 0, 2], 3], [[0, 0, 0.3, 0, 0.3, 5, 0, 5], 1.5]]) for (const soft of [0.25, 1.2]) {
    let sum = 0, last = null, most = 0;
    sweep(pts, soft, (x0, x1, y0, y1, a0, a1, first) => {
      if (!first) for (let i = 0; i < 20; i++) { const f = (i + 0.5) / 20, mix = (p, q) => p + (q - p) * f; sum += (mix(x0, x1) - mix(last[0], last[1])) * (mix(a0, a1) + mix(last[2], last[3])) / 2 * (y1 - y0) / 20; }
      last = [x0, x1, a0, a1]; most = Math.max(most, a0, a1);
    });
    assert.ok(near(sum, area, 0.12 * area), `${sum} of ${area}`); assert.ok(most <= 1);
  }
});

test("the comma's own time of a message is read where it is, and a message without one still counts", () => {
  const event = new DataView(new ArrayBuffer(40)); event.setUint32(4, 4, true); event.setUint32(12, 2, true); event.setBigUint64(16, 1234500000000n, true);
  assert.ok(near(eventTime(new Uint8Array(event.buffer)), 1234.5));
  for (const n of [0, 1, 15, 23]) assert.equal(eventTime(new Uint8Array(n)), 0);
  assert.equal(eventTime(new Uint8Array(40).fill(255)), 0);
});

test("our own way does not jump although the messages come unevenly", () => {
  const clock = new EgoClock(); let next = 0, was = null, least = 9, most = 0, seed = 7;
  const chance = () => { seed = (seed * 16807) % 2147483647; return seed / 2147483647; };
  for (let i = 0; i <= 8 * FPS; i++) {
    const t = i / FPS, speed = (at) => 12 + 2 * Math.sin(at);
    while (next * 0.05 + 0.04 * chance() <= t && next * 0.05 <= t) { clock.hearSpeed(next * 0.05, speed(next * 0.05), 2 * Math.cos(next * 0.05)); next++; }
    clock.advance(t);
    if (t > 1) { const off = (clock.s - was) * FPS / speed(t - 0.5 / FPS); least = Math.min(least, off); most = Math.max(most, off); }
    was = clock.s;
  }
  assert.ok(least > 0.98 && most < 1.02, `${least} to ${most} of the real speed`);
});

test("every dash lies still on the ground and comes at our speed, the light with it", () => {
  let was = null, worst = 0, seen = 0;
  drive(6, { v: 20, late: (n) => [0, 0.03, 0.01, 0.045][n % 4], each: ({ road }, t) => {
    const lines = road?.lines, now = new Map();
    if (lines) for (let i = 0; i < lines.dashes; i += 3) if (lines.dash[i] > -5 && lines.dash[i] < 60) now.set(lines.dashNumber(i), lines.dash[i]);
    if (t > 2) for (const [n, x] of now) if (was.has(n)) { seen++; worst = Math.max(worst, Math.abs((was.get(n) - x) * FPS - 20)); }
    was = now;
  } });
  assert.ok(seen > 1000 && worst < 0.4, `${worst} m/s off`);
});

test("a line that is no longer told goes within half a second, never in one frame, and comes the same way", () => {
  const at = []; let was = 1, most = 0;
  drive(7, { told: (t) => ({ lines: t > 3 && t < 5 ? LINES.slice(0, 4) : LINES }), each: ({ road }, t) => {
    const o = road?.lines?.tracks.find((k) => k.place === 3), a = o ? o.alpha : 0;
    if (t > 2) { most = Math.max(most, Math.abs(a - was)); at.push([t, a]); }
    was = a;
  } });
  const when = (t) => at.find(([s]) => s >= t)[1];
  assert.ok(when(2.9) === 1 && when(3.9) === 0 && when(5.9) === 1); assert.ok(most <= 0.12, `${most} in one frame`);
});

test("without a Jetson the model's lines carry the road, and a Jetson's takes over without a gap", () => {
  let least = 9;
  drive(7, { told: (t) => (t > 3 ? {} : null), each: ({ road, roads }, t) => {
    if (t < 1.5) return;
    least = Math.min(least, roads.reduce((sum, { w }) => sum + w, 0)); assert.ok(near(road.lines.offset(0), -1.7, 0.05) && near(road.lines.offset(1), 1.7, 0.05));
    if (t < 3) assert.equal(road.strip ?? null, null);
  } });
  assert.ok(least > 0.7, `${least}`);
});

test("messages that swing hardly move the road near us, and nothing in one go", () => {
  let least = 9, most = -9, step = 0, was = null;
  drive(8, { told: (t) => { const y = (Math.round(t * 10) % 4 < 2 ? 0.12 : -0.12); return { center: [-10, y, 0, y, 50, 8 * y, 100, 16 * y] }; }, each: ({ road }, t) => {
    if (t < 3) return;
    const y = road.lines.at(road.lines.lat, 15), far = road.lines.at(road.lines.lat, 60); least = Math.min(least, y); most = Math.max(most, y);
    if (was !== null) step = Math.max(step, Math.abs(far - was)); was = far;
  } });
  assert.ok(most - least < 0.12, `${most - least} m at 15 m`); assert.ok(step < 0.05, `${step} m in one frame at 60 m`);
});

test("the bend through a road's end has one bow", () => {
  assert.ok(curveThrough(Array.from({ length: 11 }, (_, i) => 2 + 3 * (i / 10) - 4 * (i / 10) ** 2)).every((v, i) => near(v, [2, 3, -4][i], 1e-9)));
});

test("a car, a lorry, a motorcycle, a person: what the camera calls them for longer than a moment; one that is lost for a moment goes on", () => {
  const run = (kinds, seconds, look) => {
    let next = 0;
    drive(seconds, { v: 0, each: (view, t, { tracks, clock }) => {
      while (next * 0.04 <= t) { const s = next++ * 0.04, one = kinds(s); if (one) tracks.camera([{ id: 5, x: 12, y: -3 + 1.2 * s, w: 2.5, oncoming: false, ...one }], 50 + t, clock, 50 + t); }
      look(view.cars, t);
    } });
  };
  // one wrong word is not heeded, and a change melts over
  let names = [];
  run((s) => ({ kind: s > 1.5 && s < 1.8 ? "truck" : s > 2.5 ? "truck" : "car", y: -3 }), 4.5, (cars, t) => { if (t > 1) names.push([t, cars.map((c) => c.kind).join("+")]); });
  const first = names.find(([, k]) => k.includes("truck")); assert.ok(first[0] > 3 && first[0] < 3.4, `${first}`);
  assert.ok(names.some(([, k]) => k === "car+truck" || k === "truck+car") && names.at(-1)[1] === "truck");
  // a person walks on although the camera loses them for 0.4 s
  let was = null, worst = 0, gone = 0;
  run((s) => (s > 2 && s < 2.4 ? null : { kind: "ped", w: 0.6 }), 3.2, (cars, t) => {
    const one = cars.find((c) => c.kind === "ped");
    if (t < 1) return;
    if (!one || one.opacity < 0.99) { gone++; was = null; return; }
    if (was !== null) worst = Math.max(worst, Math.abs((one.lateral - was) * FPS - 1.2)); was = one.lateral;
  });
  assert.ok(!gone && worst < 0.6, `${gone} frames gone, ${worst} m/s off`);
});

test("people and motorcycles the camera names are drawn up to 14 m to the side, thinner over the last 2 m; cars, and what only the radar sees, up to 9 m", () => {
  const cross = (kind, radar = false) => {      // from 17 m to the right to 5 m and back out again, 2 m a second
    const seen = [], side = (t) => 5 + 2 * Math.abs(t - 6); let next = 0;
    drive(12, { v: 0, each: (view, t, { tracks, clock }) => {
      while (next * 0.04 <= t) { const y = side(next++ * 0.04); if (radar) tracks.radar([{ id: 5, x: 12, y, rate: 0, dyn: 1, sure: true, kind }], 50 + t, clock, 50 + t); else tracks.camera([{ id: 5, x: 12, y, w: kind === "car" ? 2 : 0.6, kind, oncoming: false }], 50 + t, clock, 50 + t); }
      const one = view.cars[0]; seen.push(one ? { y: Math.abs(one.lateral), a: one.opacity } : { y: 99, a: 0 });
    } });
    return seen;
  };
  for (const kind of ["ped", "moto"]) {
    const seen = cross(kind); let step = 0;
    for (let i = 1; i < seen.length; i++) step = Math.max(step, Math.abs(seen[i].a - seen[i - 1].a));
    assert.ok(step < 0.1, `${kind}: ${step} in one frame`);
    assert.ok(seen.some((o) => o.y > 11 && o.y < 12 && o.a > 0.95) && seen.some((o) => o.y > 13 && o.y < 13.8 && o.a > 0 && o.a < 0.4), kind);
    assert.ok(seen.every((o) => o.y < 14 || o.a === 0));
  }
  const car = cross("car"); assert.ok(car.some((o) => o.y < 8 && o.a > 0.95) && car.every((o) => o.y > 98 || o.y < 11.3));      // (9 m, 1.5 m before it is let go, and 0.7 m while it fades)
  assert.ok(cross("car", true).every((o) => o.a === 0), "what stands and only the radar sees is nobody");
});

test("our way is one even curve, a place every half metre, also when the model's points are uneven", () => {
  const R = 16, arc = (v) => R - Math.sqrt(R * R - v * v), xs = Array.from({ length: 14 }, (_, i) => i);
  for (const rough of [0, 0.03]) {      // (3 cm to either side by turns: that alone bends it by 0.12 to and fro)
    const { m, x, y, s } = rounded(xs.map((v) => [v, arc(v) + rough * (v % 2 ? 1 : -1)]), 0.5, 8), bends = [];
    for (let k = 1; k < m; k++) {
      const d = Math.hypot(x[k] - x[k - 1], y[k] - y[k - 1]);
      assert.ok(k === m - 1 || near(d, 0.5, 1e-3), `${d}`); assert.ok(near(y[k], arc(x[k]), 0.06), `${x[k]}: ${y[k]} ${arc(x[k])}`); bends.push((Math.asin(s[k]) - Math.asin(s[k - 1])) / d);
    }
    for (let k = 0; k < bends.length - 1; k++) assert.ok(near(bends[k], 1 / R, 0.02) && (!k || Math.abs(bends[k] - bends[k - 1]) < 0.01), `${rough}: ${bends.map((v) => v.toFixed(3))}`);
    assert.ok(x[0] === 0.5 && near(x[m - 1], 8));
  }
});

test("the metre of the picture is learned while we speed up too", () => {
  const clock = new EgoClock(); let v = 4;
  for (let i = 0; i <= 60; i++) { const t = i * 0.05, a = 3; v = 4 + a * t; clock.hearSpeed(t, v, a); if (!i) clock.hearTurn(0, 0); clock.advance(t + 0.01); if (i > 3 && i % 2) clock.hearGround(t - 0.1, 0.9 * (v - 0.1 * a)); }
  assert.ok(near(clock.v / v, 0.9, 0.015), `${clock.v / v}`);
});

test("where the road is flat a dash thins out too", () => {
  let lines = null; drive(3, { v: 14, each: ({ road }) => { lines = road?.lines; } });
  lines.shape = FFSD_SHAPE.dark;
  const vp = ffsdLayout(1170, 540, { cards: 1 }).scene, dashes = [];
  lines.brush(vp, { off: 1.7, dashed: true }, 14, (m) => dashes.push({ a: Array.from(lines.pa.slice(0, m)), w: Array.from(lines.ph.slice(0, m)), y: Array.from(lines.py.slice(0, m)) }));
  const one = dashes.find(({ a }) => a[0] < 0.01 && a.at(-1) < 0.01);
  assert.ok(dashes.length > 10 && one && Math.max(...one.a) > 0.99, "nothing at its ends, whole in the middle");
  assert.ok(one.w[0] < 0.6 * Math.max(...one.w)); assert.ok(one.y.every((y, i) => !i || y < one.y[i - 1]), "the nearest first");
  let solid = 0; lines.brush(vp, { off: 1.7, dashed: false }, 14, (m) => { solid++; assert.ok(lines.pa[5] > 0.99 && m > 20); }); assert.equal(solid, 1);
});

// (ad: what the last message said of each place, NaN where it said nothing)
const plainly = (view) => { const bad = []; const look = (o, at, deep) => { if (typeof o === "number") { if (Number.isNaN(o)) bad.push(at); } else if (o && typeof o === "object" && deep < 7) for (const k of Object.keys(o)) if (k !== "ad") look(o[k], `${at}.${k}`, deep + 1); }; look({ road: view.road, roads: view.roads, cars: view.cars, path: view.path, speed: view.speed, travel: view.travel }, "view", 0); return bad; };

test("in reverse the road goes the other way, evenly, and nothing stops or is lost", () => {
  let was = null, worst = 0, seen = 0, first = null, last = null; const corner = [];
  drive(8, { v: -2, told: (t) => ({ speed: -2, marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [4 + 2 * t, -1.7, 4.4 + 2 * t, -1.7, 4.4 + 2 * t, 1.7, 4 + 2 * t, 1.7] }] }), each: (view, t) => {
    const lines = view.road?.lines, now = new Map();
    assert.deepEqual(plainly(view), []);
    if (t < 2) return;
    assert.ok(lines && near(view.speed, -2, 0.05), `${view.speed}`);
    for (let i = 0; i < lines.dashes; i += 3) if (lines.dash[i] > -8 && lines.dash[i] < 50) now.set(lines.dashNumber(i), lines.dash[i]);
    assert.ok(now.size >= 7);
    if (was) for (const [n, x] of now) if (was.has(n)) { seen++; worst = Math.max(worst, Math.abs((x - was.get(n)) * FPS - 2)); }
    was = now; first ??= view.travel; last = view.travel; corner.push(view.road.marks[0].pts[0]);
  } });
  assert.ok(seen > 2000 && worst < 0.2, `${worst} m/s off`);
  assert.ok(near(last - first, -12, 0.1), "driven backwards"); assert.ok(near(corner.at(-1) - corner[0], 12, 0.3), "what is painted goes with it");
});

test("braking ends where we stand: only a message turns us round", () => {
  const clock = new EgoClock(); clock.hearSpeed(0, 0.5, -3); clock.hearTurn(0, 0); clock.advance(0.1); clock.advance(0.5);
  assert.equal(clock.speedAt(0.5), 0); assert.ok(clock.v > -0.01);
  clock.hearSpeed(0.5, -0.4, 3); assert.ok(clock.speedAt(0.55) < 0); assert.equal(clock.speedAt(0.9), 0);
});

test("the kerb opens as the messages open it and ends at the corners that are drawn, also when a message has them elsewhere", () => {
  const X = (t) => 70 - 10 * t, side = (t, x) => { const n = X(t) + x, y = -8; return { id: 5, alpha: Math.min(1, Math.max(0, (t - 1) * 2)), near: [n, y, n, y - 3, n, y - 9, n, y - 40], far: [n + 12, y, n + 12, y - 3, n + 12, y - 9, n + 12, y - 40], centerLine: false }; };
  let miss = 0, wide = 0, step = 0, was = null, count = 0;
  drive(5, { v: 10, told: (t) => {
    const x = t > 3 ? 1.8 : 0, o = side(t, x), half = 6 * o.alpha, mid = X(t) + x + 6, edge = Array(4).fill(8);
    return { leftEdge: edge, rightEdge: edge, leftEdgeAlpha: Array(4).fill(1), rightEdgeAlpha: Array(4).fill(1), sides: o.alpha > 0 ? [o] : [], leftOpen: o.alpha > 0 ? [mid - half, mid + half] : [], rightOpen: [] };
  }, each: ({ road }, t) => {
    const gap = road?.lines?.rims[0].gapsNow[0], o = road?.sides?.[0];
    if (gap && t > 1.2 && t < 1.6) wide = Math.max(wide, Math.abs(gap.b - gap.a - 24 * Math.max(0, t - 1.1)));
    if (gap && was) step = Math.max(step, Math.abs((was - gap.a) * FPS - 10));
    was = gap ? gap.a : null;
    if (gap && o && t > 2 && !(t > 3 && t < 3.8)) { count++; miss = Math.max(miss, Math.hypot(gap.a - o.near.x[0], gap.b - o.far.x[0])); }
  } });
  assert.ok(count > 130 && miss < 0.15, `${miss} m from the corner`); assert.ok(wide < 2.6, `${wide} m behind the message`); assert.ok(step < 31, `${step}`);
});

test("our road stays at its end when we have gone past it", () => {
  const out = [];
  drive(4, { v: 10, told: (t) => { const end = 25 - 10 * t; return { roadEnd: Math.abs(end) < 0.01 ? 0.01 : end, open: [end, 1000], leftOpen: [end, 1000], rightOpen: [end, 1000] }; }, each: (view, t) => { assert.deepEqual(plainly(view), []); const l = view.road?.lines; if (t > 1) out.push([t, l.gaps.ends[0]?.a, l.end?.w ?? 0]); } });
  assert.ok(out.every(([t, a]) => near(a, 25 - 10 * t, 0.3)), "the end lies still on the ground");
  assert.ok(near(out[0][2], 1, 0.01) && out.at(-1)[2] === 0, "and our own way goes on once we are over it");
});
