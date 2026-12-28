// Lanes that begin and end beside ours, and the ground nobody may drive on, in both modes (lane_ends.js, pretty_marks.js, ffsd_lines.js)
import assert from "node:assert/strict";
import test from "node:test";

import { FfsdMotion } from "../src/features/drive/contents/traverse_live/ffsd_motion.js";
import { LaneEnds, alongEnds, grounded, laneEnds } from "../src/features/drive/contents/traverse_live/lane_ends.js";
import { TraverseLiveLink } from "../src/features/drive/contents/traverse_live/link.js";
import { LaneKeeper } from "../src/features/drive/contents/traverse_live/pretty_change.js";
import { RoadPaint } from "../src/features/drive/contents/traverse_live/pretty_marks.js";
import { EDGE_OUT_M, PrettySmoother } from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import "../js/realtime/raw_capnp.js";

// a real roadMarks from pycapnp with this repository's schema (2026-12-28)
const NEW_BASE64 = "AAAAACgAAAAAAAAAAgABAAUAAAAAAAAAhgAAAAAAAAAAAAAABQANAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABdAAAAHwAAAC0AAABHAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgAAAADAAEA/wAAAAEAAAAAAIA/AAAAAAAAAAAAAAAAEQAAACQAAAAAAQEAAAAAAAAAAD8AABFCAAB6RAAAAAAAAAAAAAAAAAAAoEEAACBCAABgQAAAAAAEAAAAAgABAAAAAAAEAAEAAACAPwAAAAABAAAANAAAAAAAgD8AAABAAABAQAAAgEAAAKBAAADAQA==";
const near = (a, b, e = 1e-6) => Math.abs(a - b) <= e, FPS = 60, W = 3.4, V = 20, START = 90;
const XS = Array.from({ length: 33 }, (_, i) => 192 * (i / 32) ** 2), flat = (y) => ({ x: XS, y: XS.map(() => y) });
const line = (place, style, color = "white", more = {}) => ({ place, style, color, alpha: 1, edge: false, ...more });
/** The same drive on both screens, `at` metres into it at a time: told(s, n): roadMarks when we have driven s metres, the nth one, or null. */
function drive(seconds, told, each, { v = V, also = () => {}, bend = 0 } = {}) {
  const st = new LiveState(), memo = {}, motion = new FfsdMotion(), smoother = new PrettySmoother(), keeper = new LaneKeeper(), paint = new RoadPaint(), kinds = [2, 2, 2, 2];
  for (let i = 0, next = 0; i <= seconds * FPS; i++) {
    const t = 50 + i / FPS, s = v * i / FPS;
    for (; 50 + next * 0.05 <= t + 1e-9; next++) {
      st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive", cruiseState: { enabled: true } }, t); st.onCarControl({ latActive: true, longActive: true }, t); st.onSelfdrive({ enabled: true }, t);
      st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(flat), laneLineProbs: [0.1, 0.9, 0.9, 0.1], roadEdges: [flat(-9), flat(9)], roadEdgeStds: [3, 3], position: flat(0) }, t); also(st, t, s);
      const m = next % 2 ? null : told(s, next / 2);
      if (m) st.onRoadMarks({ valid: true, timestampEof: t * 1e9, speed: v, yawRate: 0, marks: [], posts: [], laneCount: 2, laneIndex: 1, laneWidth: W, center: Array.from({ length: 12 }, (_, k) => [k * 10 - 10, bend * (k * 10 - 10) ** 2]).flat(), open: [], ...m }, t);
    }
    st.advance(t);
    const input = prettyInput(st, t, kinds, 0, memo, null), ffsd = motion.update(input, st, t, kinds), pretty = smoother.update(keeper.update(input, st, t, kinds), t);
    pretty.road = paint.update(input.road, pretty, t);
    each({ pretty, ffsd }, i / FPS, s);
  }
}
/** What is painted beside the middle x metres ahead, there where the 3D road draws it: [{ y, color, dashed, much }]. */
const inked = {
  ffsd(lines, x) {
    const S = lines.stations(0.6); let k = 1; while (k < S.m - 1 && S.x[k] < x) k++;
    const f = (x - S.x[k - 1]) / (S.x[k] - S.x[k - 1]), at = (value) => value(k - 1) * (1 - f) + value(k) * f;
    return lines.paints().map((o) => {
      const own = o.ends && alongEnds(S, o.off, o.ends, lines.width);
      return { y: own ? at((i) => (own.y[i] - S.y[i]) * S.c[i] - (own.x[i] - S.x[i]) * S.s[i]) : o.off, color: o.color, dashed: o.dashed, much: o.alpha * at((i) => S.lines[i] * (o.ends ? o.ends.part(S.mark[i], S.soft) : 1)), ends: o.ends };
    });
  },
  pretty(lines, x) { const mark = lines.markOf(x); return lines.strokes.map((o) => ({ y: o.off + (o.ends ? o.ends.aside(mark) * lines.width : 0), color: o.color, dashed: o.dashed, much: o.alpha * (o.ends ? o.ends.part(mark) : 1), ends: o.ends })); },
};
const MODES = ["pretty", "ffsd"], seen = (list) => list.filter((o) => o.much > 0.05).sort((a, b) => a.y - b.y).map((o) => `${o.color[0]}${o.dashed ? "-" : "="}${o.y.toFixed(1)}`).join(" ");
const PLAIN = [line(0, "solid", "yellow"), line(1, "solid", "white", { edge: true })], AFTER = [line(-1, "solid", "yellow"), line(0, "dashed"), line(1, "solid", "white", { edge: true })];
/** A pocket on the left that opens from START to START + 20 m; told a little off every time, from 65 m before it on until we are 10 m past it. */
const wobble = (n, k) => 0.5 * Math.sin(n * 2.1 + k);
const pocket = (s, n) => {
  if (s < START - 65) return { lines: PLAIN, laneCount: 1 };
  if (s > START + 30) return { lines: AFTER };
  return { lines: [line(-1, "solid", "yellow", { bends: [START - s + wobble(n, 0), START + 20 - s + wobble(n, 1), W, 0] }), line(0, "dashed", "white", { begin: START + 16 - s + wobble(n, 2), end: 1000 }), line(1, "solid", "white", { edge: true })] };
};

test("where a line begins, ends and bends is read from the comma's own bytes; an older comma tells nothing of it", () => {
  let got = null; const link = new TraverseLiveLink({ raw: (_svc, d) => { got = d; } }, { decoder: () => globalThis.CarrotRawCapnp });
  const name = new TextEncoder().encode("roadMarks"), payload = Uint8Array.from(Buffer.from(NEW_BASE64, "base64"));
  link.onRaw(Uint8Array.from([name.length, ...name, ...payload]), 1);
  assert.deepEqual(got.lines.map((l) => [l.place, l.style, l.color, l.alpha, l.edge, l.begin, l.end, [...(l.bends || [])]]), [[-1, "solid", "yellow", 1, false, 0, 0, [20, 40, 3.5, 0]], [0, "dashed", "white", 0.5, true, 36.25, 1000, []]]);
  assert.deepEqual([got.marks[0].kind, got.marks[0].color, [...got.marks[0].xy]], ["hatch", "yellow", [1, 2, 3, 4, 5, 6]]);
});

test("what cannot be leaves the line as it would be without it", () => {
  assert.deepEqual(laneEnds({ begin: 36, end: 1000 }), { from: 36, to: Infinity, bends: [] });
  assert.deepEqual(laneEnds({ begin: -1000, end: 50, bends: Float32Array.of(20, 40, 0, -3) }), { from: -Infinity, to: 50, bends: [[20, 40, 0, -3]] });
  for (const none of [{}, undefined, { begin: 0, end: 0, bends: [] }, { begin: -1000, end: 1000 }, { bends: null }, { begin: NaN, end: 1000 }, { begin: 20, end: Infinity }, { begin: 40, end: 20 }, { bends: [20, 40, 3.4] }, { bends: [40, 20, 3.4, 0] }, { bends: [20, 40, NaN, 0] }, { bends: [20, 40, 3, 0, 30, 50, 0, 3] }, { bends: "20" }])
    assert.equal(laneEnds(none), null, JSON.stringify(none));
});

test("a bend has round corners two to three metres long and is straight between them; an end comes over a metre", () => {
  const one = new LaneEnds(grounded(laneEnds({ begin: 10, end: 1000, bends: [20, 40, 3.4, 0] }), (x) => x + 100, 3.4));
  assert.ok(near(one.aside(110), 1) && near(one.aside(118), 1) && near(one.aside(130), 0.5, 1e-9) && near(one.aside(125), 0.75, 1e-9) && near(one.aside(142), 0) && near(one.slope(130), -1 / 20));
  let was = one.slope(100), most = 0; const turning = [];
  for (let m = 100; m < 150; m += 0.05) { const now = one.slope(m); most = Math.max(most, Math.abs(now - was)); if (Math.abs(now - was) > 1e-9) turning.push(m); was = now; assert.ok(near((one.aside(m + 1e-4) - one.aside(m)) / 1e-4, one.slope(m), 1e-3)); }
  assert.ok(most < 0.0021 && near(turning.filter((m) => m < 130).length * 0.05, 2.5, 0.11), `${most} ${turning.length}`);
  assert.deepEqual([one.part(109.9), one.part(110.5), one.part(111), one.part(900)], [0, 0.5, 1, 1]);
  // told a little better it is the same shape; further off, over to the other side, or with something more it is another
  const like = (o) => one.like(grounded(laneEnds({ begin: 10, end: 1000, bends: [20, 40, 3.4, 0], ...o }), (x) => x + 100, 3.4));
  assert.deepEqual([{}, { begin: 13, bends: [17, 44, 3.6, 0] }, { begin: 30 }, { bends: [20, 40, 0, 3.4] }, { bends: [35, 55, 3.4, 0] }, { bends: [] }, { begin: -1000 }, { end: 60 }, { bends: [20, 40, 3.4, 0, 60, 80, 0, -3.4] }].map(like), [true, true, false, false, false, false, false, false, false]);
});

test("a pocket opens on the left: every line lies still on the ground while we pass it, however the messages waver", () => {
  const was = {}, worst = { pretty: 0, ffsd: 0 }, step = { pretty: 0, ffsd: 0 }, views = {};
  drive(8, pocket, (view, t, s) => {
    for (const mode of MODES) {
      if (t < 1) return;
      const { lines } = view[mode].road, ink = inked[mode];
      for (const G of [START - 20, START + 5, START + 10, START + 15, START + 30]) {
        const x = G - s; if (x < -10 || x > 70) continue;
        // the same look of the same line: where it is; all looks together: how much paint there is of a colour within half a metre
        for (const o of ink(lines, x)) { const key = `${mode} ${G}`, last = (was[key] ||= new Map()).get(o.ends) ; if (o.ends && o.color === "yellow" && last !== undefined) worst[mode] = Math.max(worst[mode], Math.abs(o.y - last)); if (o.ends && o.color === "yellow") was[key].set(o.ends, o.y); }
        const much = Math.min(1, ink(lines, x).filter((o) => o.color === "yellow").reduce((sum, o) => sum + o.much, 0)), key = `${mode} ${G} much`;
        if (was[key] !== undefined) step[mode] = Math.max(step[mode], Math.abs(much - was[key])); was[key] = much;
      }
      const say = (name) => { (views[name] ||= {})[mode] = [8, 25, 45].map((x) => seen(ink(lines, x))); };
      if (near(s, START - 70, 0.2)) say("before"); if (near(s, START - 20, 0.2)) say("coming"); if (near(s, START + 2, 0.2)) say("in it"); if (near(s, START + 50, 0.2)) say("past");
    }
  });
  for (const mode of MODES) {
    assert.ok(worst[mode] < 0.012, `${mode}: ${worst[mode]} m in one frame`); assert.ok(step[mode] < 0.09, `${mode}: ${step[mode]} of the paint in one frame`);
    assert.deepEqual(views.before[mode], Array(3).fill("y=-1.7 w=1.7")); assert.deepEqual(views.past[mode], Array(3).fill("y=-5.1 w--1.7 w=1.7"));
    assert.equal(views.coming[mode][0], "y=-1.7 w=1.7"); assert.equal(views.coming[mode][2], "y=-5.1 w--1.7 w=1.7");
    assert.match(views.coming[mode][1], /^y=-2\.[4-7] w=1\.7$/); assert.match(views["in it"][mode][0], /^y=-3\.[2-6] w=1\.7$/);
  }
});

test("a pocket noticed late comes over the old lines: nothing slides aside to its place, nothing blinks, and there are two looks at most", () => {
  const from = START - 12, late = (s, n) => (s < from ? { lines: PLAIN } : pocket(s, n)), least = { pretty: 9, ffsd: 9 };
  drive(7, late, (view, t, s) => {
    if (t < 1) return;
    for (const mode of MODES) {
      const { lines } = view[mode].road, there = (G) => (G - s > 1 && G - s < 60 ? inked[mode](lines, G - s) : []);
      for (const o of lines.tracks) assert.ok(o.looks.length <= 2);
      for (const o of there(START + 26)) if (o.much > 0.02 && o.color === "yellow") assert.ok(near(o.y, -W / 2, 0.02) || near(o.y, -1.5 * W, 0.02), `${mode} ${s}: ${o.y}`);
      const old = there(START - 4).filter((o) => near(o.y, -W / 2, 0.05)).reduce((sum, o) => sum + o.much, 0); if (there(START - 4).length) least[mode] = Math.min(least[mode], old);
    }
  });
  for (const mode of MODES) assert.ok(least[mode] > 0.95, `${mode}: our left line was down to ${least[mode]}`);
});

test("a lane ends on the right: the last line comes over to ours, the ground with it, and nobody is put into a lane that is not there", () => {
  const told = (s, n) => (s > START + 20 ? { lines: PLAIN } : { lines: [line(0, "solid", "yellow"), line(1, "dashed", "white", { begin: -1000, end: START - s + wobble(n, 0) }), line(2, "solid", "white", { edge: true, bends: [START - 20 - s + wobble(n, 1), START - s + wobble(n, 2), 0, -W] })] });
  const at = {};
  drive(7, told, (view, t, s) => {
    if (t < 1) return;
    for (const mode of MODES) {
      const { lines } = view[mode].road, [, right] = lines.rims, out = (x) => lines.at(right.out, x) - lines.at(right.shut, x) * EDGE_OUT_M;
      if (near(s, START - 40, 0.2)) at[mode] = { ink: [8, 30, 55].map((x) => seen(inked[mode](lines, x))), out: [8, 30, 55].map((x) => Math.round(out(x) * 10) / 10), lanes: [8, 55].map((x) => lines.hasLane(1, lines.markOf(x))), two: lines.hasLane(2, lines.markOf(8)) };
      if (near(s, START + 40, 0.2)) at[`${mode} past`] = [seen(inked[mode](lines, 8)), Math.round(out(8) * 10) / 10, lines.hasLane(1, lines.markOf(8)), lines.ended];
    }
  });
  for (const mode of MODES) {
    assert.deepEqual([at[mode].ink[0], at[mode].ink[2]], ["y=-1.7 w-1.7 w=5.1", "y=-1.7 w=1.7"]); assert.match(at[mode].ink[1], /^y=-1\.7 w-1\.7 w=3\.[2-6]$/);
    assert.ok(near(at[mode].out[0], 5.1, 0.2) && near(at[mode].out[1], 3.4, 0.4) && near(at[mode].out[2], 1.7, 0.2), `${at[mode].out}`);
    assert.deepEqual([at[mode].lanes, at[mode].two], [[true, false], false]);
    assert.deepEqual(at[`${mode} past`], ["y=-1.7 w=1.7", 1.7, true, false]);
  }
});

test("values that cannot be change nothing: the same picture as without them, and the rest of the message counts", () => {
  const plain = [], broken = [], one = (into, more) => drive(3, (s) => ({ lines: AFTER.map((l, i) => (i === 1 ? { ...l, ...more(s) } : l)), marks: [{ id: 1, kind: "stopLine", color: "white", alpha: 1, xy: [80 - s, -2, 80.4 - s, -2, 80.4 - s, 2, 80 - s, 2] }] }), (view, t) => { if (t > 0.5) into.push(JSON.stringify([view.pretty.road.lines.strokes, view.pretty.road.marks.length, view.ffsd.road.lines.paints(), view.ffsd.road.lines.left, view.ffsd.road.marks.length])); });
  one(plain, () => ({})); const kinds = [{ begin: NaN, end: 1000 }, { bends: [1, 2, 3] }, { bends: [40, 20, 3.4, 0] }, { bends: [NaN, 20, 3.4, 0] }, { begin: 0, end: 0, bends: [] }];
  one(broken, (s) => kinds[Math.floor(s) % kinds.length]);
  assert.ok(plain.length > 100 && plain[100].includes("stopLine") === false && JSON.parse(plain[100])[4] === 1); assert.deepEqual(broken, plain);
});

test("the message goes away in front of a pocket: our left line stays until the model tells where it is", () => {
  const least = { ffsd: 9 };
  drive(6, (s, n) => (s > START - 40 ? null : pocket(s, n)), (view, t) => {
    if (t < 1.5) return;
    const all = view.ffsd.road.lines ? inked.ffsd(view.ffsd.road.lines, 8).filter((o) => near(o.y, -W / 2, 0.4)).reduce((sum, o) => sum + o.much, 0) : 0;
    least.ffsd = Math.min(least.ffsd, all);
  });
  assert.ok(least.ffsd > 0.6, `down to ${least.ffsd}`);
});

test("we change into the pocket: its lines keep their looks, only their numbers change", () => {
  let looks = 1, last = null; const go = (s) => { const u = Math.max(0, Math.min(1, (s - START - 5) / 45)); return -W * u * u * (3 - 2 * u); };
  drive(7, (s, n) => { const y = go(s), own = Math.round(y / W), { lines } = pocket(Math.min(s, START + 29), n); return { center: Array.from({ length: 12 }, (_, k) => [k * 10 - 10, own * W - y]).flat(), lines: lines.map((l) => ({ ...l, place: l.place - own, ...(l.bends && { bends: l.bends.map((v, i) => (i < 2 ? v - Math.max(0, s - START - 29) : v)) }), ...(l.begin && { begin: l.begin - Math.max(0, s - START - 29) }) })) }; },
    (view, t, s) => { if (s < START) return; for (const mode of MODES) for (const o of view[mode].road.lines.tracks) looks = Math.max(looks, o.looks.length); last = MODES.map((mode) => seen(inked[mode](view[mode].road.lines, 25))); });
  assert.equal(looks, 1); assert.deepEqual(last, Array(2).fill("y=-1.7 w-1.7 w=5.1"));
});

test("ground nobody may drive on is painted a little fainter than the rest, in its own colour", () => {
  const xy = (s, x, y) => [x - s, y, x + 1 - s, y, x + 3 - s, y + 1.5, x + 2 - s, y + 1.5]; let last = null;
  drive(2, (s) => ({ lines: AFTER, marks: [...Array.from({ length: 60 }, (_, i) => ({ id: i, kind: "hatch", color: i % 2 ? "yellow" : "white", alpha: 1, xy: xy(s, 50 + i * 0.5, 2) })), { id: 99, kind: "stopLine", color: "white", alpha: 1, xy: xy(s, 90, 0) }] }), (view) => { last = view; });
  for (const mode of MODES) {
    const { marks } = last[mode].road, hatch = marks.filter((m) => m.kind === "hatch");
    assert.equal(hatch.length, 60); assert.ok(hatch.every((m) => near(m.alpha, 0.7, 0.01)) && near(marks.find((m) => m.kind === "stopLine").alpha, 1, 0.01));
    assert.equal(hatch.filter((m) => m.color === "yellow").length, 30);
  }
});

test("hatched ground begins at the line that is drawn, and its rim is one, however wrong each message is", () => {
  const wrong = (n, k, most) => most * Math.sin(n * 2.7 + k), SPEED = 12, met = { pretty: 0, ffsd: 0 }, before = { pretty: new Map(), ffsd: new Map() };
  const told = (s, n) => {
    const off = wrong(n, 0, 0.35), near = off - W / 2 - 0.05, far = off - W / 2 - 2.2 + wrong(n, 1, 0.2), z = 20 - s + wrong(n, 2, 0.4), marks = [];
    for (let x = 0; x < 80; x += 2.5) marks.push({ id: 1 + 2 * x, kind: "hatch", color: "yellow", alpha: 1, xy: [x + z, near, x + z + 0.4, near, x + z - 1.8, far + 0.07, x + z - 2.2, far + 0.07] });
    for (let x = 0; x < 80; x += 5) marks.push({ id: 1000 + x, kind: "hatch", color: "yellow", alpha: 1, xy: [x + z, far - 0.08, x + z + 5, far - 0.08, x + z + 5, far + 0.08, x + z, far + 0.08] });
    return { lines: PLAIN, marks, center: Array.from({ length: 12 }, (_, k) => [k * 10 - 10, off]).flat() };
  };
  drive(4, told, (view, t, s) => {
    if (t < 0.8) return;
    for (const mode of MODES) {
      const { marks, lines } = view[mode].road, rims = [], now = new Map(), line = (x) => lines.at(lines.lat, x) + lines.offset(0) * Math.sqrt(1 + lines.slopeAt(x) ** 2);
      for (const m of marks) {
        const p = [0, 1, 2, 3].map((i) => [m.pts[2 * i], m.pts[2 * i + 1]]), right = p.filter((c) => c[1] > Math.max(...p.map((v) => v[1])) - 0.3);
        if (m.x0 < 0 || m.x1 > 45) continue;
        if (m.x1 - m.x0 > 4) { rims.push(p); continue; }
        for (const [x, y] of right) assert.ok(near(line(x) - y, 0.05, 0.03), `${mode} ${t.toFixed(2)} s, ${x.toFixed(1)} m: ${(line(x) - y).toFixed(3)}`);
        met[mode]++;
      }
      rims.sort((a, b) => a[0][0] - b[0][0]);
      const ends = (p) => { const x = [...p].sort((a, b) => a[0] - b[0]); return [x.slice(0, 2), x.slice(2)].map((two) => two.sort((a, b) => a[1] - b[1]).flat()); };
      const all = rims.map(ends).sort((a, b) => a[0][0] - b[0][0]);
      for (let i = 1; i < all.length; i++) assert.ok(all[i][0].every((v, k) => near(v, all[i - 1][1][k], 0.03)), `${mode} ${t.toFixed(2)} s: a rim in pieces`);
      if (all.length) { now.set("rim", all[0][0][1]); }
      before[mode] = now;
    }
  }, { v: SPEED });
  for (const mode of MODES) assert.ok(met[mode] > 1000, `${mode} ${met[mode]}`);
});

test("hatched ground that goes stays where it is on the road, whatever becomes of the line it began at", () => {
  const BENT = { bends: [30, 50, W, 0] }, GONE = 1, bar = (x) => [x, -1.8, x + 0.4, -1.8, x - 1.8, -3.9, x - 2.2, -3.9], own = [line(0, "dashed", "white", { begin: 46, end: 1000 }), line(1, "solid", "white", { edge: true })];
  const bars = (alpha) => [10, 15, 20, 25].map((x, id) => ({ id, kind: "hatch", color: "yellow", alpha, xy: bar(x) })), center = (y) => ({ center: Array.from({ length: 12 }, (_, k) => [k * 10 - 10, y]).flat() });
  const cases = {
    "they fade together": (left) => (left > 0 ? { lines: [line(-1, "solid", "yellow", { ...BENT, alpha: left }), ...own], marks: bars(left) } : { lines: own }),
    "the line is told without its bend": () => ({ lines: [line(-1, "solid", "yellow"), ...own] }),
    "the same, and the bars are told on": () => ({ lines: [line(-1, "solid", "yellow"), ...own], marks: bars(1) }),
    "another lane is ours meanwhile": () => ({ lines: own.map((l) => ({ ...l, place: l.place + 1 })), ...center(-W) }),
    "the road is told no more": () => ({ center: [], lines: [] }),
    "nothing is told any more": () => null,
  };
  for (const [name, then] of Object.entries(cases)) {
    const was = { pretty: new Map(), ffsd: new Map() }, most = { pretty: 0, ffsd: 0 }, after = { pretty: 0, ffsd: 0 };
    drive(2.5, (s, n) => (n * 0.1 < GONE - 1e-6 ? { lines: [line(-1, "solid", "yellow", BENT), ...own], marks: bars(1) } : then(1 - 2 * (n * 0.1 - GONE) - 0.2)), (view, t) => {
      if (t < 0.7) return;
      for (const mode of MODES) {
        const now = new Map();
        for (const m of view[mode].road?.marks || []) { const key = m.key ?? Math.round((m.x0 + 2.2) / 5); now.set(key, [...m.pts]); if (t > GONE + 0.05) after[mode]++; const old = was[mode].get(key); if (old) most[mode] = Math.max(most[mode], ...m.pts.map((v, i) => Math.abs(v - old[i]))); }
        was[mode] = now;
      }
    }, { v: 0 });
    for (const mode of MODES) { assert.ok(after[mode] > 20, `${mode}, ${name}: ${after[mode]}`); assert.ok(most[mode] < 0.02, `${mode}, ${name}: ${most[mode].toFixed(2)} m in one frame`); }
  }
});
