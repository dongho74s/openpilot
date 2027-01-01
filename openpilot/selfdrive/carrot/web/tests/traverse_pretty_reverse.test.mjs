// Pretty mode while reversing: the rear parking sensors' line and the way the rear goes
import assert from "node:assert/strict";
import test from "node:test";

import { TraverseLiveLink } from "../src/features/drive/contents/traverse_live/link.js";
import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { BOX, ReverseMotion, guideLines, lineColor, reach, readRear, reverseBox, sensorLine, zoneReach } from "../src/features/drive/contents/traverse_live/pretty_reverse.js";

const WHITE = [255, 255, 255];
test("the nearest distance is its zone's, the others are at their level", () => {
  assert.deepEqual(zoneReach(null), [1, 1, 1]);
  assert.deepEqual(zoneReach({ cm: 35, zones: [0, 2, 3, 0] }), [reach(80), reach(35), 1]);      // counted from the right
  assert.deepEqual(zoneReach({ cm: null, zones: [1, 0, 0, 0] }), [1, 1, reach(22)]);
});
test("the line comes in and turns red where something is near", () => {
  const line = sensorLine(zoneReach({ cm: 20, zones: [1, 0, 0, 0] }), WHITE), right = line.filter((o) => o.x > 40 && o.color[3] > 0.9), left = line.find((o) => o.x < -60 && o.y > 250);
  assert.ok(right.some((o) => o.color[0] === 239 && o.color[1] === 68)); assert.ok(left.color[3] < 0.5 && left.color[1] === 255);
  assert.ok(Math.max(...right.map((o) => Math.hypot(o.x, o.y - 212))) < Math.hypot(left.x, left.y - 212));
  assert.deepEqual(lineColor(reach(80), WHITE), [255, 196, 0, 1]);
});
test("with the wheel to the left the rear goes to the left", () => {
  const ends = (deg) => guideLines(deg).map((l) => l.at(-1)[0]), [l, r] = ends(0), [tl, tr] = ends(300);
  assert.ok(Math.abs(l + r) < 1e-6 && l < 0); assert.ok(tl < l - 20 && tr < r - 20);
});
test("it is there in R only, not while the lever passes, and old readings go", () => {
  const m = new ReverseMotion(), run = (from, to, now) => { let v; for (let t = from; t < to; t += 1 / 60) v = m.update(now, t); return v; };
  assert.equal(run(0, 1, { gear: "D", steer: 0 }), null); assert.equal(run(1, 1.2, { gear: "R", steer: 0 }), null); assert.equal(run(1.2, 2, { gear: "D", steer: 0 }), null);
  const rear = readRear({ cm: 50, zones: [0, 2, 0, 0] }), on = run(2, 4, { gear: "R", rear, steer: 90 });
  assert.equal(on.alpha, 1); assert.equal(on.driving, 0); assert.equal(on.rear.cm, 50); assert.equal(on.rearAlpha, 1); assert.ok(Math.abs(on.steer - 90) < 1);
  const quiet = run(4, 5, { gear: "R", steer: 90 }); assert.equal(quiet.rear, null); assert.equal(quiet.alpha, 1);
  assert.equal(run(5, 6, { gear: "D", steer: 0 }), null);
});
test("nonsense from the sensors is not read; the message reaches the view", () => {
  for (const bad of [null, {}, { cm: "3", zones: [0, 0, 0, 0] }, { cm: 3, zones: [1] }, { cm: -4, zones: [0, 0, 0, 0] }]) assert.equal(readRear(bad), null);
  const heard = [], link = new TraverseLiveLink({ raw: (name, d) => heard.push([name, d]) }, { base: "", navi: true }), body = new TextEncoder().encode('rearPark{"cm":44,"zones":[0,2,0,0]}');
  link.onRaw(Uint8Array.from([8, ...body]), 1);
  assert.deepEqual(heard, [["rearPark", { cm: 44, zones: [0, 2, 0, 0] }]]);
});
test("it fits every screen", () => {
  for (const [w, h] of [[1920, 480], [1920, 1280], [900, 1000], [480, 1000], [850, 390]]) {
    const L = M.prettyLayout(w, h), b = reverseBox(L);
    assert.ok(b.k > 0.2 && b.top >= L.scene.y && b.top + BOX.high * b.k <= L.scene.y + L.scene.h + 1 && b.cx - BOX.half * b.k >= 0, `${w}x${h}`);
  }
});
