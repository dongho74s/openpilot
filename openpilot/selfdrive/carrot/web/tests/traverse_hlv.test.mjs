// What HLV mode is told on a car without radar, camera objects and Jetson (traverse_hlv_comma/adapter.js)
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import "../js/realtime/raw_capnp.js";
import { hear, readAround } from "../src/features/drive/contents/traverse_hlv_comma/adapter.js";
import { FfsdMotion } from "../src/features/drive/contents/traverse_hlv/ffsd_motion.js";
import { TraverseLiveLink } from "../src/features/drive/contents/traverse_hlv/link.js";
import { prettyInput } from "../src/features/drive/contents/traverse_hlv/pretty_view.js";
import { LiveState } from "../src/features/drive/contents/traverse_hlv/state.js";
import { TraverseLiveLink as PrettyLink } from "../src/features/drive/contents/traverse_live/link.js";

const XS = Array.from({ length: 33 }, (_, i) => 192 * (i / 32) ** 2), line = (y) => ({ x: XS, y: XS.map(() => y) });
let clock = 0;
/** around(s): what the comma tells of the cars then; each test has a later time of its own. */
function drive(seconds, { v = 15, around = () => null, lead = null, car = {}, can = null, light = null } = {}) {
  const st = new LiveState(), motion = new FfsdMotion(), memo = {}, start = clock += 1000;
  let view, input;
  for (let i = 0; i <= seconds * 60; i++) {
    const s = i / 60, t = start + s;
    if (i % 6 === 0) {
      st.onCarState({ vEgo: v, vEgoCluster: v, gearShifter: "drive", ...car }, t); st.onSelfdrive({ enabled: true }, t);
      st.onModel({ laneLines: [-5.1, -1.7, 1.7, 5.1].map(line), laneLineProbs: [0.9, 0.9, 0.9, 0.9], roadEdges: [line(-8), line(8)], position: line(0) }, t);
      st.onRadar({ leadOne: lead || { status: false } }, t);
      if (can) st.onCanFrames(can.map((f) => ({ ...f, age: 0 })), t);
      if (light) hear("trafficLight", light, t);
    }
    if (i % 12 === 0 && around(s)) hear("aroundCars", around(s), t);
    st.advance(t);
    input = prettyInput(st, t, [2, 2, 2, 2], 0, memo, null);
    view = motion.update(input, st, t, [2, 2, 2, 2]);
  }
  return { view, input, st, t: start + seconds };
}
const one = (over) => ({ id: 1001, kind: "car", x: 30, y: 3.4, speed: 15, across: 0, faces: 1, ...over });

test("cars the comma's cameras see are drawn where they are, with their kind and way", () => {
  const { view } = drive(3, { around: () => ({ cars: [one(), one({ id: 1002, kind: "truck", x: 20, y: -3.4 }), one({ id: 1003, x: 50, y: -6.5, speed: -12, faces: -1 })].map((c) => ({ ...c })), lead: null }) });
  const near = view.cars.find((c) => c.lateral > 2 && c.forward > 25 && c.forward < 35), truck = view.cars.find((c) => c.kind === "truck");
  assert.ok(near && near.opacity > 0.9 && !near.oncoming); assert.ok(Math.abs(truck.forward - 20) < 3 && truck.lateral < -2);
  assert.ok(view.cars.some((c) => c.oncoming)); assert.equal(view.cars.length, 3);
});
test("they go when the comma tells of them no more", () => {
  const { view } = drive(5, { around: (s) => (s < 2 ? { cars: [one()], lead: null } : { cars: [], lead: null }) });
  assert.equal(view.cars.length, 0);
});
test("the one we follow is drawn once, and where the picture shows him while we stand", () => {
  const lead = { status: true, dRel: 14, yRel: 0, vRel: 0, vLead: 0, radar: false };
  const { view } = drive(3, { v: 0, lead, around: () => ({ cars: [], lead: { x: 7, y: 1.8 } }) });
  assert.equal(view.cars.length, 1); assert.ok(Math.abs(view.cars[0].forward - 7) < 1 && view.cars[0].lead);
  const same = drive(3, { lead: { ...lead, dRel: 28.4, vLead: 15 }, around: () => ({ cars: [one({ y: 0.3, x: 33 })], lead: null }) }).view;
  assert.equal(same.cars.length, 1);
});
test("a car with a front camera of its own is told by that one alone", () => {
  const { view } = drive(3, { around: () => ({ cars: [one()], lead: null }), can: [{ bus: 1, addr: 0x420, d: new Uint8Array(8) }] });
  assert.equal(view.cars.length, 0);
});
test("the blind spot of the B1 board and the navigation's light", () => {
  const { input, st, t } = drive(1, { car: { leftBlindspot: true, blindspotApproach: { valid: true, left: { lit: true, state: "approaching", approachKph: 12 }, right: {} } }, light: { lamp: "red", remain: 20, distance: 80 } });
  assert.deepEqual(input.bsm, [true, false]); const frame = st.frame(0, 0x142, t, 0.5); assert.equal(frame[0], 0x40); assert.equal(frame[4], 12);
  assert.equal(input.road.navi.lamp, "red"); assert.ok(input.road.navi.seconds >= 19);
});
test("only HLV mode asks for the cars; nonsense is not read", () => {
  assert.equal(new TraverseLiveLink({}, { base: "", navi: true }).path("viz"), "/ws/viz?navi=1&cars=1");
  assert.equal(new PrettyLink({}, { base: "", navi: true }).path("viz"), "/ws/viz?navi=1&cars=1");
  assert.equal(readAround(null), null); assert.equal(readAround({ cars: 3 }), null);
  assert.deepEqual(readAround({ cars: [one({ x: "no" }), one({ kind: "ufo" })], lead: { x: -4, y: 0 } }), { cars: [], lead: null });
});
test("its one file holds the 3D road", () => {
  const bundle = readFileSync(new URL("../js/generated/traverse-hlv.js", import.meta.url), "utf8");
  assert.match(bundle, /CarrotTraverseHlv/); assert.match(bundle, /WebGLRenderer|webgl2/); assert.match(bundle, /aroundCars/);
});
