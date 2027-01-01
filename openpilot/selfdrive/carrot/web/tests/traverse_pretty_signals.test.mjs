import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { PrettyRenderer, prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import "../js/realtime/raw_capnp.js";

// cereal.Event(carState) from pycapnp on car.capnp @ e63a6860: vEgo 20, leftBlinker and hazardLights on. SHORT is the
// same message with the carState pointer's data section cut from 22 words to 21, as a struct from an older schema
// would be: hazardLights (bit 1360, word 21) is then past its end.
const CAR_STATE_SIGNALS_BASE64 = "AAAAACwAAAAAAAAAAgABAADKmjsAAAAAFQAAAAAAAAAAAAAAFgASAAAAoEEAAAAAIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";
const CAR_STATE_SHORT_BASE64 = "AAAAACwAAAAAAAAAAgABAADKmjsAAAAAFQAAAAAAAAAAAAAAFQASAAAAoEEAAAAAIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";
const decode = (b64) => globalThis.CarrotRawCapnp.decodeHudEvent("carState", Uint8Array.from(Buffer.from(b64, "base64")));

test("carState's hazard switch decodes from the wire, and reads as off from an older, shorter struct", () => {
  const cs = decode(CAR_STATE_SIGNALS_BASE64);
  assert.equal(cs.vEgo, 20);
  assert.deepEqual([cs.leftBlinker, cs.rightBlinker, cs.hazardLights], [true, false, true]);
  const old = decode(CAR_STATE_SHORT_BASE64);
  assert.equal(old.hazardLights, false, "a bool past the data section is its default, not the next bytes");
  assert.equal(old.leftBlinker, true);
});

test("the blinkers and the hazard switch reach the pretty input while the drive is live", () => {
  const st = new LiveState();
  const t = 50;
  st.onCarState({ vEgo: 15, leftBlinker: false, rightBlinker: true, hazardLights: false }, t);
  st.onModel({ laneLines: [0, 1, 2, 3].map(() => ({ x: [0, 50], y: [0, 0] })), laneLineProbs: [0, 0, 0, 0], roadEdges: [], position: { x: [], y: [] } }, t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).signals, { left: false, right: true, hazard: false });
  st.onCarState({ vEgo: 15, hazardLights: true }, t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).signals, { left: false, right: false, hazard: true });
  assert.equal(prettyInput(st, t + 3, [], 0).signals, null, "nothing once the drive stops coming");
});

test("a lamp comes up quickly, holds, and dims a little slower, 80 times a minute", () => {
  assert.equal(M.signalLevel(0), 0);
  assert.equal(M.signalLevel(M.SIGNAL_RISE_S), 1);
  assert.equal(M.signalLevel(0.2), 1);
  assert.ok(M.signalLevel(M.SIGNAL_ON_S + M.SIGNAL_FALL_S / 2) > 0.4 && M.signalLevel(M.SIGNAL_ON_S + M.SIGNAL_FALL_S / 2) < 0.6);
  assert.equal(M.signalLevel(0.7), 0);
  assert.equal(M.signalLevel(M.SIGNAL_PERIOD_S + 0.2), 1);
  assert.equal(M.SIGNAL_PERIOD_S, 0.75);
  assert.deepEqual(M.signalSides({ left: true }), [true, false, false]);
  assert.deepEqual(M.signalSides({ hazard: true }), [true, true, true]);
  assert.deepEqual(M.signalSides({ left: true, right: true }), [true, true, true], "both blinkers at once are hazards");
  assert.deepEqual(M.signalSides(null), [false, false, false]);
});

test("a side flashes from the moment it comes on; hazards flash both sides together; letting go fades it out", () => {
  const s = new M.PrettySmoother();
  const step = (signals, from, to) => { let v; for (let t = from; t <= to + 1e-9; t += 0.05) v = s.update({ speedKph: 60, signals }, t); return v; };
  let v = step(null, 0, 1);
  assert.deepEqual([v.signals.left.show, v.signals.right.show, v.signals.hazard], [0, 0, 0]);
  // left on at 1.05: lit at once (0.2 s in), dark between flashes but still shown, the right side untouched
  v = step({ left: true }, 1.05, 1.25);
  assert.equal(v.signals.left.lit, 1);
  assert.equal(v.signals.left.show, 1);
  assert.equal(v.signals.right.show, 0);
  v = step({ left: true }, 1.3, 1.65);
  assert.equal(v.signals.left.lit, 0);
  assert.equal(v.signals.left.show, 1);
  v = step({ left: true }, 1.7, 2.05);   // the next flash, one period after the first
  assert.equal(v.signals.left.lit, 1);
  // let go mid-flash: the lamp dims, the tell-tale fades out
  v = step(null, 2.1, 2.15);
  assert.ok(v.signals.left.lit > 0 && v.signals.left.lit < 1 && v.signals.left.show > 0 && v.signals.left.show < 1);
  v = step(null, 2.2, 2.7);
  assert.deepEqual([v.signals.left.lit, v.signals.left.show], [0, 0]);
  // a right signal that becomes hazards: both sides restart together, in step
  step({ right: true }, 3.0, 3.3);
  v = step({ hazard: true }, 3.35, 3.55);
  assert.equal(v.signals.left.lit, v.signals.right.lit);
  assert.equal(v.signals.left.lit, 1);
  assert.equal(v.signals.hazard, 1);
  v = step({ hazard: true }, 3.6, 3.95);
  assert.deepEqual([v.signals.left.lit, v.signals.right.lit], [0, 0]);
  // hazards off with the left stalk on: the left starts afresh, the hazard sign fades
  v = step({ left: true }, 4.0, 4.2);
  assert.ok(v.signals.left.lit === 1 && v.signals.right.show < 1 && v.signals.hazard < 1);
});

/** The tell-tales the renderer draws for a smoothed view, on the external HUD's own layout. */
function drawnSignals(signals, at) {
  const s = new M.PrettySmoother();
  let view;
  for (let t = 0; t <= at + 1e-9; t += 0.05) view = s.update({ speedKph: 60, signals }, t);
  const r = Object.create(PrettyRenderer.prototype);
  r.layout = M.prettyLayout(1920, 480);
  r.p = { ellipseGradient() {} };
  r.ctx = { beginPath() {}, arc() {}, fill() {}, stroke() {} };
  const icons = [];
  r.icon = (name, x, y, size, c) => { icons.push({ name, x, y, size, alpha: c[3] }); return true; };
  r.drawSignals(view, M.palette(true));
  return { icons, ego: M.carBox(r.layout.scene, 0, M.EGO_DEPTH) };
}

test("the arrows sit either side of our car at its lamps, the hazard sign on its rear window", () => {
  assert.deepEqual(drawnSignals(null, 1).icons, []);
  const { icons, ego } = drawnSignals({ left: true }, 0.2);
  assert.deepEqual(icons.map((i) => i.name), ["arrowshape.left.fill"]);
  const [left] = icons;
  assert.ok(left.x + left.size / 2 < ego.cx - ego.w / 2, "clear of the car's body");
  assert.ok(left.y < ego.gy && left.y > ego.gy - ego.h * 0.6, "level with the rear lamps");
  const hz = drawnSignals({ hazard: true }, 0.2).icons;
  assert.deepEqual(hz.map((i) => i.name), ["arrowshape.left.fill", "arrowshape.right.fill", "hazardsign.fill"]);
  const [l, r, sign] = hz;
  assert.ok(Math.abs((l.x + r.x) / 2 - ego.cx) < 1e-6 && l.y === r.y, "symmetric");
  assert.ok(sign.x === ego.cx && sign.y < ego.gy - ego.h * 0.6 && sign.y > ego.gy - ego.h, "on the rear window");
  // between flashes the arrow stays, dimmed
  const dark = drawnSignals({ left: true }, 0.6).icons[0];
  assert.ok(dark.alpha > 0.15 && dark.alpha < left.alpha / 2, `${dark.alpha} vs ${left.alpha}`);
});

test("the icon atlas has the tell-tales' SF Symbols, and its exporter keeps them", () => {
  const atlas = JSON.parse(readFileSync(new URL("../assets/pretty/icons.json", import.meta.url), "utf8"));
  const exporter = readFileSync(new URL("../../cluster/tools/export_pretty_icons.swift", import.meta.url), "utf8");
  for (const name of ["arrowshape.left.fill", "arrowshape.right.fill", "hazardsign.fill"]) {
    assert.ok(Array.isArray(atlas.icons[name]), name);
    assert.ok(exporter.includes(`"${name}"`), name);
  }
});
