import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import { egoModel, egoState, lampLevels } from "../src/features/drive/contents/traverse_live/pretty_ego.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";

function sample(flags, turn = 0, car = {}, bus = 0) {
  const st = new LiveState();
  st.egoModel = egoModel("CHEVROLET_BOLT_EUV");
  st.onCarState({ canValid: true, ...car }, 10);
  st.onCanFrames([{ bus, addr: 0x140, age: 0, d: Uint8Array.of(flags, 0, turn, 0) }], 10);
  return st;
}

test("EV, EUV and pedal configurations share one car, Volt and unknown cars keep the fallback", () => {
  for (const name of ["BOLT", "BOLT_EV", "BOLT_EUV", "BOLT_CC", "BOLT_ACC_PEDAL"]) {
    assert.equal(egoModel("CHEVROLET_" + name), "bolt");
  }
  assert.equal(egoModel("CHEVROLET_TRAVERSE"), "traverse");
  assert.equal(egoModel("CHEVROLET_VOLT"), "generic");
  assert.equal(egoModel(undefined), "generic");
  assert.equal(egoState(new LiveState(), 10), null);
});

test("cluster and web use identical silhouettes and lamp masks", () => {
  for (const file of ["ego_bolt", "ego_bolt_lamp", "ego_traverse", "ego_traverse_lamp"]) {
    const read = (path) => readFileSync(new URL(path + "/" + file + ".png", import.meta.url));
    assert.deepEqual(read("../assets/pretty"), read("../../cluster/assets/layout2_vehicles"));
  }
});

test("Bolt tail strips are separate from the two brake lamps, high stop lamp and reverse light", () => {
  for (const [flags, level] of [[0, 0], [2, 1], [0x12, 2], [0x92, 3]]) {
    const state = egoState(sample(flags, 0, { brakePressed: true }), 10);
    assert.equal(state.lamps, level);
    assert.deepEqual(lampLevels(state), { left: 0, right: 0, stop: 0, tail: level ? 0.72 : 0, reverse: 0 });
  }
  const reversing = egoState(sample(0x40, 0, { gearShifter: "reverse" }), 10);
  assert.deepEqual(lampLevels(reversing), { left: 1, right: 1, stop: 1, tail: 0, reverse: 1 });
});

test("turn and hazards flash the bumper without flashing the centre stop lamp", () => {
  const state = egoState(sample(0x52, 0, { leftBlinker: true }), 10);
  const dark = { left: { lit: 0 }, right: { lit: 0 } };
  assert.deepEqual(lampLevels(state, dark), { left: 0, right: 1, stop: 1, tail: 0.72, reverse: 0 });
  const hazard = egoState(sample(0x52, 0x80), 10);
  assert.deepEqual(lampLevels(hazard, dark), { left: 0, right: 0, stop: 1, tail: 0.72, reverse: 0 });
  assert.equal(lampLevels(hazard, { left: { lit: 1 }, right: { lit: 1 } }).right, 1);
});

test("stale data, bus echoes and invalid CAN cannot keep lamps on", () => {
  const st = sample(0x52, 0x80, { gearShifter: "reverse" });
  for (const s of [egoState(st, 12), egoState(sample(0x52, 0, { canValid: false }), 10),
    egoState(sample(0x52, 0, { canTimeout: true }), 10), egoState(sample(0x52, 0, {}, 130), 10)]) {
    assert.deepEqual(lampLevels(s), { left: 0, right: 0, stop: 0, tail: 0, reverse: 0 });
  }
  st.onCarState({ canValid: true, brakeLightsValid: true, brakeLights: true }, 14);
  assert.deepEqual(lampLevels(egoState(st, 14)), { left: 1, right: 1, stop: 1, tail: 0, reverse: 0 });
});
