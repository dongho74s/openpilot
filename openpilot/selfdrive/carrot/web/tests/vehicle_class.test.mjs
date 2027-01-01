import assert from "node:assert/strict";
import test from "node:test";

import { LiveState, VEHICLE_CLASS_FOCAL_FRAC, vehicleClassKind } from "../src/features/drive/contents/traverse_live/state.js";

const det = (kind, forward, lateral, widthM) => ({
  kind, conf: 0.9,
  cx: 0.5 + VEHICLE_CLASS_FOCAL_FRAC * lateral / forward,
  w: widthM / forward * VEHICLE_CLASS_FOCAL_FRAC,
});

test("vehicle-kind shadow matches by bearing and plausible width", () => {
  const dets = [det("truck", 30, 3.6, 2.45), det("moto", 15, -3.6, 0.8)];
  assert.equal(vehicleClassKind(dets, 30, 3.6), "truck");
  assert.equal(vehicleClassKind(dets, 15, -3.6), "moto");
  assert.equal(vehicleClassKind(dets, 30, -3.6), null);   // other lane
  assert.equal(vehicleClassKind(dets, 8, 0.96), null);    // same bearing, width impossible at 8 m
  assert.equal(vehicleClassKind([], 30, 0), null);
  assert.equal(vehicleClassKind(dets, 0.5, 0), null);
});

test("stale shadow data draws cars again", () => {
  const st = new LiveState();
  st.onVehicleClass([det("truck", 30, 0, 2.45)], 100);
  assert.equal(st.kindFor(30, 0, 100.5), "truck");
  assert.equal(st.kindFor(30, 0, 102), null);
  st.onVehicleClass([{ kind: "spaceship", cx: 0.5, w: 0.1 }], 103);
  assert.equal(st.kindFor(30, 0, 103), null);
});

test("a person at the place of a moving vehicle rides a motorcycle", () => {
  const st = new LiveState();
  st.onVehicleClass([det("ped", 15, 0, 0.6)], 100);
  assert.equal(st.kindFor(15, 0, 100, 12), "moto");
  assert.equal(st.kindFor(15, 0, 100, 1), "ped");
  assert.equal(st.kindFor(15, 0, 100), "ped");
});
