import assert from "node:assert/strict";
import test from "node:test";

import {
  buildVehicleStateHtml,
  decodeVehicleFrame,
  VehicleStateStore,
} from "../src/features/tools/vehicle_state.js";

// Synthetic frames: bytes inverse-computed from the DBC / vehicle_care formulas so the decoded values match
// the route 00000118 parked readings found in the 2026-12-22 survey (odometer 116,819 km, fuel 31 %,
// oil life 66 %, coolant 34 C, battery 13.66 V, charge 75 %, rpm 845, throttle 0 %). The original frame
// bytes were not kept, so these are not captured frames.
const FRAMES = [
  { bus: 0, addr: 0xc9, age: 0, d: Uint8Array.from([0, 0x0d, 0x34, 0, 0, 0, 0, 0]) },        // 845 rpm, 0 %
  { bus: 0, addr: 0x370, age: 0, d: Uint8Array.from([0, 0, 0x20, 0, 0, 0]) },                  // gap level 2
  { bus: 2, addr: 0x510, age: 0, d: Uint8Array.from([0, 0, 16, 0]) },                          // 1.6 s
  { bus: 0, addr: 0x1f5, age: 0, d: Uint8Array.from([0, 0, 0, 1, 0, 0, 0, 0]) },               // P
  { bus: 0, addr: 0x3fc, age: 0, d: Uint8Array.from([0, 0, 0, 0, 86, 0, 0, 0]) },              // 3 C
  { bus: 0, addr: 0x4c1, age: 0, d: Uint8Array.from([0, 0, 74, 60, 0, 0, 0, 0]) },             // 34 / 20 C
  { bus: 0, addr: 0x4d1, age: 0, d: Uint8Array.from([0, 0, 0, 0, 0, 79, 0, 0]) },              // 31 %
  { bus: 0, addr: 0x3f9, age: 0, d: Uint8Array.from([0, 0, 0, 0, 0, 0, 168, 0]) },            // 66 %
  { bus: 0, addr: 0x120, age: 0, d: Uint8Array.from([0, 0x72, 0x14, 0xc0, 0]) },               // 116,819 km
  { bus: 0, addr: 0x3f3, age: 0, d: Uint8Array.from([0xe0, 0x20, 0x13, 0x88, 0x35, 0x5c]) },   // 13.66 V, +5 A
  { bus: 0, addr: 0x4ef, age: 0, d: Uint8Array.from([0, 191, 0, 0]) },                          // 75 %
];

test("vehicle state decodes the surveyed parked readings", () => {
  const store = new VehicleStateStore();
  assert.equal(store.applyFrames(FRAMES, 100_000), true);
  const html = buildVehicleStateHtml(store, 100_000, "live");
  for (const expected of ["845 rpm", "116,819 km", "34°C", "31%", "66%", "13.66 V", "+5.0 A", "75%",
                          ">P<", "2단계 · 1.6초", "아직 못 읽음", "타이어 공기압"]) {
    assert.match(html, new RegExp(expected.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")), expected);
  }
});

test("vehicle state ignores unknown frames and the battery raw-sample frame", () => {
  assert.equal(decodeVehicleFrame(0, 0x184, new Uint8Array(8)), null);
  assert.equal(decodeVehicleFrame(1, 0xc9, new Uint8Array(8)), null);
  // 0x3F3 with byte0 bits7-6 = 00 is the periodic raw sample vehicle_care skips
  assert.equal(decodeVehicleFrame(0, 0x3f3, Uint8Array.from([0, 0x20, 0x13, 0x88, 0x35, 0x5c])), null);
  // coolant raw 0 = not ready; odometer with nonzero guard bytes is rejected
  assert.equal(decodeVehicleFrame(0, 0x4c1, Uint8Array.from([0, 0, 0, 60, 0, 0, 0, 0])), null);
  assert.equal(decodeVehicleFrame(0, 0x120, Uint8Array.from([1, 0x72, 0x14, 0xc0, 0])), null);
});

test("vehicle state blanks stale readings instead of holding them", () => {
  const store = new VehicleStateStore();
  store.applyFrames(FRAMES, 100_000);
  assert.equal(store.anyFresh(100_000), true);
  assert.equal(store.get("rpm", 104_000), null);
  assert.equal(store.anyFresh(104_000), false);
  const html = buildVehicleStateHtml(store, 104_000, "no-signal");
  assert.doesNotMatch(html, /845 rpm/);
  assert.match(html, /차량 신호 없음/);
});
