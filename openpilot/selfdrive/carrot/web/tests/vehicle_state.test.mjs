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
  for (const expected of ["845 rpm", "116,819 km", "34", "31%", "66%", "13.66 V", "+5.0 A", "75%",
                          ">P<", "2단계 · 1.6초", "타이어 공기압 (B1)", "G값", "핸들"]) {
    assert.match(html, new RegExp(expected.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")), expected);
  }
});

test("vehicle state ignores unknown frames and the battery raw-sample frame", () => {
  assert.equal(decodeVehicleFrame(0, 0x999, new Uint8Array(8)), null);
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

// Real bus-0 frames captured from route 00000118 (2026-11-29): seg0 parked, seg5 driving ~46 km/h,
// seg15 warm. Values below are what the DBC/vehicle_care formulas give for those exact bytes.
const hex = (s) => Uint8Array.from(s.match(/../g).map((h) => parseInt(h, 16)));
test("vehicle state decodes captured driving frames", () => {
  const d = (addr, s) => decodeVehicleFrame(0, addr, hex(s));
  assert.ok(Math.abs(d(0x3e9, "0c05035e0c0e0362").speedKmh - 49.5) < 0.2);        // 30.77 mph
  assert.ok(Math.abs(d(0x348, "05c905c909").wheelFlKmh - 46.1) < 0.2);
  assert.ok(Math.abs(d(0x34a, "05cd05cd09").wheelRrKmh - 46.2) < 0.2);
  assert.ok(Math.abs(d(0x1e5, "5cff3630000001fd").steerAngleDeg - -12.6) < 0.1);  // parked seg0
  assert.equal(d(0x12a, "10f0706b00003085").systemVoltage, 13.375);
  assert.equal(d(0x12a, "10f0706b00003085").doorFl, 0);
  assert.equal(d(0x140, "12220180").turnSignal, 0);
  assert.equal(d(0x140, "12220180").intellibeam, 1);
  assert.ok(Math.abs(d(0x4d1, "006f2601904d0000").oilTempC - 71) < 0.1);          // warm seg15
  assert.equal(d(0x3f9, "0042875e6900a917").generatorLoadPct, 0x17);
  assert.ok(Math.abs(d(0x1c4, "2702c2e9020007ff").gasPedalPct - 0) < 0.1);
  const store = new VehicleStateStore();
  store.applyFrames([
    { bus: 0, addr: 0x348, age: 0, d: hex("05c905c909") },
    { bus: 0, addr: 0x34a, age: 0, d: hex("05cd05cd09") },
    { bus: 0, addr: 0x1e9, age: 0, d: hex("0014000e00030000") },
    { bus: 0, addr: 0x1e5, age: 0, d: hex("5c003610000000de") },
  ], 200_000);
  const html = buildVehicleStateHtml(store, 200_000, "live");
  assert.match(html, /46<small>km\/h<\/small>/);       // hero = wheel average, not ECM speed
  assert.match(html, /46\.1<small> km\/h<\/small>/);   // front-left wheel card
  assert.match(html, /G값/);
  assert.doesNotMatch(html, /못 읽음/);
  assert.match(html, /공조 · 실내 \(B1\)/);
});

test("vehicle state decodes the gear step from 0x1F5 byte0", () => {
  const d = (s) => decodeVehicleFrame(0, 0x1f5, hex(s));
  // Captured route 000001c7/1c8 (2026-12-23): byte0 low nibble is the gear, bits5/6 are state flags.
  assert.deepEqual([d("4707000400000900").gear, d("4707000400000900").gearStep], ["D", 7]);  // 71/7, ~61 km/h
  assert.equal(d("4602000400000900").gearStep, 6);   // 70/6 before the 6->7 upshift
  assert.equal(d("0101000400000900").gearStep, 1);   // standstill creep in D
  assert.equal(d("0f0f000100000800").gear, "P");     // 15/15 in P, no step
  assert.equal(d("0f0f000100000800").gearStep, undefined);
  assert.equal(d("0e0e000200000a00").gear, "R");     // 14/14 in R
  assert.equal(d("0d0d000300000800").gear, "N");     // 13/13 in N
  const store = new VehicleStateStore();
  store.applyFrames([{ bus: 0, addr: 0x1f5, age: 0, d: hex("4707000400000900") }], 300_000);
  assert.match(buildVehicleStateHtml(store, 300_000, "live"), />D7</);
  assert.doesNotMatch(buildVehicleStateHtml(store, 300_000, "live"), /변속 단수/);
});

test("vehicle state derives longitudinal G and fuel rate from slopes", () => {
  const store = new VehicleStateStore();
  const speedFrame = (kmh) => {
    const raw = Math.round(kmh / 1.609344 / 0.01);
    return { bus: 0, addr: 0x3e9, age: 0, d: Uint8Array.from([raw >> 8, raw & 0xff, 0, 0, raw >> 8, raw & 0xff, 0, 0]) };
  };
  store.applyFrames([speedFrame(36)], 0);
  store.applyFrames([speedFrame(46.8)], 1000);   // +3 m/s in 1 s
  assert.ok(Math.abs(store.get("longG", 1000) - 0.306) < 0.02);
  assert.ok(store.peaks.accel > 0.28);
  const fuelFrame = (counter) => ({ bus: 0, addr: 0x3f9, age: 0,
    d: Uint8Array.from([0, counter >> 8, counter & 0xff, 0, 0, 0, 168, 30]) });
  store.applyFrames([fuelFrame(1000)], 0);
  store.applyFrames([fuelFrame(1100)], 10000);   // 100 counts in 10 s
  assert.ok(Math.abs(store.get("fuelRateLh", 10000) - 1.21) < 0.05);
});

// B1 low-CAN frames (r5-expand): synthetic bytes inverse-computed from
// gm_global_a_lowspeed_1818125.dbc formulas, not captured frames.
test("B1 frames decode HVAC, audio and analog values", async () => {
  const { decodeB1Frame } = await import("../src/features/tools/vehicle_state.js");
  // Analog: validity bits 5/6/7 set; oil pressure byte1=75 -> 300 kPa,
  // baro byte2=202 -> 101 kPa, trans oil byte3=120 -> 80 C
  const analog = decodeB1Frame(0x102e0042, [0xe0, 75, 202, 120, 0, 0, 0, 0]);
  assert.equal(analog.transOilTempC, 80);
  assert.equal(analog.baroKpa, 101);
  assert.equal(analog.oilPressureKpa, 300);
  // Climate basic: A/C bit5 on, front blower byte1=128 -> ~50 %
  const climate = decodeB1Frame(0x10814001, [0x20, 128, 64, 0]);
  assert.equal(climate.acOn, 1);
  assert.ok(Math.abs(climate.blowerFrontPct - 50.2) < 0.1);
  // Amp: volume byte0=215 -> -20 dB
  const amp = decodeB1Frame(0x106c6000, [215, 0, 0, 0, 0, 0, 0, 0]);
  assert.equal(amp.volumeDb, -20);
  // Unknown id and short frames are ignored
  assert.equal(decodeB1Frame(0x1072c0b9, [16, 0]), null);
  assert.equal(decodeB1Frame(0x102e0000, [0xe0, 75]), null);

  const store = new VehicleStateStore();
  assert.equal(store.applyB1Frames(
    [{ id: 0x102e0042, data: [0xe0, 75, 202, 120, 0, 0, 0, 0], age: 0 },
     { id: 0x10814001, data: [0x20, 128, 64, 0], age: 0 }], 200_000), true);
  const html = buildVehicleStateHtml(store, 200_000, "live");
  for (const expected of ["미션 오일 (B1)", "80", "101.0 kPa", "공조 · 실내 (B1)", "오디오 (B1)"]) {
    assert.match(html, new RegExp(expected.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")), expected);
  }
});

// B1 TPMS + distance-to-empty: real Trailblazer frames, 2026-12-25 11:19-11:22.
// TPMS 24 24 3e 3d 3e 3f -> FL248/RL244/FR248/RR252 kPa (36.0/35.4/36.0/36.5 psi);
// range low17/64 -> 224 km. Pressures arrive every 1.5-2.5 min, so they outlive
// the 3 s stale window but not 10 min.
test("B1 frames decode tire pressures and range, held for minutes", async () => {
  const { decodeB1Frame } = await import("../src/features/tools/vehicle_state.js");
  assert.deepEqual(decodeB1Frame(0x103d4040, [0x24, 0x24, 0x3e, 0x3d, 0x3e, 0x3f]),
                   { tireFlKpa: 248, tireRlKpa: 244, tireFrKpa: 248, tireRrKpa: 252 });
  assert.equal(decodeB1Frame(0x103d4040, [0xa4, 0x24, 0x3e, 0x3d, 0x3e, 0x3f]), null);  // invalid bit
  assert.equal(decodeB1Frame(0x103d4040, [0, 0, 0, 0, 0, 0]), null);
  assert.deepEqual(decodeB1Frame(0x10448060, [0x00, 0x38, 0x00]), { rangeKm: 224 });
  assert.equal(decodeB1Frame(0x10448060, [0x02, 0x38, 0x00]), null);  // invalid bit17

  const store = new VehicleStateStore();
  store.applyB1Frames([{ id: 0x103d4040, data: [0x24, 0x24, 0x3e, 0x3d, 0x3e, 0x3f], age: 120 },
                       { id: 0x10448060, data: [0x00, 0x38, 0x00], age: 5 }], 1_000_000);
  const html = buildVehicleStateHtml(store, 1_000_000, "live");
  for (const expected of ["타이어 공기압 (B1)", "36.0 psi · 248 kPa", "35.4 psi · 244 kPa",
                          "36.5 psi · 252 kPa", "주행 가능 거리 (B1)", "224 km"]) {
    assert.match(html, new RegExp(expected.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")), expected);
  }
  assert.doesNotMatch(html, /못 읽음/);
  // 2 min old on arrival + 5 min on the page: still shown. The range goes after 10 min, the pressures after 12 h.
  assert.equal(store.get("tireFlKpa", 1_000_000 + 300_000), 248);
  assert.equal(store.get("rangeKm", 1_000_000 + 601_000), null);
  assert.equal(store.get("tireFlKpa", 1_000_000 + 601_000), 248);
  assert.equal(store.get("tireFlKpa", 1_000_000 + 12 * 3600_000), null);
  assert.equal(store.anyFresh(1_000_000 + 60_000), false);  // slow keys alone are not "live"
});

// Multipack signals, real Trailblazer capture 2026-12-25 14:34-14:41.
test("B1 frames decode cluster turn, windows, seats, defrost, drive mode", async () => {
  const { decodeB1Frame } = await import("../src/features/tools/vehicle_state.js");
  assert.deepEqual(decodeB1Frame(0x1020c040, [34, 0, 0, 40, 9]),
                   { clusterTurnLeft: 1, clusterTurnRight: 0, clusterHazard: 0 });
  assert.deepEqual(decodeB1Frame(0x1020c040, [6, 0, 0, 42, 13]),
                   { clusterTurnLeft: 0, clusterTurnRight: 0, clusterHazard: 1 });
  assert.deepEqual(decodeB1Frame(0x1064a040, [46, 40]),
                   { windowFl: 6, windowFr: 0, windowRl: 5, windowRr: 5 });
  assert.deepEqual(decodeB1Frame(0x10722040, [12, 9, 60, 44]),
                   { seatDriverMode: 1, seatDriverLevel: 3, seatPassengerMode: 2, seatPassengerLevel: 2 });
  assert.deepEqual(decodeB1Frame(0x10380099, [1]), { rearDefrostOn: 1 });
  assert.deepEqual(decodeB1Frame(0x10254040, [16, 0, 0, 0, 2, 0, 0, 112]),
                   { driveModeBit4: 1, driveModeBit0: 0 });
  const store = new VehicleStateStore();
  store.applyB1Frames([{ id: 0x1064a040, data: [46, 40], age: 0 },
                       { id: 0x10722040, data: [12, 9, 60, 44], age: 0 },
                       { id: 0x10380099, data: [1], age: 0 }], 300_000);
  const html = buildVehicleStateHtml(store, 300_000, "live");
  for (const expected of ["운전석 창문 (B1)", "열림 6/6", "열선 3단계", "통풍 2단계", "뒤 열선 (B1)"]) {
    assert.match(html, new RegExp(expected.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")), expected);
  }
});
