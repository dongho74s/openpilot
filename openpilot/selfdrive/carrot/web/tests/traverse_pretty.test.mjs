import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import * as M from "../src/features/drive/contents/traverse_live/pretty_model.js";
import { prettyInput } from "../src/features/drive/contents/traverse_live/pretty_view.js";
import { LiveState } from "../src/features/drive/contents/traverse_live/state.js";
import { BsmCars } from "../src/features/drive/contents/traverse_live/bsm_cars.js";
import { NAVI_SERVICES, RAW_SERVICES, TraverseLiveLink } from "../src/features/drive/contents/traverse_live/link.js";
import "../js/realtime/raw_capnp.js";
import {
  TRAVERSE_PRETTY_BUNDLE_ID,
  TRAVERSE_PRETTY_START_BUTTON_ID,
  requestTraverseLiveInPlaceOfVision,
  resolveTraversePrettyBundleUrl,
} from "../src/features/drive/contents/traverse_live/content.js";

const near = (a, b, eps = 1e-6) => Math.abs(a - b) <= eps;

test("the HUD's own scene is the viewport fit for its 880 x 480 panel", () => {
  const vp = M.sceneViewport(520, 0, 880, 480);
  assert.ok(near(vp.focal, 520) && near(vp.camH, 3.9, 0.01) && near(vp.horizon, 74, 0.6) && near(vp.cx, 960));
  // the road ends at the bottom edge and the projection matches the HUD's numbers
  assert.ok(near(M.project(vp, 0, M.ROAD_NEAR_M)[1], 485, 0.6));
  assert.ok(near(M.forwardAtY(vp, M.project(vp, 1, 37)[1]), 37, 1e-6));
  // a tall narrow viewport raises the camera so the road still reaches the top; a short wide one keeps the HUD camera
  assert.ok(M.sceneViewport(0, 0, 400, 600).camH > 6);
  assert.ok(near(M.sceneViewport(0, 0, 1400, 200).camH, 3.9, 0.15));
  // a short wide viewport keeps the HUD proportions instead of zooming the road in
  assert.ok(near(M.sceneViewport(0, 0, 600, 252).focal, 520 * 252 / 480));
});

test("one reading order on every shape: this car and the road on the left (or top left), the way on the right", () => {
  const kind = (w, h) => M.prettyLayout(w, h).kind;
  assert.equal(kind(1920, 480), "wide");                 // the external HUD keeps its own design
  for (const [w, h] of [[2340, 1080], [1920, 1280], [1280, 720]]) assert.equal(kind(w, h), "row", `${w}x${h}`);
  assert.equal(kind(1024, 768), "tablet");              // 4:3 has too little width for three columns
  assert.equal(kind(800, 800), "tablet");
  assert.equal(kind(375, 363), "tablet");               // the drive slot on a phone
  assert.equal(kind(390, 844), "portrait");
  const wide = M.prettyLayout(1920, 480);
  assert.deepEqual([wide.W, wide.H, wide.scene.x, wide.scene.w, wide.speed.variant, wide.card.variant], [1920, 480, 520, 880, "hud", "hud"]);
  const inside = (L, r) => r.x >= -1 && r.y >= -1 && r.x + r.w <= L.W + 1 && r.y + (r.h || 0) <= L.H + 1;
  for (const [w, h] of [[2340, 1080], [1920, 1280], [1280, 720], [1024, 768], [900, 600], [800, 800],
    [375, 363], [390, 844], [360, 800], [700, 300], [1080, 2340]]) {
    for (const map of [false, true]) {
      const L = M.prettyLayout(w, h, { map });
      assert.ok(inside(L, L.a) && inside(L, L.c) && inside(L, L.music), `${w}x${h} ${L.kind} zones inside`);
      assert.ok(L.a.x + L.a.w <= L.c.x, `${w}x${h}: this car left of the way`);
      if (L.kind === "row") assert.ok(L.scene.x + L.scene.w <= L.c.x && L.scene.y >= L.a.y + L.a.h - 70 && L.scene.horizon >= L.a.y + L.a.h - 20, `${w}x${h}: road under the strip, left of the way`);
      else assert.ok(L.scene.y >= L.a.y + L.a.h - 10, `${w}x${h}: road below`);
      if (L.kind === "portrait") assert.equal(Boolean(L.mapRect), map);
      const area = (L.scene.w * L.scene.h) / (L.W * L.H);
      assert.ok(area >= 0.3, `${w}x${h} ${L.kind} road area ${area.toFixed(2)}`);
      assert.ok(near(L.W / L.H, w / h, 1e-9));
    }
  }
});

test("dashes stay on the road: after driving one dash period they are back where they were", () => {
  const vp = M.sceneViewport(520, 0, 880, 480);
  const line = [[0, -1.8], [100, -1.8]];
  const at = (travel) => M.laneSegments(vp, line, "dashed", travel).map((s) => s.samples[0].f.toFixed(3)).join(",");
  assert.equal(at(0), at(M.LANE_DASH_PERIOD_M));
  assert.notEqual(at(0), at(3));
  assert.equal(M.laneSegments(vp, line, "solid").length, 1);
});

test("the lead glides between the radar and camera estimates instead of blinking", () => {
  const s = new M.PrettySmoother();
  const base = { speedKph: 72, engaged: true, lanes: [], accel: 0 };
  s.update({ ...base, cars: [{ key: "L1", forward: 40, lateral: 0, speed: 18, lead: true }] }, 0);
  let v = s.update({ ...base, cars: [{ key: "L1", forward: 40, lateral: 0, speed: 18, lead: true }] }, 0.05);
  assert.equal(v.cars.length, 1);
  v = s.update({ ...base, cars: [{ key: "L1", forward: 70, lateral: 0.5, speed: 18, lead: true }] }, 0.1);
  assert.equal(v.cars.length, 1, "no second copy left fading");
  assert.ok(v.lead.forward > 40 && v.lead.forward < 70, `eased, not snapped: ${v.lead.forward}`);
  // another car whose sensor id jumps 30 m is a different car: the old one fades where it was
  s.update({ ...base, cars: [{ key: "v3", forward: 20, lateral: 3.5, speed: 20 }] }, 0.15);
  v = s.update({ ...base, cars: [{ key: "v3", forward: 50, lateral: 3.5, speed: 20 }] }, 0.2);
  assert.ok([...s.cars.keys()].some((k) => k.startsWith("old")));
  // gone cars coast on and fade out within the fade time
  for (let t = 0.25; t < 1.2; t += 0.05) v = s.update({ ...base, cars: [] }, t);
  assert.equal(v.cars.length, 0);
});

test("lane lines ease toward the model and a lane change starts the line afresh", () => {
  const s = new M.PrettySmoother();
  const line = (y) => [[0, y], [100, y]];
  const input = (yl, yr) => ({ speedKph: 0, engaged: false, accel: 0, cars: [], lanes: [{ points: line(yl), style: "dashed" }, { points: line(yr), style: "solid" }] });
  s.update(input(-1.8, 1.8), 0);
  let v = s.update(input(-1.6, 1.8), 0.05);
  const left = v.lanes.find((l) => l.style === "dashed").points[5][1];
  assert.ok(left < -1.6 && left > -1.8, `eased: ${left}`);
  v = s.update(input(-3.5, 0.2), 0.1);   // a different line now sits nearest on the left
  assert.ok(near(v.lanes.find((l) => l.style === "dashed").points[5][1], -3.5));
});

test("live state becomes the HUD's input: lead from radarState, cars from the GM camera, route from carrotMan", () => {
  const st = new LiveState();
  const t = 100;
  st.onCarState({ vEgo: 20, aEgo: -0.5, gearShifter: "drive", vEgoCluster: 20.2, pcmCruiseGap: 3, cruiseState: { enabled: true } }, t);
  st.onCarControl({ latActive: true, longActive: true });
  st.onSelfdrive({ enabled: true, alertText1: "핸들을 잡으세요", alertText2: "", alertStatus: 1, alertSize: 1 });
  st.onRadar({ leadOne: { status: true, dRel: 32, vRel: -2, vLead: 18, yRel: 0.6, radar: true } });
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.2, 0.9, 0.9, 0.6],
    roadEdges: [flat(-7), flat(7)], position: flat(0) }, t);
  st.onCarrotMan({ activeCarrot: 3, xDistToTurn: 420, xTurnInfo: 1, szTBTMainText: "판교IC", nGoPosDist: 12300, nGoPosTime: 900, nRoadLimitSpeed: 80 }, t);
  const input = prettyInput(st, t + 0.05, [0, 2, 1, 0], 0);
  assert.ok(near(input.speedKph, 20.2 * 3.6));
  assert.equal(input.engaged, true);
  const lead = input.cars.find((c) => c.lead);
  assert.deepEqual([lead.forward, lead.lateral, lead.speed], [32, -0.6, 18]);   // yRel is left-positive
  assert.deepEqual(input.lanes.map((l) => l.style), ["dashed", "solid", "dashed"]);   // the 0.2 line is left out
  assert.equal(input.alert.text1, "핸들을 잡으세요");
  assert.deepEqual([input.guidance.turnDistance, input.guidance.mainText, input.limitKph], [420, "판교IC", 80]);
  // no route without active navigation, and nothing from a stale carrotMan
  st.onCarrotMan({ activeCarrot: 1, xDistToTurn: 420 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).guidance, null);
  st.onCarrotMan({ activeCarrot: 0, externalNavigationActive: true, xDistToTurn: 300, xTurnInfo: 2 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).guidance.turnDistance, 300);
  assert.equal(prettyInput(st, t + 5, [], 0).guidance, null);
});

test("the ego car's lamps follow the live car state: blinkers blink ~1 Hz, brake is steady, hazard is both", () => {
  const st = new LiveState();
  const t = 100;
  const car = (over = {}) => ({ vEgo: 10, aEgo: 0, gearShifter: "drive", leftBlinker: false, rightBlinker: false,
    brakePressed: false, hazardLights: false, ...over });
  // left blinker on, brake pressed: left lit in the blink-on half, brake steady in both halves
  st.onCarState(car({ leftBlinker: true, brakePressed: true }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 100).egoLamps, { left: true, right: false, brake: true });
  assert.deepEqual(prettyInput(st, t + 0.05, [], 600).egoLamps, { left: false, right: false, brake: true });
  // right blinker only
  st.onCarState(car({ rightBlinker: true }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 100).egoLamps, { left: false, right: true, brake: false });
  // hazard (carState.hazardLights) lights both sides together; both blinkers on is the same fallback
  st.onCarState(car({ hazardLights: true }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 100).egoLamps, { left: true, right: true, brake: false });
  st.onCarState(car({ leftBlinker: true, rightBlinker: true }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 100).egoLamps, { left: true, right: true, brake: false });
  // nothing on
  st.onCarState(car(), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 100).egoLamps, { left: false, right: false, brake: false });
  // the smoother passes the lamps through to the view unmodified
  const s = new M.PrettySmoother();
  st.onCarState(car({ leftBlinker: true, brakePressed: true }), t);
  const v = s.update(prettyInput(st, t + 0.05, [], 100), t + 0.05);
  assert.deepEqual(v.egoLamps, { left: true, right: false, brake: true });
});

test("Carrot Navi turn types map to the comma's turn codes exactly as carrot_serv does", () => {
  const source = readFileSync(new URL("../../carrot_serv.py", import.meta.url), "utf8");
  const body = source.slice(source.indexOf("def _update_tbt"), source.indexOf("if self.nTBTTurnType in turn_type_mapping"));
  const python = Object.fromEntries([...body.matchAll(/(\d+):\s*\("[^"]*",\s*"[^"]*",\s*(\d+)\)/g)].map((m) => [m[1], Number(m[2])]));
  assert.ok(Object.keys(python).length >= 40);
  assert.deepEqual({ ...M.TMAP_TURN_INFO }, python);
  assert.deepEqual([M.tmapTurnInfo(12), M.tmapTurnInfo(13), M.tmapTurnInfo(14), M.tmapTurnInfo(201), M.tmapTurnInfo(999)], [1, 2, 7, 8, -1]);
});

test("route from Carrot Navi first (apps without Navdy, TMAP Bridge), carrotMan only when it has nothing", () => {
  const st = new LiveState();
  const t = 100;
  const navi = (over = {}) => ({
    connected: true, navigationStatus: { guidanceActive: true, routePresent: true },
    guidanceCurrent: { present: true, distanceM: 640, turnType: 13, mainText: "", roadName: "강남대로" },
    route: { present: true, remainingDistanceM: 8800, remainingTimeSec: 720 },
    speed: { roadLimitValid: true, roadLimitKph: 60 }, ...over,
  });
  st.onCarrotMan({ activeCarrot: 3, xDistToTurn: 420, xTurnInfo: 1, szTBTMainText: "판교IC", nGoPosDist: 12300, nGoPosTime: 900, nRoadLimitSpeed: 80 }, t);
  st.onCarrotNavi(navi(), t);
  let input = prettyInput(st, t + 0.05, [], 0);
  assert.deepEqual(input.guidance, { turnDistance: 640, turnInfo: 2, mainText: "강남대로", goalDistance: 8800, goalTime: 720, source: "carrotnavi" });
  assert.equal(input.limitKph, 60);
  // Carrot Navi without a route, without the current maneuver, or disconnected: carrotMan's route and limit
  for (const over of [{ navigationStatus: { guidanceActive: false, routePresent: false } },
    { guidanceCurrent: { present: false, distanceM: 640, turnType: 13 } }, { connected: false }]) {
    st.onCarrotNavi(navi(over), t);
    input = prettyInput(st, t + 0.05, [], 0);
    assert.equal(input.guidance.mainText, "판교IC", JSON.stringify(over));
  }
  st.onCarrotNavi(navi({ connected: false }), t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).limitKph, 80);
  // a stale Carrot Navi is gone; the main text wins over the road name when there is one
  st.onCarrotNavi(navi({ guidanceCurrent: { present: true, distanceM: 90, turnType: 12, mainText: "역삼역", roadName: "테헤란로" } }), t - 5);
  assert.equal(prettyInput(st, t + 0.05, [], 0).guidance.mainText, "판교IC");
  st.onCarrotNavi(navi({ guidanceCurrent: { present: true, distanceM: 90, turnType: 12, mainText: "역삼역", roadName: "테헤란로" } }), t);
  assert.deepEqual([prettyInput(st, t + 0.05, [], 0).guidance.mainText, prettyInput(st, t + 0.05, [], 0).guidance.turnInfo], ["역삼역", 1]);
  // Carrot Navi alone (no carrotMan at all) is enough
  const alone = new LiveState();
  alone.onCarrotNavi(navi(), t);
  assert.equal(prettyInput(alone, t + 0.05, [], 0).guidance.turnDistance, 640);
});

test("the top-right NAVI badge: vehicle nav purple only, external nav none", () => {
  // the red external-navigation NAVI badge was removed (owner request 2026-12-12)
  assert.equal(M.naviStatusLabel(true, false), null);
  assert.deepEqual(M.naviStatusLabel(false, true), { label: 'vNAVI', mode: 3 });
  assert.equal(M.naviStatusLabel(true, true), null);
  assert.equal(M.naviStatusLabel(false, false), null);
  assert.equal(M.naviStatusColor(4), null);
  assert.deepEqual(M.naviStatusColor(3), [199, 125, 255, 1]); // cluster VEHICLE_NAVI (vision token #c77dff)
  assert.equal(M.naviStatusColor(0), null);

  const st = new LiveState();
  const t = 100;
  const navi = (over = {}) => ({
    connected: true, navigationStatus: { guidanceActive: true, routePresent: true },
    guidanceCurrent: { present: true, distanceM: 640, turnType: 13, mainText: "", roadName: "강남대로" },
    route: { present: true, remainingDistanceM: 8800, remainingTimeSec: 720 },
    speed: { roadLimitValid: true, roadLimitKph: 60 }, ...over,
  });
  // a merely connected Carrot Navi is not external nav: the phone can be linked while its nav app is
  // closed, so the badge needs live navigation data, not the link (user report 2026-12-11)
  st.onCarrotNavi(navi({ navigationStatus: { guidanceActive: false, routePresent: false }, guidanceCurrent: { present: false } }), t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).naviStatus, null);
  // carrotMan's active navigation is external nav too (Navdy, or network input): no badge
  st.onCarrotNavi(navi({ connected: false }), t);
  st.onCarrotMan({ activeCarrot: 1, externalNavigationActive: true }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).naviStatus, null);
  st.onCarrotMan({ activeCarrot: 3 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).naviStatus, null);
  // vehicle nav alone is the purple vNAVI
  st.onCarrotMan({ activeCarrot: 0, vehicleNaviAvailable: true }, t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).naviStatus, { label: 'vNAVI', mode: 3 });
  // external active suppresses the badge even when vehicle nav is available
  st.onCarrotMan({ activeCarrot: 0, externalNavigationActive: true, vehicleNaviAvailable: true }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).naviStatus, null);
  // nothing connected, and nothing from a stale carrotMan
  st.onCarrotMan({ activeCarrot: 0 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).naviStatus, null);
  st.onCarrotMan({ activeCarrot: 0, externalNavigationActive: true, vehicleNaviAvailable: true }, t);
  assert.equal(prettyInput(st, t + 5, [], 0).naviStatus, null);
});

test("the status line draws the vNAVI badge purple, left of the clock", async () => {
  const { PrettyRenderer } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const calls = [];
  const r = Object.create(PrettyRenderer.prototype);
  r.p = {
    text(v, x, y, size, color, weight, anchor) { calls.push({ v: String(v), x, size, color, weight, anchor }); return 40; },
    measure() { return 40; },
  };
  r.icon = () => false; r.thermoIcon = () => {};
  const pal = { fg: [255, 255, 255], fg2: [180, 180, 180] };
  const data = { outsideC: 21.5, fuelPct: 60, clock: '2:05', naviStatus: { label: 'vNAVI', mode: 3 } };
  r.statusLine(r.statusItems(data), data.clock, 1900, 30, pal);
  const navi = calls.find((c) => c.v === 'vNAVI');
  assert.ok(navi, 'vNAVI is drawn');
  assert.deepEqual(navi.color, [199, 125, 255, 1]);   // cluster VEHICLE_NAVI
  assert.equal(navi.weight, 'semibold');
  assert.equal(navi.anchor, 'right');
  assert.equal(navi.size, 20);
  // closest to the clock: drawn first among the items, right after the clock
  assert.deepEqual(calls.map((c) => c.v), ['2:05', 'vNAVI', '연료 60%', '21.5°C']);
  // no nav: no badge, the other items still draw
  calls.length = 0;
  r.statusLine(r.statusItems({ outsideC: 21.5, clock: '2:05', naviStatus: null }), '2:05', 1900, 30, pal);
  assert.equal(calls.some((c) => c.v === 'NAVI' || c.v === 'vNAVI'), false);
  assert.deepEqual(calls.map((c) => c.v), ['2:05', '21.5°C']);
});

test("the live link decodes a real carrotNavi event and hands it to the pretty mode", () => {
  const fixture = readFileSync(new URL("./raw_capnp_carrot_navi.test.mjs", import.meta.url), "utf8").match(/"([A-Za-z0-9+/=]{200,})"/)[1];
  const payload = Uint8Array.from(Buffer.from(fixture, "base64"));
  const name = new TextEncoder().encode("carrotNavi");
  const frame = new Uint8Array(1 + name.length + payload.length);
  frame[0] = name.length; frame.set(name, 1); frame.set(payload, 1 + name.length);
  const got = [];
  const link = new TraverseLiveLink({ raw: (svc, d, t) => got.push([svc, d, t]) }, { decoder: () => globalThis.CarrotRawCapnp });
  link.onRaw(frame, 7);
  assert.equal(got.length, 1);
  assert.equal(got[0][0], "carrotNavi");
  const st = new LiveState();
  st.onCarrotNavi(got[0][1], 7);
  const g = prettyInput(st, 7.1, [], 0).guidance;
  assert.deepEqual([g.turnDistance, g.turnInfo, g.mainText, g.source], [197, 2, "turn-right", "carrotnavi"]);
});

test("trip report: distance, auto share and hard brakes counted once", () => {
  const trip = new M.TripTracker();
  for (let i = 0; i <= 100; i++) trip.update(i * 0.1, 20, i === 50 || i === 51 ? -3.5 : 0, i <= 50);
  const s = trip.snapshot();
  assert.ok(near(s.distance, 200, 1e-6) && near(s.duration, 10, 1e-9));
  assert.ok(near(s.autoRatio, 50, 1e-6));
  assert.equal(s.hardBrake, 1);
  assert.deepEqual(M.tripHeadline(s).map((c) => c[1]), ["0.2", "0", "72"]);
});

test("text helpers match the HUD", () => {
  assert.deepEqual(M.formatTurnDistance(1013), ["1.0", "km"]);
  assert.deepEqual(M.formatTurnDistance(345), ["350", "m"]);
  assert.equal(M.displaySpeed(60.5 / 1), 61);
  assert.deepEqual(M.statusChip(true, true), ["자동 조향 · 차간 유지", true]);
  assert.deepEqual(M.statusChip(false, false), ["수동 운전", false]);
  assert.equal(M.clock12(new Date(2026, 10, 30, 14, 5)), "2:05");
  assert.deepEqual(M.remainingMinutes(5400), ["1시간 30", "분"]);
  assert.equal(M.crc32("123456789"), 0xCBF43926);
});

test("the vehicle atlas covers every elevation and yaw the HUD draws", () => {
  const meta = JSON.parse(readFileSync(new URL("../assets/pretty/sprites.json", import.meta.url), "utf8"));
  const index = M.indexSprites(meta);
  assert.deepEqual(index.elevs, [5, 11, 18, 27]);
  assert.equal(index.yaws.length, 13);
  for (const f of meta.frames) assert.ok(f.x + f.w <= meta.width && f.y + f.h <= meta.height);
  const vp = M.sceneViewport(520, 0, 880, 480);
  const blend = M.spriteBlend(index, vp, -1.2, M.carDepth(25, -1.2));
  assert.ok(near(blend.reduce((a, [, w]) => a + w, 0), 1));
});

test("pretty mode starts from the vision start screen like the 3D view, with its own bundle and button", () => {
  assert.ok(RAW_SERVICES.includes("carrotMan") && NAVI_SERVICES.includes("carrotNavi") && NAVI_SERVICES.includes("longitudinalPlan") && NAVI_SERVICES.includes("peripheralState") && !RAW_SERVICES.includes("carrotNavi"));
  // only a view that draws the route asks for carrotNavi (it carries the whole polyline); the 3D view does not
  const pretty = new TraverseLiveLink({}, { navi: true }), plain = new TraverseLiveLink({});
  assert.deepEqual([pretty.path("viz"), plain.path("viz")], ["/ws/viz?navi=1&cars=1", "/ws/viz"]);
  assert.ok(pretty.path("raw").endsWith(",carrotMan,carrotNavi,longitudinalPlan,peripheralState,navInstructionCarrot") && plain.path("raw").endsWith(",carrotMan"));
  assert.equal(resolveTraversePrettyBundleUrl({}), "/js/generated/traverse-pretty.js");
  assert.equal(resolveTraversePrettyBundleUrl({ CarrotAssetUrl: { resolve: (id) => `/x/${id}` } }), `/x/${TRAVERSE_PRETTY_BUNDLE_ID}`);
  const calls = [];
  const target = { DriveWorkspaceRuntime: { replaceContent: (from, to) => { calls.push([from, to]); return true; }, slotForContent: () => null } };
  assert.equal(requestTraverseLiveInPlaceOfVision(target, "pretty"), true);
  assert.deepEqual(calls, [["vision", "traverse_live"]]);
  const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  assert.ok(html.indexOf(`id="${TRAVERSE_PRETTY_START_BUTTON_ID}"`) > html.indexOf('id="btnStartTraverseLive"'));
  for (const [lang, label] of [["ko", "이쁘니 모드"], ["en", "Pretty mode"], ["zh", "精致模式"]]) {
    const source = readFileSync(new URL(`../js/translations/${lang}.js`, import.meta.url), "utf8");
    assert.ok(source.includes(`start_traverse_pretty: "${label}"`), lang);
  }
});

test("without a radar lead the model's own lead is drawn, with hysteresis and a short hold", async () => {
  const { pickLead } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const st = new LiveState();
  st.onCarState({ vEgo: 10 }, 0);
  const model = (prob, x = 21.5, y = 0.3) => st.onModel({ laneLines: [0, 1, 2, 3].map(() => ({ x: [0, 50], y: [0, 0] })), laneLineProbs: [0, 0, 0, 0],
    roadEdges: [], position: { x: [0, 50], y: [0, 0] }, leadsV3: [{ prob, x: [x], y: [y], v: [8] }] }, 0);
  const memo = {};
  // radarState has a lead: it wins (yRel left-positive -> lateral right-positive)
  st.onRadar({ leadOne: { status: true, dRel: 30, vRel: -1, vLead: 9, yRel: 0.5, radar: true } });
  model(0.9);
  assert.deepEqual(pickLead(st, 1, memo), { forward: 30, lateral: -0.5, speed: 9, radar: true });
  // radarless car below radarState's 0.5: the model lead (x from the camera, y right-positive)
  st.onRadar({ leadOne: { status: false } });
  model(0.4);
  const lead = pickLead(st, 2, memo);
  assert.ok(near(lead.forward, 21.5 - 1.52) && near(lead.lateral, 0.3) && lead.speed === 8 && lead.radar === false);
  model(0.3);                                   // between off (0.25) and on (0.35): stays on
  assert.ok(pickLead(st, 2.1, memo));
  model(0.2);                                   // off, but held for 0.8 s where it was heading
  const held = pickLead(st, 2.5, memo);
  assert.ok(held && near(held.forward, 21.5 - 1.52 + (8 - 10) * 0.4, 1e-6));
  assert.equal(pickLead(st, 3.0, memo), null);
  model(0.3);                                   // below the 0.35 needed to switch on again
  assert.equal(pickLead(st, 3.1, memo), null);
});

test("music comes from the phone's media answer, judged by the comma's clock, the picture fetched once per track", async () => {
  const { musicView, createMusicFeed } = await import("../src/features/drive/contents/traverse_live/pretty_feeds.js");
  const now = 1_700_000_000_000;
  const media = { title: "밤양갱", artist: "비비", isPlaying: true, durationMs: 146000, positionMs: 30000, receivedAtMs: now - 4000, artHash: "a1" };
  const v = musicView(media, now);
  assert.deepEqual([v.title, v.artist, v.playing, v.age], ["밤양갱", "비비", true, 4000]);
  assert.equal(musicView({ ...media, receivedAtMs: now - 40000 }, now), null, "the bridge stopped sending");
  assert.ok(musicView({ ...media, isPlaying: false, receivedAtMs: now - 40000 }, now), "paused stays a while");
  assert.equal(musicView({ ...media, title: " " }, now), null);

  const calls = [];
  const target = {
    performance: { now: () => 0 }, setTimeout: () => 1, clearTimeout: () => {},
    document: { defaultView: { Image: class { decode() { return Promise.resolve(); } } } },
    fetch: async (url) => {
      calls.push(url);
      const body = url.includes("art=0") ? { media } : { media: { ...media, artBase64: "AAAA", artMime: "image/jpeg" } };
      return { ok: true, headers: { get: () => new Date(now).toUTCString() }, json: async () => body };
    },
  };
  const feed = createMusicFeed(target);
  feed.start();
  await new Promise((r) => setTimeout(r, 10));
  assert.deepEqual(calls, ["/phone/media?art=0", "/phone/media"]);
  const cur = feed.current();
  assert.equal(cur.title, "밤양갱");
  assert.ok(cur.progress > 0.2 && cur.progress < 0.25);
  assert.ok(cur.art, "album art decoded");
  feed.stop();
});

test("the map is cropped around our position marker, found in the picture; without one it stays central", () => {
  // a 240 x 135 copy of a Naver frame: light map, light-blue water, a small blue POI dot, our marker low right
  const w = 240, h = 135, px = new Uint8ClampedArray(w * h * 4);
  const paint = (fn) => { for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { const c = fn(x, y); if (c) px.set([...c, 255], (y * w + x) * 4); } };
  paint(() => [238, 238, 236]);
  paint((x, y) => (y > 40 && y < 50 ? [170, 205, 245] : null));                       // water: blue but pale
  paint((x, y) => (x > 10 && x < 70 && y > 70 && y < 95 ? [10, 96, 200] : null));     // a wide blue card: not a marker
  paint((x, y) => (Math.hypot(x - 60, y - 30) <= 2 ? [40, 125, 240] : null));         // a POI icon: blue but tiny
  const mx = 161, my = 117;
  paint((x, y) => { const d = Math.hypot(x - mx, y - my); return d <= 5.5 ? (d <= 2.2 ? [255, 255, 255] : [45, 130, 244]) : null; });
  const found = M.findPositionMarker(px, w, h);
  assert.ok(found && near(found.x, (mx + 0.5) / w, 0.02) && near(found.y, (my + 0.5) / h, 0.02), JSON.stringify(found));

  paint((x, y) => (Math.hypot(x - mx, y - my) <= 6 ? [238, 238, 236] : null));
  assert.equal(M.findPositionMarker(px, w, h), null, "no marker (TMAP's arrow, a dark frame): nothing found");

  // a tall card shows the frame's full height and a slice of its width centred on the marker
  const c = M.mapCrop(960, 540, 270, 380, { x: 0.673, y: 0.867 });
  assert.ok(near(c.sh, 540) && near(c.sx + c.sw / 2, 0.673 * 960, 1e-6), JSON.stringify(c));
  // a wide band shows the frame's whole width at its own scale (no zoom), cut low enough to keep the marker
  const b = M.mapCrop(960, 540, 552, 186, { x: 0.673, y: 0.867 });
  assert.ok(near(b.sx, 0) && near(b.sw, 960) && near(b.sy + b.sh, 540) && near(b.sw / b.sh, 552 / 186, 1e-6), JSON.stringify(b));
  // the card from the 2026-11-30 report (about 820x491 under the turn): nothing past covering, so the map is
  // drawn at 0.91x of the phone's frame instead of the 1.3x the centring zoom gave
  const r = M.mapCrop(960, 540, 820, 491, { x: 0.673, y: 0.867 });
  assert.ok(near(r.sh, 540) && near(820 / r.sw, 491 / 540, 1e-6) && r.sx >= 0 && r.sx + r.sw <= 960, JSON.stringify(r));
  // a caller can still ask for the centring zoom: it stops at maxZoom and the crop stays inside the frame
  const z = M.mapCrop(960, 540, 552, 186, { x: 0.673, y: 0.867 }, 1.6);
  assert.ok(near(z.sx + z.sw / 2, 0.673 * 960, 1e-6) && z.sw < 960 && z.sw > 960 / 1.6 - 1e-6, JSON.stringify(z));
  const e = M.mapCrop(960, 540, 552, 186, { x: 0.97, y: 0.5 }, 1.6);
  assert.ok(near(e.sw, 960 / 1.6, 1e-6) && near(e.sx + e.sw, 960, 1e-6));
  // the default stays inside the frame
  const d = M.mapCrop(960, 540, 300, 300);
  assert.ok(d.sx >= 0 && d.sx + d.sw <= 960 && d.sy >= 0 && d.sy + d.sh <= 540);
});

test("every drawing method the renderer calls exists (a missing one blanks the rest of the frame)", () => {
  const src = readFileSync(new URL("../src/features/drive/contents/traverse_live/pretty_view.js", import.meta.url), "utf8");
  const called = new Set([...src.matchAll(/\bthis\.([A-Za-z_]\w*)\(/g)].map((m) => m[1]));
  const defined = new Set([...src.matchAll(/^ {2}(?:async\s+)?([A-Za-z_]\w*)\s*\([^)]*\)\s*\{/gm)].map((m) => m[1]));
  assert.deepEqual([...called].filter((name) => !defined.has(name)), []);
});

test("the vehicle card shows the battery from the panda's 12 V reading when vehicleCare is empty", () => {
  const S = M.VEHICLE_SLOT;
  // the Trailblazer: vehicleCare is never filled (card.py gives a decoder only to the Traverse and the Malibu),
  // so without the panda voltage the battery is "--" while the outside temperature (CAN 0x3FC) still shows
  const empty = { care: {}, oat: null, fuelGauge: 0, rpm: 0 };
  assert.equal(M.vehicleInfo(empty, null), null);
  assert.deepEqual(M.vehicleInfo(empty, null, 13.1),
    { outside: null, fuel: null, oil: null, battery: 13.1, coolant: null, intake: null, generator: null, rpm: null });
  // the photo's slots (battery, fuel, outside, rpm): the battery now reads, fuel and rpm stay "--" — the car
  // reports neither (no fuel signal on the high-speed bus, and the GM carstate never maps 0xC9 EngineRPM)
  const cells = M.vehicleCardCells(M.vehicleInfo(empty, 14, 13.1), null, [S.BATTERY, S.FUEL, S.OUTSIDE, S.RPM]);
  assert.deepEqual(cells.cells.map((c) => [c.label, c.value, c.unit]),
    [["배터리", "13.1", "V"], ["연료", "--", "%"], ["바깥", "14", "°C"], ["엔진 회전", "--", "rpm"]]);
  // a vehicleCare battery still wins over the panda reading, as does the Malibu's system voltage
  assert.equal(M.vehicleInfo({ care: { batteryValid: true, batteryVoltage: 12.64 }, oat: null, fuelGauge: 0, rpm: 0 }, null, 13.1).battery, 12.64);
  assert.equal(M.vehicleInfo({ care: { systemVoltageValid: true, systemVoltage: 14.1 }, oat: null, fuelGauge: 0, rpm: 0 }, null, 13.1).battery, 14.1);
  // the live state converts the panda's millivolts; a missing reading is null, not zero
  const st = new LiveState(), t = 100;
  st.onPeripheralState({ voltage: 13112 }, t);
  assert.ok(Math.abs(st.ps.voltageV - 13.112) < 1e-9);
  st.onPeripheralState({ voltage: 0 }, t);
  assert.equal(st.ps.voltageV, null);
});

test("the vehicle card follows the external HUD's slots: Auto, Empty, a picked reading or this drive", () => {
  const S = M.VEHICLE_SLOT;
  // the Traverse: fuel, oil life and battery from vehicleCare; the outside temperature from carState
  const traverse = M.vehicleInfo({ care: { fuelLevelValid: true, fuelLevel: 0.624, engineValid: true, oilLifePercent: 81,
    batteryValid: true, batteryVoltage: 12.64 }, oat: { valid: true, celsius: 3.4 }, fuelGauge: 0, rpm: 0 });
  assert.deepEqual(traverse, { outside: 3.4, fuel: 62.4, oil: 81, battery: 12.64, coolant: null, intake: null, generator: null, rpm: null });
  const auto = M.vehicleCardCells(traverse, null, [0, 0, 0, 0]);
  assert.equal(auto.title, "차량");
  assert.deepEqual(auto.cells.map((c) => [c.label, c.value, c.unit]), [["배터리", "12.6", "V"], ["연료", "62", "%"], ["오일 수명", "81", "%"]]);
  assert.ok(Math.abs(auto.cells[0].gauge - (12.64 - 11.5) / 3.3) < 1e-9);
  // with its coolant, intake air and generator load the Traverse fills the card like the Malibu (fuel stays top right)
  const full = M.vehicleInfo({ care: { fuelLevelValid: true, fuelLevel: 0.624, engineValid: true, oilLifePercent: 81, batteryValid: true,
    batteryVoltage: 12.64, engineTempValid: true, coolantTempC: 82, intakeAirTempC: 23, generatorLoadValid: true, generatorLoadPercent: 52 },
    oat: null, fuelGauge: 0, rpm: 0 });
  assert.deepEqual(M.vehicleCardCells(full, null, [0, 0, 0, 0]).cells.map((c) => c.label), ["배터리", "냉각수", "흡기", "발전기"]);
  // the Malibu: the body module's voltage stands in for the battery; coolant, intake, generator load
  const malibu = M.vehicleInfo({ care: { systemVoltageValid: true, systemVoltage: 14.1, engineTempValid: true, coolantTempC: 88,
    intakeAirTempC: 21, generatorLoadValid: true, generatorLoadPercent: 37 }, oat: null, fuelGauge: NaN, rpm: 1650 });
  assert.deepEqual(M.vehicleCardCells(malibu, null, [0, 0, 0, 0]).cells.map((c) => c.label), ["배터리", "냉각수", "흡기", "발전기"]);
  // a car that reports nothing: this drive's extremes
  const trip = { maxKph: 98.4, hardAccel: 2, hardBrake: 1 };
  assert.equal(M.vehicleInfo({ care: null, oat: null, fuelGauge: NaN, rpm: NaN }), null);
  assert.deepEqual(M.vehicleCardCells(null, trip, [0, 0, 0, 0]), { title: "이번 주행 기록", auto: true, cells: [
    { item: S.TOP_SPEED, label: "최고 속도", value: "98", unit: "km/h", gauge: null },
    { item: S.HARD_ACCEL, label: "급가속", value: "2", unit: "회", gauge: null },
    { item: S.HARD_BRAKE, label: "급제동", value: "1", unit: "회", gauge: null }] });
  // picked cell by cell: coolant (not reported -> "--"), Empty dropped, Auto takes the next unpicked reading, top speed
  const picked = M.vehicleCardCells(traverse, trip, [S.COOLANT, S.EMPTY, S.AUTO, S.TOP_SPEED]);
  assert.equal(picked.title, "차량");
  assert.deepEqual(picked.cells.map((c) => [c.label, c.value]), [["냉각수", "--"], ["배터리", "12.6"], ["최고 속도", "98"]]);
  // unreadable slot values count as Auto
  assert.deepEqual(M.normalizeVehicleSlots([3, "x", 99, -1]), [3, 0, 0, 0]);
  assert.equal(M.vehicleCardCells(traverse, trip, [S.TOP_SPEED, S.HARD_BRAKE, S.EMPTY, S.EMPTY]).title, "이번 주행 기록");
});


test("a map status answer that arrives after the view closed opens no stream", async () => {
  const { createMapFeed } = await import("../src/features/drive/contents/traverse_live/pretty_feeds.js");
  const videos = [], sockets = [], answers = [];
  const host = { appendChild(v) { videos.push(v); } };
  class Socket { static OPEN = 1; constructor(url) { this.url = url; this.closed = false; sockets.push(this); } addEventListener() {} close() { this.closed = true; } }
  const target = {
    document: { getElementById() { return null; }, body: host,
      createElement() { return { style: {}, setAttribute() {}, addEventListener() {}, removeAttribute() {}, pause() {}, load() {}, remove() { this.removed = true; } }; } },
    MediaSource: class { static isTypeSupported() { return true; } },
    WebSocket: Socket, URL, location: { href: "http://comma.local/", protocol: "http:" },
    fetch() { return new Promise((resolve) => answers.push(resolve)); },
    setTimeout() { return 1; }, clearTimeout() {},
  };
  globalThis.CarrotAssetUrl = globalThis.CarrotAssetUrl || { resolve: () => "/worker.js" };
  const allowed = { ok: true, json: async () => ({ streamAllowed: true }) };
  const settle = () => new Promise((resolve) => setImmediate(resolve));
  const feed = createMapFeed(target, { host });
  feed.start(); feed.stop();
  answers.shift()(allowed); await settle();
  assert.equal(videos.filter((v) => !v.removed).length, 0, "closed: no hidden video");
  assert.equal(sockets.filter((s) => !s.closed).length, 0, "closed: no socket taking the stream over");
  // closed and opened again while the first answer was out: only the new view's answer counts
  feed.start(); feed.stop(); feed.start();
  answers.shift()(allowed); await settle();
  assert.equal(videos.filter((v) => !v.removed).length, 0, "the stale answer does nothing");
  answers.shift()(allowed); await settle();
  assert.equal(videos.filter((v) => !v.removed).length, 1, "the live answer starts the stream");
  feed.stop();
});

test("cells the driver picks are drawn as picked, this drive's records included", async () => {
  const { PrettyRenderer } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const draw = (slots) => {
    const text = [];
    const r = Object.create(PrettyRenderer.prototype);
    r.p = { text(v) { text.push(String(v)); return 30; }, rounded() {}, rect() {}, measure() { return 30; }, ellipsize: (v) => v };
    r.bar = () => {}; r.icon = () => false; r.softCard = () => {};
    const trip = { distance: 12000, duration: 900, moving: 800, auto: 400, maxKph: 98, hardAccel: 2, hardBrake: 1 };
    r.wayPanel(M.prettyLayout(1920, 1280).c, {}, { trip, vehicleCard: M.vehicleCardCells(null, trip, slots), map: null, music: null }, M.palette(true), 1);
    return text.filter((v) => ["최고 속도", "급가속", "급제동"].includes(v));
  };
  assert.deepEqual(draw([10, 1, 1, 1]), ["최고 속도"], "only the top speed the driver picked");
  assert.deepEqual(draw([0, 0, 0, 0]), ["최고 속도", "급가속", "급제동"], "all Auto and nothing reported: this drive's extremes");
});

test("cars are drawn bumper level and upright, their long axis along their lane, turned on a bend", () => {
  const vp = M.sceneViewport(0, 0, 1000, 600, 0);
  const bend = (off) => M.LINE_GRID_M.map((x) => [x, off + 0.004 * x * x]);
  const slope = M.roadSlopeAt([bend(-1.8), bend(1.8)], 30);
  assert.ok(near(slope, 0.24, 0.01), String(slope));
  assert.equal(M.roadSlopeAt([], 10), 0);
  // straight ahead on a straight road: seen square from behind, nothing transformed
  assert.ok(near(M.spriteAngles(vp, 0, M.sceneDepth(20), 0)[1], 0));
  assert.deepEqual(M.spriteAffine(0, 18), [1, 0]);
  const check = (lateral, forward, heading) => {
    const depth = M.sceneDepth(forward), [elevDeg, yawDeg] = M.spriteAngles(vp, lateral, depth, heading);
    const [a, b] = M.spriteAffine(yawDeg, elevDeg), y = yawDeg * Math.PI / 180, e = elevDeg * Math.PI / 180;
    const t = ([x, v]) => [a * x, b * x + v];                       // the canvas transform on a sprite direction
    const lat = t([Math.cos(y), -Math.sin(y) * Math.sin(e)]), fwd = t([-Math.sin(y), -Math.cos(y) * Math.sin(e)]);
    const [x0, y0] = M.projectDepth(vp, lateral, depth);
    const [x1, y1] = M.projectDepth(vp, lateral + Math.sin(heading) * 0.5, depth + Math.cos(heading) * 0.5);
    assert.ok(near(lat[1], 0, 1e-9), `bumper level ${lat}`);
    assert.ok(near(fwd[1] / fwd[0], (y1 - y0) / (x1 - x0), 1e-6) || Math.abs(x1 - x0) < 1e-9, `along the lane ${fwd}`);
    return yawDeg;
  };
  // beside us: turned less than the angle we see the car from (which looked lifted / cutting in), the right way
  const right = check(3.6, 2, 0), left = check(-3.6, 2, 0);
  assert.ok(right > 0 && left < 0 && right < Math.atan2(3.6, M.sceneDepth(2)) * 180 / Math.PI, `${right} ${left}`);
  // a car ahead on a right bend faces along it: we see its right side
  const h = M.sceneHeading(slope);
  assert.ok(check(0.004 * 900, 30, h) < 0);
});

test("blind spot: the neighbouring lane glows on that side, fading in and out", () => {
  const vp = M.sceneViewport(0, 0, 1000, 600, 0);
  const lanes = [{ points: M.LINE_GRID_M.map((x) => [x, -1.7]) }, { points: M.LINE_GRID_M.map((x) => [x, 1.9]) },
    { points: M.LINE_GRID_M.map((x) => [x, 5.3]) }];
  const right = M.bsmZone(vp, lanes, 1), left = M.bsmZone(vp, lanes, -1);
  const at = (zone, f) => zone.reduce((a, b) => (Math.abs(b.f - f) < Math.abs(a.f - f) ? b : a));
  const r5 = at(right, 5), d5 = M.sceneDepth(r5.f);
  assert.ok(near(r5.l[0], M.projectDepth(vp, 1.9, d5)[0]) && near(r5.r[0], M.projectDepth(vp, 1.9 + M.BSM_LANE_WIDTH_M, d5)[0]));
  const l5 = at(left, 5);
  assert.ok(near(l5.r[0], M.projectDepth(vp, -1.7, d5)[0]) && l5.l[0] < l5.r[0]);
  assert.ok(near(at(M.bsmZone(vp, [], 1), 5).l[0], M.projectDepth(vp, M.BSM_DEFAULT_LINE_M, d5)[0]));   // no lines
  const s = new M.PrettySmoother();
  s.update({ speedKph: 50, bsm: [false, false] }, 0);
  assert.deepEqual(s.update({ speedKph: 50, bsm: [false, true] }, 0.1).bsm.map((v) => v > 0 && v < 1), [false, true]);
  assert.equal(s.update({ speedKph: 50, bsm: [false, true] }, 1.0).bsm[1], 1);
  assert.equal(s.update({ speedKph: 50, bsm: [false, false] }, 2.0).bsm[1], 0);
});

test("the speed turns red above the camera speed the navigation reports", () => {
  const pal = M.palette(true);
  const cn = { connected: true, speed: { sdiPresent: true, sdiDistanceM: 300, sdiSpeedLimitKph: 60 } };
  assert.equal(M.cameraLimitFromCarrotNavi(cn), 60);
  assert.equal(M.cameraLimitFromCarrotNavi({ ...cn, connected: false }), null);
  assert.equal(M.cameraLimitFromCarrotNavi({ connected: true, speed: { sdiPresent: true, sdiDistanceM: 0, sdiSpeedLimitKph: 60 } }), null);
  assert.equal(M.cameraLimitFromCarrotNavi({ connected: true, speed: { sectionActive: true, sectionSpeedLimitKph: 80 } }), 80);
  assert.equal(M.cameraLimitFromCarrotMan({ xSpdLimit: 50, xSpdDist: 120 }), 50);
  assert.equal(M.cameraLimitFromCarrotMan({ xSpdLimit: 50, xSpdDist: 0 }), null);
  assert.equal(M.speedColor({ speedKph: 64.6, camLimitKph: 60 }, pal), pal.red);
  assert.equal(M.speedColor({ speedKph: 60.2, camLimitKph: 60 }, pal), pal.fg);     // shown 60: not above
  assert.equal(M.speedColor({ speedKph: 90, camLimitKph: null }, pal), pal.fg);
});

// one GM camera object (F_Vision_Obj_Track) as state.js decodes it
function visionFrame(oid, typ, rangeM, azDeg, widthM, oncoming = false) {
  const az = Math.round(azDeg * 10) & 0x3FF, rng = Math.round(rangeM * 10);
  return new Uint8Array([oid << 2, (oncoming ? 0 : 0x80) | (typ << 3) | (az >> 7), ((az & 0x7F) << 1) | (rng >> 11),
    (rng >> 3) & 0xFF, (rng & 7) << 5, 0, 0, Math.round(widthM / 0.25) & 0x3F]);
}

test("the camera's class picks the sprite, as in the 3D view: car, truck, motorcycle, pedestrian", () => {
  assert.equal(M.objectKind(1, 1.8), "car");
  assert.equal(M.objectKind(2, 2.5), "truck");
  assert.equal(M.objectKind(2, 1.9), "car");     // a pickup: the 3D view's pickup, a car here
  assert.equal(M.objectKind(3, 0.8), "moto");
  assert.equal(M.objectKind(4, 0.5), "ped");
  assert.equal(M.objectKind(0, 1.8), "car");     // radar only
  const st = new LiveState();
  const t = 50;
  st.onCarState({ vEgo: 15 }, t);
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0) }, t);
  st.onCanFrames([
    { bus: 1, addr: 0x422, age: 0, d: visionFrame(5, 4, 18, 8, 0.5, true) },    // a person ahead on the left
    { bus: 1, addr: 0x423, age: 0, d: visionFrame(6, 3, 30, -6, 0.75) },        // a motorcycle on the right
    { bus: 1, addr: 0x424, age: 0, d: visionFrame(7, 2, 45, 0, 2.5) },          // a truck ahead
  ], t);
  const cars = prettyInput(st, t + 0.05, [], 0).cars;
  const kindAt = (lat) => cars.find((c) => Math.sign(c.lateral) === Math.sign(lat) && Math.abs(c.lateral) > 0.5)?.kind;
  assert.equal(kindAt(-1), "ped");               // azimuth left-positive -> lateral right-positive
  assert.equal(kindAt(1), "moto");
  assert.equal(cars.find((c) => Math.abs(c.lateral) < 0.5).kind, "truck");
  // the person is never drawn as oncoming (dimmed) or in a blind spot
  assert.ok(cars.find((c) => c.kind === "ped").speed > 0);
});

test("a drawn object changes kind only once the camera keeps the new class, and a person never takes over a car", () => {
  const s = new M.PrettySmoother();
  const step = (t, kind, key = "v1") => s.update({ cars: [{ key, forward: 20, lateral: 0, speed: 10, kind }] }, t).cars;
  assert.equal(step(0, "car")[0].kind, "car");
  assert.equal(step(0.1, "truck")[0].kind, "car");           // one frame of "truck" is not enough
  assert.equal(step(0.5, "truck")[0].kind, "car");
  assert.equal(step(0.75, "truck")[0].kind, "truck");        // held 0.65 s
  // the camera drops the truck and a pedestrian appears at the same place under a new id: a new object, not the truck
  s.update({ cars: [] }, 1.0);
  const view = s.update({ cars: [{ key: "v9", forward: 20, lateral: 0.3, speed: 10, kind: "ped" }] }, 1.1).cars;
  assert.deepEqual(view.map((c) => c.kind).sort(), ["ped", "truck"]);
});

test("the atlas has every kind at every angle, with lamp boxes inside the lamp atlas", () => {
  const meta = JSON.parse(readFileSync(new URL("../assets/pretty/sprites.json", import.meta.url), "utf8"));
  const index = M.indexSprites(meta);
  assert.deepEqual(Object.keys(index.kinds).sort(), ["car", "moto", "ped", "truck"]);
  for (const kind of ["car", "truck", "moto", "ped"]) {
    const k = index.kinds[kind];
    assert.deepEqual(k.elevs, [5, 11, 18, 27], kind);
    assert.equal(k.yaws.length, 13, kind);
    assert.equal(k.byAngle.size, 52, kind);
  }
  for (const f of meta.frames) {
    assert.ok(f.x + f.w <= meta.width && f.y + f.h <= meta.height);
    if (!f.lamp) continue;
    const [lx, ly, lw, lh, ox, oy] = f.lamp;
    assert.ok(lx + lw <= meta.lampWidth && ly + lh <= meta.lampHeight && ox + lw <= f.w && oy + lh <= f.h);
  }
  assert.ok(meta.frames.filter((f) => f.kind === "ped").every((f) => !f.lamp));
  assert.ok(meta.frames.filter((f) => f.kind === "truck").every((f) => f.lamp));
  // a truck stands taller than a car and a person is narrower, at the same place
  const vp = M.sceneViewport(520, 0, 880, 480);
  const rect = (kind) => M.spriteRect(vp, M.spriteBlend(index, vp, 0, M.carDepth(20, 0), 0, kind)[0][0], 0, M.carDepth(20, 0));
  assert.ok(rect("truck")[3] > rect("car")[3] * 1.6);
  assert.ok(rect("ped")[2] < rect("car")[2] * 0.5);
  // an old car-only atlas still draws every kind (as a car)
  const old = M.indexSprites({ frames: meta.frames.filter((f) => f.kind === "car").map(({ kind, ...f }) => f) });
  assert.equal(M.spriteBlend(old, vp, 0, M.carDepth(20, 0), 0, "ped")[0][0].w, rect("car")[2] / (vp.focal / M.carDepth(20, 0) / 80));
});

test("the atlases are fetched under the stamp of the frame table that places them", async () => {
  const { loadPrettyAssets } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const meta = { version: 2, body: "vehicles.png", lamp: "vehicles_lamp.png", stamp: "abc123", frames: [] };
  const fetched = [], images = [];
  class FakeImage { set src(v) { images.push(v); queueMicrotask(() => this.onload()); } }
  const target = {
    document: { defaultView: { Image: FakeImage }, createElement: () => ({}) },
    fetch: async (url, opts) => { fetched.push([url, opts?.cache]); return url.endsWith("sprites.json") ? { ok: true, json: async () => meta } : { ok: false }; },
  };
  await loadPrettyAssets(target, "/p/");
  assert.deepEqual(fetched.find(([u]) => u.endsWith("sprites.json")), ["/p/sprites.json", "no-cache"]);
  // the owner's Trailblazer photo and its lamp overlays load alongside the sprite atlas
  assert.deepEqual(images.sort(), ["/p/reverse_car.png?v=2", "/p/trailblazer.png", "/p/trailblazer_lamp_brake.png",
    "/p/trailblazer_lamp_left.png", "/p/trailblazer_lamp_right.png", "/p/trailblazer_spoiler_noo.png",
    "/p/vehicles.png?v=abc123", "/p/vehicles_lamp.png?v=abc123"]);
});

test("a radar target the camera does not confirm is drawn only after it has been tracked 0.8 s without a break", () => {
  const s = new M.PrettySmoother();
  const radar = (key, forward = 20) => ({ key, forward, lateral: -2.8, speed: 15, confirmed: false });
  const opacity = (cars, key) => cars.find((c) => c.key === key)?.opacity ?? 0;
  s.update({ cars: [] }, 0);
  // a median-strip return for 0.3 s: never drawn
  for (let t = 0.05; t <= 0.3; t += 0.05) assert.equal(opacity(s.update({ cars: [radar("r7")] }, t).cars, "r7"), 0);
  s.update({ cars: [] }, 0.35);
  assert.equal(s.cars.size, 0, "gone without a trace");
  // a car the radar keeps: drawn once it has lasted 0.8 s, then fades in as usual
  let v;
  for (let t = 0.4; t < 1.15; t += 0.05) v = s.update({ cars: [radar("r9", 30)] }, t);
  assert.equal(opacity(v.cars, "r9"), 0);
  v = s.update({ cars: [radar("r9", 30)] }, 1.3);
  assert.ok(opacity(v.cars, "r9") > 0);
  // what the camera sees (or the lead) is drawn at once
  const t2 = new M.PrettySmoother();
  t2.update({ cars: [] }, 0);
  const cars = t2.update({ cars: [{ key: "v3", forward: 15, lateral: 3.5, speed: 15 }, { key: "L1", forward: 25, lateral: 0, speed: 14, lead: true }] }, 0.1).cars;
  assert.ok(opacity(cars, "v3") > 0 && opacity(cars, "L1") > 0);
});

test("radar-only targets are marked unconfirmed, camera objects confirmed", () => {
  const st = new LiveState();
  const t = 70;
  st.onCarState({ vEgo: 25 }, t);
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0) }, t);
  // raw radar target 0x461: measured, moving (dyn 3), confidence 3, 30 m, 5 deg left, object 12
  const rng = Math.round(30 / 0.125), az = Math.round(5 / 0.125) & 0xFFF;
  const radar = new Uint8Array([(1 << 6) | (rng >> 5), (rng & 0x1F) << 3, 0, 0, (3 << 4) | (az >> 8), az & 0xFF, 3, 12]);
  st.onCanFrames([{ bus: 1, addr: 0x461, age: 0, d: radar }, { bus: 1, addr: 0x422, age: 0, d: visionFrame(5, 1, 15, -10, 1.8) }], t);
  const cars = prettyInput(st, t + 0.05, [], 0).cars;
  assert.equal(cars.find((c) => c.key === "r12")?.confirmed, false);
  assert.equal(cars.find((c) => c.key === "v5")?.confirmed, true);
});

// ---------- road overlay (stop line, crosswalk, traffic light, speed bump) ----------
const overlayVp = () => M.sceneViewport(520, 0, 880, 480);
const straightPath = () => { const pts = []; for (let f = 0; f <= 100; f += 5) pts.push([f, 0]); return pts; };
// screen [x, y] back to (lateral, forward): the inverse of M.project
const unproject = (vp, x, y) => {
  const f = M.forwardAtY(vp, y);
  return [(x - vp.cx) * M.sceneDepth(f) / vp.focal, f];
};

test("road overlay: a red light draws the stop line, the 7-stripe crosswalk and the sign, a bump its own band", () => {
  const vp = overlayVp(), path = straightPath();
  const signal = { visible: true, distanceM: 40, redOn: true, greenOn: false };
  const out = M.roadOverlay(vp, path, signal, null);
  assert.equal(out.bands.filter((b) => b.kind === 'stop').length, 1);
  assert.equal(out.bands.filter((b) => b.kind === 'crosswalk').length, 7);
  assert.equal(out.bands.filter((b) => b.kind === 'bump').length, 0);
  assert.equal(out.bands.length, 8);
  const stop = out.bands.find((b) => b.kind === 'stop');
  assert.ok(near(stop.forward, 35));  // the stop line sits ahead of the crosswalk: light - 5.0 m
  const stripes = out.bands.filter((b) => b.kind === 'crosswalk');
  assert.ok(stripes.every((s) => near(s.forward, 37.6)));  // (35.35 + 39.85) / 2
  // each stripe is 1.0 m wide across the road and 4.5 m deep along it (세로폭 3x, like the cluster)
  for (const stripe of stripes) {
    const n = stripe.points.length / 2;
    assert.ok(Number.isInteger(n) && n >= 2);
    const [l0, f0] = unproject(vp, stripe.points[0][0], stripe.points[0][1]);
    const [l1, f1] = unproject(vp, stripe.points[stripe.points.length - 1][0], stripe.points[stripe.points.length - 1][1]);
    assert.ok(near(f0, f1, 0.01), `stripe edges at the same forward: ${f0} vs ${f1}`);
    assert.ok(near(Math.abs(l1 - l0), 1.0, 0.01), `stripe width ${Math.abs(l1 - l0)}`);
  }
  // the crosswalk is 4.5 m deep along the road: its stripes run from 35.35 m to 39.85 m
  const allFwd = stripes.flatMap((s) => s.points.map(([x, y]) => unproject(vp, x, y)[1]));
  assert.ok(near(Math.min(...allFwd), 35.35, 0.05) && near(Math.max(...allFwd), 39.85, 0.05));
  // the stripes span the same 3-lane width as the cluster's crosswalk
  const allLat = stripes.flatMap((s) => s.points.map(([x, y]) => unproject(vp, x, y)[0]));
  assert.ok(near(Math.min(...allLat), -5.0, 0.01) && near(Math.max(...allLat), 5.0, 0.01));
  // the sign stands at the right edge of the ego lane at the light, red lit
  assert.ok(near(out.sign.lateral, 2.7));
  assert.equal(out.sign.forward, 40);
  assert.equal(out.sign.redOn, true);
  assert.equal(out.sign.greenOn, false);
  // a speed bump at 60 m adds its own band, 3.6 m deep along the road (세로폭 3x)
  const bumped = M.roadOverlay(vp, path, signal, { distanceM: 60 });
  assert.equal(bumped.bands.filter((b) => b.kind === 'bump').length, 1);
  assert.ok(near(bumped.bands.find((b) => b.kind === 'bump').forward, 60));
  assert.equal(bumped.bands.length, 9);
  const bump = bumped.bands.find((b) => b.kind === 'bump');
  const bumpFwd = bump.points.map(([x, y]) => unproject(vp, x, y)[1]);
  assert.ok(near(Math.min(...bumpFwd), 58.2, 0.05) && near(Math.max(...bumpFwd), 61.8, 0.05));
});

test("road overlay: nothing without a visible light in range, and nothing without a path", () => {
  const vp = overlayVp(), path = straightPath();
  const light = { visible: true, distanceM: 40, redOn: true, greenOn: false };
  assert.deepEqual(M.roadOverlay(vp, path, { ...light, visible: false }, null), { bands: [], sign: null });
  assert.deepEqual(M.roadOverlay(vp, path, { ...light, distanceM: 2 }, null), { bands: [], sign: null });
  assert.deepEqual(M.roadOverlay(vp, path, { ...light, distanceM: 150 }, null), { bands: [], sign: null });
  assert.deepEqual(M.roadOverlay(vp, path, null, null), { bands: [], sign: null });
  assert.deepEqual(M.roadOverlay(vp, [], light, null), { bands: [], sign: null });
  // a bump alone (no light) still draws, and a bump nearer than 3 m does not
  assert.equal(M.roadOverlay(vp, path, null, { distanceM: 60 }).bands.length, 1);
  assert.equal(M.roadOverlay(vp, path, null, { distanceM: 2 }).bands.length, 0);
  // a green light lights the green lamp, not the red one
  const green = M.roadOverlay(vp, path, { ...light, redOn: false, greenOn: true }, null).sign;
  assert.ok(near(green.lateral, 2.7));
  assert.equal(green.forward, 40);
  assert.equal(green.redOn, false);
  assert.equal(green.greenOn, true);
});

test("prettyInput hands the nav's traffic signal and the nearer speed bump to the overlay", () => {
  const st = new LiveState();
  const t = 100;
  const navi = (over = {}) => ({
    connected: true,
    trafficSignal: { visible: true, distanceM: 40, redOn: true, greenOn: false },
    speed: { sdiPresent: true, sdiType: 22, sdiDistanceM: 60, secondarySdiType: -1, secondarySdiDistanceM: 0 }, ...over,
  });
  st.onCarrotNavi(navi(), t);
  let input = prettyInput(st, t + 0.05, [], 0);
  assert.deepEqual(input.roadOverlay, { signal: { visible: true, distanceM: 40, redOn: true, greenOn: false }, bump: { distanceM: 60 } });
  // the nearer of the primary and the secondary bump wins
  st.onCarrotNavi(navi({ speed: { sdiPresent: true, sdiType: 22, sdiDistanceM: 80, secondarySdiType: 22, secondarySdiDistanceM: 45 } }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).roadOverlay.bump, { distanceM: 45 });
  // no speed bump when neither SDI is one, and no signal when it is not visible
  st.onCarrotNavi(navi({ speed: { sdiPresent: true, sdiType: 7, sdiDistanceM: 60, secondarySdiType: -1, secondarySdiDistanceM: 0 } }), t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).roadOverlay.bump, null);
  st.onCarrotNavi(navi({ trafficSignal: { visible: false, distanceM: 40, redOn: true, greenOn: false } }), t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).roadOverlay.signal, null);
  // a stale Carrot Navi draws nothing
  st.onCarrotNavi(navi(), t - 5);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).roadOverlay, { signal: null, bump: null });
});

test("prettyInput falls back to the Bluetooth feed: traffic light, bump, current lane", () => {
  const st = new LiveState(); const t = 100;
  st.onCarrotMan({ externalNavigationSource: "navdy", externalNavigationActive: true, sdiType: 22, sdiDist: 55,
    laneEstimate: { laneFromLeft: 2, laneCount: 3, naviPresent: false } }, t);
  st.onTrafficLight({ lamp: "red", remain: 12, distance: 40, source: "navdy" }, t);
  const input = prettyInput(st, t + 0.05, [], 0);
  assert.equal(input.roadOverlay.signal.distanceM, 40);
  assert.equal(input.roadOverlay.signal.redOn, true);
  assert.deepEqual(input.roadOverlay.bump, { distanceM: 55 });
  assert.deepEqual(input.trafficLightHud, { redOn: true, greenOn: false, leftOn: false, remainS: 12 });
  assert.deepEqual(input.laneGuidance.cells.map((c) => c.current), [false, true, false]);
});

test("prettyInput hands the nav's traffic signal to the top-centre HUD, with the countdown", () => {
  const st = new LiveState();
  const t = 100;
  const navi = (signal) => ({
    connected: true,
    trafficSignal: signal,
    speed: { sdiPresent: true, sdiType: 7, sdiDistanceM: 60, secondarySdiType: -1, secondarySdiDistanceM: 0 },
  });
  st.onCarrotNavi(navi({ visible: true, distanceM: 40, redOn: true, redValid: true, redRemainSec: 15 }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).trafficLightHud, { redOn: true, greenOn: false, leftOn: false, remainS: 15 });
  st.onCarrotNavi(navi({ visible: true, distanceM: 40, leftOn: true, leftValid: true, leftRemainSec: 5 }), t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).trafficLightHud, { redOn: false, greenOn: false, leftOn: true, remainS: 5 });
  // no signal, no HUD (the road overlay's signal is null too)
  st.onCarrotNavi(navi({ visible: false, distanceM: 40, redOn: true }), t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).trafficLightHud, null);
});

test("traffic-light HUD: the countdown is the lit lamp's remaining seconds, left first", () => {
  const red = { visible: true, distanceM: 40, redOn: true, redValid: true, redRemainSec: 15 };
  assert.deepEqual(M.trafficLightHud(red), { redOn: true, greenOn: false, leftOn: false, remainS: 15 });
  const green = { visible: true, distanceM: 40, greenOn: true, greenValid: true, greenRemainSec: 8 };
  assert.deepEqual(M.trafficLightHud(green), { redOn: false, greenOn: true, leftOn: false, remainS: 8 });
  // red + left arrow: the left-turn time (the go signal), not the red wait
  const left = { visible: true, distanceM: 40, redOn: true, redValid: true, redRemainSec: 20, leftOn: true, leftValid: true, leftRemainSec: 5 };
  assert.deepEqual(M.trafficLightHud(left), { redOn: true, greenOn: false, leftOn: true, remainS: 5 });
  // a lit lamp with no remaining time: no countdown, and no fall-through to another lamp
  assert.deepEqual(M.trafficLightHud({ visible: true, distanceM: 40, redOn: true }), { redOn: true, greenOn: false, leftOn: false, remainS: null });
  // a lamp is on from a valid remaining time even when its *On is absent
  assert.deepEqual(
    M.trafficLightHud({ visible: true, distanceM: 40, redValid: true, redRemainSec: 12 }),
    { redOn: true, greenOn: false, leftOn: false, remainS: 12 },
  );
  // nothing when the light is not visible, too near, or no lamp is lit
  assert.equal(M.trafficLightHud({ visible: false, distanceM: 40, redOn: true }), null);
  assert.equal(M.trafficLightHud({ visible: true, distanceM: 2, redOn: true, redValid: true, redRemainSec: 5 }), null);
  assert.equal(M.trafficLightHud({ visible: true, distanceM: 40 }), null);
  assert.equal(M.trafficLightHud(null), null);
});

test("traffic-light HUD: the camera yellow preparation lights the yellow lamp alone, with no nav data", () => {
  // no nav signal at all: the yellow lamp still lights, with no countdown
  assert.deepEqual(M.trafficLightHud(null, true), { redOn: false, greenOn: false, leftOn: false, yellowOn: true, remainS: null });
  // the camera wins over the nav lamps while it is active: the car is decelerating for the yellow
  assert.deepEqual(
    M.trafficLightHud({ visible: true, distanceM: 40, redOn: true, redValid: true, redRemainSec: 15 }, true),
    { redOn: false, greenOn: false, leftOn: false, yellowOn: true, remainS: null });
  // without the preparation the nav rules are unchanged
  assert.deepEqual(
    M.trafficLightHud({ visible: true, distanceM: 40, redOn: true, redValid: true, redRemainSec: 15 }, false),
    { redOn: true, greenOn: false, leftOn: false, remainS: 15 });
  assert.equal(M.trafficLightHud(null, false), null);
});

test("the traffic-light HUD sits below the status chip", async () => {
  const { PrettyRenderer } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const rects = [];
  const r = Object.create(PrettyRenderer.prototype);
  r.layout = { scene: M.sceneViewport(520, 0, 880, 480) };
  r.p = {
    rounded(x, y, w, h) { rects.push({ x, y, w, h }); },
    circle() {},
    text() { return 20; },
  };
  r.ctx = { beginPath() {}, moveTo() {}, lineTo() {}, closePath() {}, fill() {}, stroke() {} };
  const pal = { fg3: [100, 100, 100, 1] };
  r.drawTrafficLightHud({ redOn: true, greenOn: false, leftOn: false, yellowOn: false, remainS: 20 }, pal);
  assert.equal(rects.length, 1);
  const [housing] = rects;
  // centred on the scene, lowered below the status chip (chip bottom 66 px in the wide layout)
  assert.ok(near(housing.x + housing.w / 2, 960, 0.01));
  assert.ok(near(housing.y, M.TRAFFIC_LIGHT_HUD_TOP_OFFSET - (M.TRAFFIC_LIGHT_HUD_LAMP_R * 2 + M.TRAFFIC_LIGHT_HUD_PAD * 2) / 2, 0.01));
  assert.ok(housing.y >= 66 + 10, `HUD top ${housing.y} clears the chip`);
});

test("the left-turn arrow is a green arrow only, with no glow disc behind it", async () => {
  const { PrettyRenderer } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const circles = [];
  const paths = [];
  let cur = null;
  const ctxStub = {
    fillStyle: '', strokeStyle: '', lineWidth: 0, lineCap: '',
    beginPath() { cur = []; },
    moveTo(x, y) { cur.push([x, y]); },
    lineTo(x, y) { cur.push([x, y]); },
    closePath() {},
    fill() { paths.push({ kind: 'fill', style: ctxStub.fillStyle, pts: cur }); cur = null; },
    stroke() { paths.push({ kind: 'stroke', style: ctxStub.strokeStyle, width: ctxStub.lineWidth, pts: cur }); cur = null; },
  };
  const r = Object.create(PrettyRenderer.prototype);
  r.layout = { scene: M.sceneViewport(520, 0, 880, 480) };
  r.p = {
    rounded() {},
    circle(x, y, radius, color) { circles.push({ x, y, radius, color }); },
    text() { return 20; },
  };
  r.ctx = ctxStub;
  const pal = { fg3: [100, 100, 100, 1] };
  r.drawTrafficLightHud({ redOn: true, greenOn: false, leftOn: true, yellowOn: false, remainS: 5 }, pal);
  const lampR = M.TRAFFIC_LIGHT_HUD_LAMP_R;
  const step = lampR * 2 + M.TRAFFIC_LIGHT_HUD_LAMP_GAP;
  const cx = 960, cy = M.TRAFFIC_LIGHT_HUD_TOP_OFFSET;
  const arrowX = cx + step * 0.5;
  // one glow only, behind the lit red lamp — none behind the arrow
  const glows = circles.filter((c) => c.radius > lampR);
  assert.equal(glows.length, 1);
  assert.ok(near(glows[0].x, cx - step * 1.5, 0.01));
  // no disc of any size at the arrow slot: the arrow is a green arrow only
  assert.equal(circles.filter((c) => near(c.x, arrowX, 0.01)).length, 0);
  // the arrow head, a triangle pointing left, and the shaft, in green
  const head = paths.find((p) => p.kind === 'fill');
  assert.ok(head, 'the arrow head is drawn');
  assert.equal(head.style, 'rgba(40,220,80,1)');
  assert.deepEqual(head.pts, [[arrowX - 11, cy], [arrowX - 2, cy - 8], [arrowX - 2, cy + 8]]);
  const shaft = paths.find((p) => p.kind === 'stroke');
  assert.ok(shaft, 'the arrow shaft is drawn');
  assert.equal(shaft.style, 'rgba(40,220,80,1)');
  assert.equal(shaft.width, 6);
  assert.deepEqual(shaft.pts, [[arrowX - 2, cy], [arrowX + 10, cy]]);
});

test("prettyInput lights the yellow lamp from longitudinalPlan, and only while it is fresh", () => {
  const st = new LiveState();
  const t = 100;
  // a fresh yellow preparation lights the yellow lamp with no nav signal at all
  st.onLongitudinalPlan({ signalPrepareKind: 1 }, t);
  assert.deepEqual(prettyInput(st, t + 0.05, [], 0).trafficLightHud,
    { redOn: false, greenOn: false, leftOn: false, yellowOn: true, remainS: null });
  // a stale preparation (older than LP_FRESH_S) lights nothing
  st.onLongitudinalPlan({ signalPrepareKind: 1 }, t - 5);
  assert.equal(prettyInput(st, t + 0.05, [], 0).trafficLightHud, null);
  // a red preparation is not a yellow one: the nav rules apply (no nav signal, no HUD)
  st.onLongitudinalPlan({ signalPrepareKind: 2 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).trafficLightHud, null);
  // no preparation at all: nothing
  st.onLongitudinalPlan({ signalPrepareKind: 0 }, t);
  assert.equal(prettyInput(st, t + 0.05, [], 0).trafficLightHud, null);
});

test("the smoother passes the road overlay through to the view, like the ego lamps", () => {
  const s = new M.PrettySmoother();
  const overlay = { signal: { distanceM: 40, redOn: true, greenOn: false }, bump: { distanceM: 60 } };
  const hud = { redOn: true, greenOn: false, leftOn: false, remainS: 15 };
  const base = { speedKph: 50, engaged: true, lanes: [], accel: 0, roadOverlay: overlay, trafficLightHud: hud };
  assert.deepEqual(s.update(base, 0).roadOverlay, overlay);
  assert.deepEqual(s.update(base, 0).trafficLightHud, hud);
  assert.deepEqual(s.update({ ...base, roadOverlay: null }, 0.05).roadOverlay, null);
  assert.deepEqual(s.update({ ...base, trafficLightHud: null }, 0.05).trafficLightHud, null);
});

test("lane guidance cells carry directions, recommendation and our lane", () => {
  // The 2026-12-12 TMAP photo shape: left, left, left+straight highlighted,
  // right; the car is in the third lane, 46 m to the intersection.
  const lane = { present: true, visible: true, count: 4, distanceM: 46, currentLane: 3,
    turnInfo: [2, 2, 10, 32], available: [0, 0, 10, 0] };
  assert.deepEqual(M.laneGuidanceCells(lane), [
    { dirs: ['left'], recommended: false, current: false },
    { dirs: ['left'], recommended: false, current: false },
    { dirs: ['left', 'straight'], recommended: true, current: true },
    { dirs: ['right'], recommended: false, current: false },
  ]);
  assert.deepEqual(M.laneDirections(3), ['uturn', 'left']);
  assert.deepEqual(M.laneDirections(40), ['straight', 'right']);
  assert.deepEqual(M.laneGuidanceCells({ ...lane, visible: false }), []);
  assert.deepEqual(M.laneGuidanceFromCarrotNavi({ connected: true, laneCurrent: lane }),
    { cells: M.laneGuidanceCells(lane), distanceM: 46 });
  assert.equal(M.laneGuidanceFromCarrotNavi({ connected: false, laneCurrent: lane }), null);
});

test("the lane strip is drawn in every pretty layout, not just the navi card", () => {
  const view = readFileSync(new URL("../src/features/drive/contents/traverse_live/pretty_view.js", import.meta.url), "utf8");
  const body = (name) => {
    const start = view.indexOf(`  ${name}(`);
    assert.ok(start >= 0, `${name} exists`);
    const rest = view.slice(start + 1);
    const end = rest.search(/\n  [a-zA-Z]+\(/);
    return end < 0 ? rest : rest.slice(0, end);
  };
  // wide navi card, wide map card, row map panel, row compact card, tablet/portrait way zone
  for (const name of ["naviCard", "mapCard", "wayPanel", "compactNavCard", "zoneWay"]) {
    assert.ok(body(name).includes("laneStrip("), `${name} draws the lane strip`);
  }
});

const directTurn = { activeCarrot: 2, externalNavigationActive: true, externalNavigationSource: "navdy",
  xTurnInfo: -1, nTBTTurnType: 18, xDistToTurn: -251, szTBTMainText: "교차로", nRoadLimitSpeed: 60 };
const turnAt = (st, t) => prettyInput(st, t, [], 0).guidance;

test("phone input follows the HUD despite intermittent unrelated network guidance, even after the route ends", () => {
  const st = new LiveState();
  const network = { connected: true, navigationStatus: { guidanceActive: true },
    guidanceCurrent: { present: true, distanceM: 7200, turnType: 117, mainText: "이전 경로" },
    speed: { roadLimitValid: true, roadLimitKph: 90, sdiPresent: true, sdiSpeedLimitKph: 90, sdiDistanceM: 50 } };
  st.onCarrotMan(directTurn, 0);
  st.onNavInstructionCarrot({ maneuverDistance: 7032 }, 0);
  for (const connected of [false, true, false, true]) {
    st.onCarrotNavi({ ...network, connected }, 0.1);
    const { guidance, limitKph, camLimitKph } = prettyInput(st, 0.1, [], 0);
    assert.deepEqual([guidance.turnDistance, guidance.mainText, M.turnSymbol(guidance.turnInfo), limitKph, camLimitKph],
      [7032, "교차로", "arrow.up.right", 60, null]);
  }
  st.onCarrotMan({ ...directTurn, activeCarrot: 0, externalNavigationActive: false }, 0.2);
  assert.equal(turnAt(st, 0.2), null);
  st.onCarrotMan(directTurn, 0.3);
  assert.equal(turnAt(st, 0.3), null, "no distance carried over from a cancelled route");
  st.onCarrotNavi(network, 4.4);
  assert.equal(turnAt(st, 4.4), null, "an old secondary feed cannot take over when the direct source expires");
  st.onCarrotMan({ externalNavigationSource: "network" }, 4.5);
  assert.equal(turnAt(st, 4.5).turnDistance, 7200, "switching the source restores network navigation");
});

test("unmapped TBT distance counts down between phone updates without jumping on heartbeat, stale speed or stalls", () => {
  const st = new LiveState(), raw = { maneuverDistance: 300 };
  st.onCarrotMan(directTurn, 10);
  st.onNavInstructionCarrot(raw, 10);
  st.onCarState({ vEgo: 20 }, 10);
  assert.equal(turnAt(st, 10.25).turnDistance, 295);
  st.onCarState({ vEgo: 20 }, 10.5);
  st.onNavInstructionCarrot(raw, 10.5);
  assert.equal(turnAt(st, 10.5).turnDistance, 290);
  assert.equal(turnAt(st, 11.6).turnDistance, 290, "stale speed");
  st.onCarState({ vEgo: 20 }, 12.6);
  assert.equal(turnAt(st, 12.6).turnDistance, 280, "at most 0.5 s of movement after a stall");
  st.onNavInstructionCarrot({ maneuverDistance: 180 }, 12.7);
  assert.equal(turnAt(st, 12.7).turnDistance, 180);
  st.onCarrotMan(directTurn, 16.8);
  assert.equal(turnAt(st, 16.8), null);
  st.onNavInstructionCarrot(raw, 16.8);
  assert.equal(turnAt(st, 16.8).turnDistance, 300);
  st.onCarrotMan(directTurn, 18);
  assert.equal(turnAt(st, 21), null, "fresh carrotMan cannot renew stale phone distance");
});

test("straight and notice codes never recycle a prior turn distance, ordinary turns still use the HUD distance", () => {
  const st = new LiveState();
  for (const type of [11, 51, 55]) {
    st.onCarrotMan({ ...directTurn, nTBTTurnType: type, xTurnInfo: 0, xDistToTurn: 999 }, 1);
    assert.equal(turnAt(st, 1), null);
    st.onNavInstructionCarrot({ maneuverDistance: 123 }, 1);
    assert.equal(turnAt(st, 1).turnDistance, 123);
  }
  for (const bad of [0, -1, NaN, Infinity]) {
    st.onNavInstructionCarrot({ maneuverDistance: bad }, 1.1);
    assert.equal(turnAt(st, 1.1), null);
  }
  st.onCarrotMan({ ...directTurn, nTBTTurnType: 13, xTurnInfo: 2, xDistToTurn: 70 }, 1.2);
  st.onNavInstructionCarrot({ maneuverDistance: 60 }, 1.2);
  assert.equal(turnAt(st, 1.2).turnDistance, 70);
});

test("real cereal wire layout decodes the signed TBT default and drops invalid navInstructionCarrot immediately", () => {
  // Generated from cereal.log.Event with the code 18 / 7032 m case. No road names or coordinates.
  const cm = "AAAAACcAAAAAAAAAAgABAIBYjUkAAAAAaQAAAAAAAAAAAAAAEgAQAAIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAP////8F////AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAmC0AAEIDAAAAAAAAEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAO3///8AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAFQAAADIAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAbmF2ZHkAAAA=";
  const instruction = "AAAAABEAAAAAAAAAAgABAIBYjUkAAAAAfAAAAAAAAAAAAAAABgAHAADA20UAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA";
  const st = new LiveState();
  const link = new TraverseLiveLink({ raw: (svc, d, t) => {
    if (svc === "carrotMan") st.onCarrotMan(d, t);
    else st.onNavInstructionCarrot(d, t);
  } }, { navi: true });
  function send(svc, encoded, valid = true) {
    const body = Buffer.from(encoded, "base64");
    if (!valid) body[26] |= 1; // Event.valid at bit 80, wire default true
    link.onRaw(Buffer.concat([Buffer.from([svc.length]), Buffer.from(svc), body]), 1);
  }
  send("carrotMan", cm);
  send("navInstructionCarrot", instruction);
  assert.equal(st.cm.nTBTTurnType, 18);
  assert.equal(turnAt(st, 1).turnDistance, 7032);
  send("navInstructionCarrot", instruction, false);
  assert.equal(turnAt(st, 1), null);
});

test("adjacent-lane model leads ahead are drawn in pretty mode", () => {
  const st = new LiveState();
  const t = 200;
  st.onCarState({ vEgo: 20, gearShifter: "drive", cruiseState: { enabled: true } }, t);
  st.onCarControl({ latActive: true, longActive: true });
  st.onSelfdrive({ enabled: true });
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  // The live snapshot sends first samples as scalars, not prediction arrays.
  const lead = (prob, x, y, v) => ({ prob, x, y, v });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0),
    leadsV3: [lead(0.9, 33.52, 0, 18), lead(0.8, 26.52, -3.6, 19), lead(0.7, 41.52, 3.6, 17), lead(0.4, 20, -3.6, 19)] }, t);
  const input = prettyInput(st, t + 0.05, [0, 0, 0, 0], 0);
  const side = input.cars.filter((c) => c.key.startsWith("M"));
  assert.deepEqual(side.map((c) => [c.key, Math.round(c.forward), c.lateral]), [["M2", 25, -3.6], ["M3", 40, 3.6]]);
  assert.ok(input.cars.some((c) => c.lead), "lead still drawn once");
});

test("surrounding cars are drawn: beside us from blindspotApproach, ahead from radarState groups", () => {
  const st = new LiveState();
  const t = 300;
  // the Trailblazer: no 0x142 CAN frame ever arrives; card.py fills blindspotApproach from the
  // B1 sniffer. A car beside us on the right must still be drawn (2026-12-24 photo: red lane, no car).
  st.onCarState({ vEgo: 7, gearShifter: "drive", rightBlindspot: true,
    blindspotApproach: { valid: true,
      left: { lit: false, state: "none", approachKph: 0 },
      right: { lit: true, state: "beside", approachKph: 0 } } }, t);
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0), leadsV3: [{ prob: 0.9, x: 18.2, y: 0, v: 7 }] }, t);
  st.onRadar({ leadOne: { status: true, dRel: 16.7, vRel: 0, vLead: 7, yRel: 0, radar: false },
    leadTwo: { status: true, dRel: 34, vRel: 0, vLead: 7, yRel: 0.2 },
    leadsLeft: [{ status: true, dRel: 22, vRel: 1, vLead: 8, yRel: 3.6, radarTrackId: 41 }],
    leadsCenter: [{ status: true, dRel: 16.7, vRel: 0, vLead: 7, yRel: 0, radarTrackId: 40 }],
    leadsRight: [{ status: true, dRel: 12, vRel: -1, vLead: 6, yRel: -3.6, radarTrackId: 42 }] });
  const bsmMemo = { cars: new BsmCars(), hist: new Map() };
  let input;
  for (let i = 0; i < 10; i++) input = prettyInput(st, t + i * 0.1, [0, 0, 0, 0], 0, {}, bsmMemo);
  const beside = input.cars.find((c) => c.key.startsWith("bsm1-"));
  assert.ok(beside, "beside car drawn from blindspotApproach without any CAN frame");
  assert.ok(beside.lateral > 1.5 && beside.forward > -5 && beside.forward < 3 && beside.blindspot);
  // ahead: left-lane, right-lane and second centre cars; the lead itself only once
  assert.deepEqual(input.cars.filter((c) => ["R41", "R42", "L2"].includes(c.key))
    .map((c) => [c.key, c.forward, c.lateral]), [["R41", 22, -3.6], ["R42", 12, 3.6], ["L2", 34, -0.2]]);
  assert.equal(input.cars.filter((c) => c.lead).length, 1);
  assert.ok(!input.cars.some((c) => c.key === "R40"), "lead duplicate from leadsCenter skipped");
});

test("a fast car coming up from behind is shown from the near edge, like the monitor", () => {
  const st = new LiveState();
  const t = 400;
  st.onCarState({ vEgo: 7, gearShifter: "drive", rightBlindspot: true,
    blindspotApproach: { valid: true,
      left: { lit: false, state: "none", approachKph: 0 },
      right: { lit: true, state: "approaching", approachKph: 20 } } }, t);
  const xs = Array.from({ length: 33 }, (_, i) => i * 3);
  const flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0), leadsV3: [] }, t);
  const bsmMemo = { cars: new BsmCars(), hist: new Map() };
  let input;
  for (let i = 0; i < 10; i++) input = prettyInput(st, t + i * 0.1, [0, 0, 0, 0], 0, {}, bsmMemo);
  const car = input.cars.find((c) => c.key.startsWith("bsm1-"));
  assert.ok(car && car.forward >= -4.5 && car.lateral > 1.5, "approaching car visible at once");
  assert.equal(input.bsmCars[0]?.kph, 20);
});

test("gear row shows the step with its letter (D7), plain D without one", () => {
  assert.deepEqual(M.gearRow("D", 7), [["P", false], ["R", false], ["N", false], ["D7", true]]);
  assert.deepEqual(M.gearRow("D", 0).at(-1), ["D", true]);
  assert.deepEqual(M.gearRow("P", 7)[0], ["P", true]);
  assert.deepEqual(M.gearRow("", 7).at(-1), ["D", false]);
  const st = new LiveState();
  st.onCarState({ vEgo: 10, gearShifter: "drive", gearStep: 7 }, 1);
  assert.equal(st.cs.gearStep, 7);
  st.onCarState({ vEgo: 0, gearShifter: "park", gearStep: 15 }, 2);
  assert.equal(st.cs.gearStep, 0);
});

test("path accel gradient colour: teal accelerating, amber -1, red -2.2", () => {
  assert.deepEqual(M.pathAccelColor(M.DARK, 1.2), M.DARK.accent);
  assert.deepEqual(M.pathAccelColor(M.DARK, 0), M.DARK.accent);
  assert.deepEqual(M.pathAccelColor(M.DARK, null), M.DARK.accent);
  assert.deepEqual(M.pathAccelColor(M.DARK, -1), M.DARK.warn);
  assert.deepEqual(M.pathAccelColor(M.DARK, -2.2), M.DARK.red);
  assert.deepEqual(M.pathAccelColor(M.DARK, -4), M.DARK.red);
  const mild = M.pathAccelColor(M.DARK, -0.5);
  assert.ok(M.DARK.accent[0] < mild[0] && mild[0] < M.DARK.warn[0]);
  const profile = [[0, 1], [20, 0], [40, -2]];
  assert.equal(M.pathAccelAt(profile, 10), 0.5);
  assert.equal(M.pathAccelAt(profile, 30), -1);
  assert.equal(M.pathAccelAt(profile, 90), -2);
  assert.equal(M.pathAccelAt([], 10), null);
});

test("what the comma's own cameras see is drawn: a motorcycle in the next lane, nothing twice", () => {
  const st = new LiveState(), t = 500;
  st.onCarState({ vEgo: 10, gearShifter: "drive" }, t);
  const xs = Array.from({ length: 33 }, (_, i) => i * 3), flat = (y) => ({ x: xs, y: xs.map(() => y) });
  st.onModel({ laneLines: [flat(-5.4), flat(-1.8), flat(1.8), flat(5.4)], laneLineProbs: [0.9, 0.9, 0.9, 0.9],
    roadEdges: [flat(-7), flat(7)], position: flat(0), leadsV3: [{ prob: 0.9, x: 31.52, y: 0, v: 10 }] }, t);
  const one = (id, kind, x, y, speed = 10) => ({ id, kind, x, y, speed, across: 0, faces: kind === "ped" ? 0 : 1 });
  const link = new TraverseLiveLink({ raw: (svc, d, at) => { assert.equal(svc, "aroundCars"); st.onAroundCars(d, at); } }, { base: "", navi: true });
  const body = new TextEncoder().encode("\x0aaroundCars" + JSON.stringify({ lead: null, cars: [one(1, "moto", 16.52, 3.4, 12), one(2, "car", 33, 0.4),
    one(3, "ped", 21.52, 6), one(4, "moto", 31.52, 1.4), { id: 5, kind: "moto" }, null] }));
  link.onRaw(body, t);
  const drawn = (at) => prettyInput(st, at, [0, 0, 0, 0], 0).cars.filter((c) => c.key.startsWith("A"));
  assert.deepEqual(drawn(t).map((c) => [c.key, c.kind, c.forward, c.lateral]), [["A1", "moto", 15, 3.4], ["A3", "ped", 20, 6], ["A4", "moto", 30, 1.4]]);
  assert.ok(near(drawn(t + 0.5)[0].forward, 16), "moves on between two messages");
  assert.equal(drawn(t + 1).length, 0, "stale");
  link.onRaw(body, t + 1);
  st.onCanFrames([{ bus: 1, addr: 0x420, age: 0, d: new Uint8Array(8) }], t + 1);
  assert.equal(drawn(t + 1).length, 0, "the car's own camera tells of them");
});

test("the link says how much has come, to a comma that asks, and keeps the points of the route", async () => {
  const sent = [], heard = [];
  class Socket { constructor() { Socket.last = this; } send(text) { sent.push(text); } close() {} }
  const route = (n) => ({ valid: true, decoded: { route: { polyline: Array.from({ length: n }, (_, i) => i) } } });
  const link = new TraverseLiveLink({ raw: (svc, d) => heard.push([svc, d.route.polyline.length]) },
    { base: "", navi: true, WebSocket: Socket, decoder: () => ({ decodeReplayEvent: (p) => route(p[0]) }) });
  link.start();
  const frame = (name, ...rest) => new Uint8Array([name.length, ...new TextEncoder().encode(name), ...rest]).buffer;
  Socket.last.onmessage({ data: frame("carrotNavi", 3) });
  assert.deepEqual(sent, [], "an older comma is told nothing");
  Socket.last.onmessage({ data: JSON.stringify({ type: "hello", got: true }) });
  Socket.last.onmessage({ data: frame("carrotNavi=", 0) });
  await new Promise((done) => setTimeout(done, 80));
  link.stop();
  assert.deepEqual(sent, ["got 1", "got 2"]);
  assert.deepEqual(heard, [["carrotNavi", 3], ["carrotNavi", 3]]);
});

test("a light whose seconds are over is not held on to", async () => {
  const { signalOver } = await import("../src/features/drive/contents/traverse_live/pretty_view.js");
  const red = { redOn: true, redRemainSec: 5 };
  assert.equal(signalOver(red, 5.5), false); assert.equal(signalOver(red, 6.1), true);
  assert.equal(signalOver({ redOn: true, redRemainSec: 0 }, 60), false, "nobody told how long");
  assert.equal(signalOver({ ...red, leftOn: true, leftRemainSec: 20 }, 7), false);
});
