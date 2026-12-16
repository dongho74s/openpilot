import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/drive_remote.js", import.meta.url), "utf8");
const html = await readFile(new URL("../index.html", import.meta.url), "utf8");

/* describe() only: no remote button on the fake page, so the script stops after exporting it. */
function load() {
  const window = {};
  vm.runInContext(source, vm.createContext({ window, document: { getElementById: () => null } }));
  const describe = window.CarrotDriveRemote.describe;
  return (...args) => JSON.parse(JSON.stringify(describe(...args)));   // plain objects: the script runs in another realm
}

function helpers() {
  const window = {};
  vm.runInContext(source, vm.createContext({ window, document: { getElementById: () => null } }));
  return window.CarrotDriveRemote;
}

const snap = (hud = {}, overlay = {}, extra = {}) => ({ timestampMs: 1, connectionState: "connected", hudState: hud,
                                                        overlayState: overlay, ...extra });

test("the remote button opens the window that holds every car-control button", () => {
  const stack = html.slice(html.indexOf('<div class="carrot-stage__controls"'), html.indexOf('id="btnStageFullscreen"'));
  const panel = html.slice(html.indexOf('id="driveRemote"'), html.indexOf("</section>", html.indexOf('id="driveRemote"')));
  assert.match(stack, /id="btnDriveRemote"[^>]*aria-controls="driveRemote"/);
  for (const id of ["btnObdLaneLeft", "btnObdHazard", "btnObdLaneRight", "btnObdHighBeamLamp", "btnObdHighBeam",
                    "btnObdReverse", "btnObdReverseBlink"]) {
    assert.ok(!stack.includes(`id="${id}"`), `${id} left the stack`);
    assert.ok(panel.includes(`id="${id}"`), `${id} is in the remote window`);
  }
  assert.match(html, /<script src="\/js\/pages\/drive_remote\.js"><\/script>/);
});

test("speed, gear and what openpilot controls", () => {
  const describe = load();
  const fresh = { dataMs: 100, sdMs: 100 };
  const d = describe(snap({ carState: { vEgo: 20, vEgoCluster: 20.5, gearShifter: "drive" },
                            selfdriveState: { enabled: true }, controlsState: { vCruiseCluster: 90 } },
                          { carControl: { latActive: true, longActive: true } }), null, fresh);
  assert.equal(d.speed, "74");
  assert.equal(d.gear, "D");
  assert.deepEqual(d.op, ["Steering + speed", "on"]);
  assert.equal(d.set, "90 km/h");
  assert.deepEqual(describe(snap({ carState: { vEgo: 0, gearShifter: "park" }, selfdriveState: { enabled: false } }), null, fresh).op,
                   ["Off", "off"]);
  assert.equal(describe(snap({ carState: { vEgo: 0, gearShifter: "reverse" } })).gear, "R");
  assert.equal(describe(snap({ carState: { vEgo: 3 }, selfdriveState: { enabled: false }, controlsState: { vCruiseCluster: 90 } }), null, fresh).set, "-");
  assert.equal(describe(snap({ carState: {}, selfdriveState: { enabled: true }, controlsState: { vCruiseCluster: 255 } }), null, fresh).set, "-");
});

test("the window shows Off only when a set-speed tap would be refused too", () => {
  // Codex review 2026-12-16 round 2 P2-1: an old selfdriveState, or only the compact stream's controlsState.enabled
  const describe = load();
  const offOld = describe(snap({ carState: { vEgo: 20 }, selfdriveState: { enabled: false }, controlsState: { vCruiseCluster: 90 } }),
                          null, { dataMs: 10, sdMs: 4200 });
  assert.deepEqual(offOld.op, ["-", ""]);
  assert.equal(offOld.cruiseState, "");
  const ctlOnly = describe(snap({ carState: { vEgo: 20 }, controlsState: { enabled: false, vCruiseCluster: 90 } }),
                           null, { dataMs: 10, sdMs: 10 });
  assert.deepEqual(ctlOnly.op, ["-", ""]);
  assert.equal(ctlOnly.cruiseState, "");
  const onOld = describe(snap({ carState: { vEgo: 20 }, selfdriveState: { enabled: true }, controlsState: { vCruiseCluster: 90 } }),
                         null, { dataMs: 10, sdMs: 4200 });
  assert.deepEqual([onOld.op, onOld.set, onOld.cruiseSet], [["-", ""], "-", "-"]);
});

test("the lane-change phase and side", () => {
  const describe = load();
  const lane = (st, dir) => describe(snap({}, { lateralPlan: { laneChangeState: st, laneChangeDirection: dir } })).lane;
  assert.deepEqual(lane(0, 0), ["None", "off"]);
  assert.deepEqual(lane(1, 1), ["Waiting, Left", "warn"]);
  assert.deepEqual(lane(2, 2), ["Moving Right", "on"]);
  assert.deepEqual(lane(3, 1), ["Finishing, Left", "on"]);
  assert.deepEqual(describe(snap()).lane, ["-", ""]);
});

test("turn signals: the car's own, the dongle's and the hazards", () => {
  const describe = load();
  assert.deepEqual(describe(snap({ carState: { leftBlinker: true } })).blinker, ["Left", "warn"]);
  assert.deepEqual(describe(snap({ carState: { leftBlinker: true, rightBlinker: true } })).blinker, ["Hazards", "alert"]);
  assert.deepEqual(describe(snap({ carState: { leftBlinker: false } }), { turn: "right", ack: "right", connected: true }, { obdMs: 100 }).blinker,
                   ["Right (comma)", "warn"]);
  assert.deepEqual(describe(snap({ carState: { leftBlinker: false } }), { turn: "hazard", ack: "hazard", connected: true }, { obdMs: 100 }).blinker,
                   ["Hazards", "alert"]);
  assert.deepEqual(describe(snap({ carState: { leftBlinker: false } }), { turn: "right", ack: "right", connected: true }, { obdMs: 60000 }).blinker,
                   ["Off", "off"]);   // an old dongle answer is not shown
  assert.deepEqual(describe(snap({ carState: { leftBlinker: false } }), { turn: "right", ack: null, connected: true }, { obdMs: 100 }).blinker,
                   ["Off", "off"]);   // flashed but refused by the car: nothing lit
});

test("blind spots, battery, dongle and alerts", () => {
  const describe = load();
  assert.deepEqual(describe(snap({ carState: { leftBlindspot: false, rightBlindspot: true } })).bsd, ["Car on the Right", "alert"]);
  assert.deepEqual(describe(snap({ carState: { leftBlindspot: false, rightBlindspot: false } })).bsd, ["None", "off"]);
  assert.equal(describe(snap({ peripheralState: { voltage: 12640 } })).volt, "12.6 V");
  assert.deepEqual(describe(snap(), { connected: true }, { obdMs: 10 }).dongle, ["Connected", "on"]);
  assert.deepEqual(describe(snap(), { connected: false }, { obdMs: 10 }).dongle, ["Not connected", "off"]);
  assert.deepEqual(describe(snap()).dongle, ["-", ""]);
  assert.equal(describe(snap({ selfdriveState: { alertText1: "Take Control", alertText2: "" } })).alert, "Take Control");
});

test("stopped or missing live data is not shown as current", () => {
  const describe = load();
  const live = snap({ carState: { vEgo: 20, gearShifter: "drive", leftBlindspot: false, rightBlindspot: false },
                     selfdriveState: { alertText1: "x", enabled: true }, carControl: { latActive: true, longActive: true },
                     lateralPlan: { laneChangeState: 0 } });
  const old = describe(live, null, { dataMs: 5000 });
  assert.equal(old.speed, "--");
  for (const k of ["op", "lane", "blinker", "bsd"]) assert.deepEqual(old[k], ["-", ""], k);   // not "none" or "on" from then
  assert.equal(old.alert, "");
  assert.deepEqual(old.link, ["disconnected", "Updates stopped"]);
  assert.deepEqual(describe(null).link, ["idle", "Waiting for the car"]);
  assert.deepEqual(describe(live).link, ["connected", "Live"]);
  const nothing = describe(snap({ carState: { vEgo: 20 } }, {}, { connectionState: "connecting" }), null, { dataMs: null });
  assert.equal(nothing.speed, "--");   // nothing received yet: no numbers from an empty state
  assert.deepEqual(nothing.link, ["connecting", "Connecting"]);
});

/* A page with just the remote button and window, enough to open, close and watch the data lease. */
function page() {
  const handlers = { window: {}, document: {} };
  const on = (bag) => (name, fn) => { (bag[name] ||= []).push(fn); };
  const fire = (bag, name, detail) => { for (const fn of bag[name] || []) fn({ detail, key: detail?.key }); };
  const nodes = {};
  const node = (id) => nodes[id] ||= {
    id, hidden: id === "driveRemote", dataset: {}, textContent: "", attrs: {}, listeners: {},
    classList: { set: new Set(), toggle(c, on) { on ? this.set.add(c) : this.set.delete(c); }, contains(c) { return this.set.has(c); } },
    setAttribute(k, v) { this.attrs[k] = v; },
    addEventListener(name, fn) { (this.listeners[name] ||= []).push(fn); },
    click() { for (const fn of this.listeners.click || []) fn({}); },
    querySelectorAll: () => [],
  };
  const leases = [];
  const window = {
    addEventListener: on(handlers.window),
    dispatchEvent: () => true,
    CarrotDriveDataActivity: {
      acquire(request) {
        const lease = { request, released: false, release() { this.released = true; return true; } };
        leases.push(lease);
        return lease;
      },
    },
  };
  const document = { hidden: false, getElementById: node, addEventListener: on(handlers.document) };
  class CustomEvent { constructor(type, init) { this.type = type; this.detail = init?.detail; } }
  const context = vm.createContext({ window, document, CustomEvent, setTimeout, clearTimeout, setInterval: () => 1,
                                     clearInterval: () => {}, performance: { now: () => 0 } });
  vm.runInContext(source, context);
  return { node, leases, document, fireWindow: (n, d) => fire(handlers.window, n, d), fireDoc: (n, d) => fire(handlers.document, n, d) };
}

test("the window holds a drive-data lease only while it is open and showing", () => {
  const p = page();
  const btn = p.node("btnDriveRemote");
  const panel = p.node("driveRemote");
  btn.click();
  assert.equal(panel.hidden, false);
  assert.equal(btn.attrs["aria-expanded"], "true");
  assert.equal(p.leases.length, 1);
  assert.equal(p.leases[0].request.hud && p.leases[0].request.overlay, true);
  p.document.hidden = true;
  p.fireDoc("visibilitychange");
  assert.equal(p.leases[0].released, true);   // a hidden tab streams nothing
  assert.equal(panel.hidden, false);
  p.document.hidden = false;
  p.fireDoc("visibilitychange");
  assert.equal(p.leases.length, 2);
  p.fireDoc("keydown", { key: "Escape" });
  assert.equal(panel.hidden, true);
  assert.equal(p.leases[1].released, true);
  btn.click();
  p.fireWindow("carrot:pagechange", { page: "settings" });   // leaving the drive page closes it
  assert.equal(panel.hidden, true);
  assert.equal(p.leases[2].released, true);
  p.node("driveRemoteClose").click();
  assert.equal(p.leases.length, 3);
});

test("the cruise set-speed buttons sit in the remote window, first, around the set speed", () => {
  const panel = html.slice(html.indexOf('id="driveRemote"'), html.indexOf("</section>", html.indexOf('id="driveRemote"')));
  const at = (needle) => panel.indexOf(needle);
  assert.ok(at('id="driveRemoteCruise"') > 0 && at('id="driveRemoteCruise"') < at('id="btnObdLaneLeft"'));
  assert.ok(at('id="btnCruiseDown"') < at('id="driveRemoteCruiseSet"') && at('id="driveRemoteCruiseSet"') < at('id="btnCruiseUp"'));
  assert.match(panel, /id="btnCruiseDown"[^>]*data-dir="down"/);
  assert.match(panel, /id="btnCruiseUp"[^>]*data-dir="up"/);
  assert.doesNotMatch(panel, /id="btnCruise(Down|Up)"[^>]*\shidden/);   // always there, no setting
});

test("the set-speed buttons' state and the set speed between them", () => {
  const describe = load();
  const fresh = { dataMs: 100, sdMs: 100 };
  const engaged = snap({ selfdriveState: { enabled: true }, controlsState: { vCruiseCluster: 87.6 } });
  assert.equal(describe(engaged, null, fresh).cruiseState, "on");
  assert.equal(describe(engaged, null, fresh).cruiseSet, "88");
  const off = describe(snap({ selfdriveState: { enabled: false }, controlsState: { vCruiseCluster: 90 } }), null, fresh);
  assert.equal(off.cruiseState, "off");
  assert.equal(off.cruiseSet, "-");
  assert.equal(describe(snap({ carState: { vEgo: 3 } }), null, fresh).cruiseState, "");   // not known: a tap still goes
  assert.equal(describe(engaged, null, { dataMs: 100, sdMs: 4000 }).cruiseState, "");    // selfdriveState itself is old
  assert.equal(describe(engaged, null, { dataMs: 100 }).cruiseState, "");                // its age unknown
  const stale = describe(engaged, null, { dataMs: 4000, sdMs: 100 });                    // updates stopped
  assert.equal(stale.cruiseState, "");
  assert.equal(stale.cruiseSet, "-");
  assert.equal(describe(null).cruiseState, "");
});

test("engagement is judged on selfdriveState and its own receipt time only", () => {
  const { engagedState, serviceAge } = helpers();
  const on = snap({ selfdriveState: { enabled: true } });
  assert.equal(engagedState(on, 100), "on");
  assert.equal(engagedState(snap({ selfdriveState: { enabled: false } }), 100), "off");
  assert.equal(engagedState(on, 3001), "");                    // older than the stale limit
  assert.equal(engagedState(on, null), "");
  assert.equal(engagedState(snap({ controlsState: { enabled: false } }), 100), "");   // compact placeholder: ignored
  assert.equal(engagedState(snap({ selfdriveState: {} }), 100), "");
  // its own receipt first; else the live runtime poll that carries it; nothing on an unknown clock
  assert.equal(serviceAge({ receivedAtMonotonic: { selfdriveState: 900, liveRuntime: 990, carState: 999 } }, 1000,
                          "selfdriveState"), 100);
  assert.equal(serviceAge({ receivedAtMonotonic: { liveRuntime: 990, carState: 999 } }, 1000, "selfdriveState"), 10);
  assert.equal(serviceAge({ receivedAtMonotonic: { carState: 999 } }, 1000, "selfdriveState"), null);
  assert.equal(serviceAge({ receivedAtMonotonic: { selfdriveState: 900 } }, null, "selfdriveState"), null);
});

test("the remote window shows the unit of its set speed", () => {
  const panel = html.slice(html.indexOf('id="driveRemoteCruise"'), html.indexOf('id="btnCruiseUp"'));
  assert.match(panel, /<output id="driveRemoteCruiseSet"[^>]*>-<\/output><small>km\/h<\/small>/);
});
