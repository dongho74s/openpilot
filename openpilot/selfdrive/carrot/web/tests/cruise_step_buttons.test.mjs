import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/obd_lamps.js", import.meta.url), "utf8");

function deferred() {
  let resolve;
  let reject;
  const promise = new Promise((res, rej) => { resolve = res; reject = rej; });
  return { promise, resolve, reject };
}

function fakeButton(id, dir) {
  const classes = new Set();
  return {
    id, hidden: false, title: "", offsetWidth: 56, attrs: {}, handlers: {}, dataset: { dir },
    classList: {
      add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c),
      toggle: (c, on) => (on ? classes.add(c) : classes.delete(c)),
    },
    setAttribute(k, v) { this.attrs[k] = v; },
    getAttribute(k) { return this.attrs[k]; },
    addEventListener(type, fn) { this.handlers[type] = fn; },
  };
}

/* Only the set-speed buttons and their group on a fake page; GET and POST answers are released by the test. */
function page(state = "", engagement = undefined, shownText = "83") {
  const nodes = {
    btnCruiseDown: fakeButton("btnCruiseDown", "down"),
    btnCruiseUp: fakeButton("btnCruiseUp", "up"),
    driveRemoteCruise: { dataset: { state } },
    driveRemoteCruiseSet: { textContent: shownText },
  };
  const gets = [];
  const posts = [];
  const toasts = [];
  const clock = { t: 1000 };
  const context = vm.createContext({
    document: { hidden: false, getElementById: (id) => nodes[id] || null, addEventListener() {} },
    window: { addEventListener() {}, CarrotDriveRemote: engagement === undefined ? undefined : { engagement } },
    navigator: {},
    Date: { now: () => clock.t },
    getUIText: (_k, fallback) => fallback,
    showAppToast: (message) => toasts.push(message),
    bulkGet: async () => ({}),
    getJson: (url) => { const d = deferred(); gets.push({ url, ...d }); return d.promise; },
    postJson: (url, body) => { const d = deferred(); posts.push({ url, body, ...d }); return d.promise; },
    setTimeout: () => 0,
    clearTimeout() {},
    setInterval() {},
  });
  vm.runInContext(source, context);
  return { nodes, gets, posts, toasts, clock };
}

const tick = () => new Promise((r) => setImmediate(r));
const API = "/api/cruise/speed_step";
const plain = (v) => JSON.parse(JSON.stringify(v));

test("the buttons are labelled and start enabled", () => {
  const { nodes } = page();
  assert.equal(nodes.btnCruiseUp.attrs["aria-label"], "Raise the set speed by 5");
  assert.equal(nodes.btnCruiseDown.attrs["aria-label"], "Lower the set speed by 5");
  assert.equal(nodes.btnCruiseUp.attrs["aria-disabled"], "false");
  assert.equal(page("off").nodes.btnCruiseUp.attrs["aria-disabled"], "true");
});

test("a tap reads the device clock once, then posts its direction, tap time and number", async () => {
  const { nodes, gets, posts, clock } = page("on");
  nodes.btnCruiseUp.handlers.click();
  await tick();
  assert.deepEqual(gets.map((g) => g.url), [API]);            // no clock yet: read it first
  assert.equal(posts.length, 0);
  clock.t += 40;                                              // the answer arrives 40 ms after the tap
  gets[0].resolve({ ok: true, mono: 77.0 });
  await tick();
  // the device said 77.0 when its answer was made, at most 40 ms after the tap: the tap is placed no later than 76.96
  assert.equal(posts.length, 1);
  assert.equal(posts[0].url, API);
  assert.equal(posts[0].body.dir, "up");
  assert.ok(Math.abs(posts[0].body.press_mono - 76.96) < 1e-9);
  assert.equal(posts[0].body.seq, 1);
  assert.equal(posts[0].body.shown, 83);                      // the set speed the window showed
  assert.ok(nodes.btnCruiseUp.classList.contains("is-firing"));
  posts[0].resolve({ ok: true });
  await tick();
  assert.ok(!nodes.btnCruiseUp.classList.contains("is-firing"));
  clock.t += 500;
  nodes.btnCruiseDown.handlers.click();                       // the clock reading is reused: no second GET
  await tick();
  assert.equal(gets.length, 1);
  assert.deepEqual(plain([posts[1].body.dir, posts[1].body.seq, posts[1].body.page]),
    ["down", 2, posts[0].body.page]);
  assert.ok(Math.abs(posts[1].body.press_mono - 77.5) < 1e-9);
});

test("while openpilot is known to be off a tap sends nothing and says why", async () => {
  const { nodes, gets, posts, toasts } = page("off");
  nodes.btnCruiseUp.handlers.click();
  await tick();
  assert.equal(gets.length + posts.length, 0);
  assert.deepEqual(toasts, ["The set speed changes only while openpilot is on"]);
  assert.ok(nodes.btnCruiseUp.classList.contains("is-error"));
});

test("a refused press says why; one outranked by a newer tap says nothing", async () => {
  const { nodes, gets, posts, toasts } = page("");
  nodes.btnCruiseDown.handlers.click();
  await tick();
  gets[0].resolve({ ok: true, mono: 10.0 });
  await tick();
  const late = new Error("late");
  late.errorCode = "cruise_step_late";
  posts[0].reject(late);
  await tick();
  assert.deepEqual(toasts, ["The press reached the car too late and was dropped. Press again"]);
  nodes.btnCruiseDown.handlers.click();
  await tick();
  const stale = new Error("stale");
  stale.errorCode = "cruise_step_stale";
  posts[1].reject(stale);
  await tick();
  assert.equal(toasts.length, 1);
  nodes.btnCruiseUp.handlers.click();
  await tick();
  posts[2].reject(new Error("boom"));
  await tick();
  assert.equal(toasts[1], "Could not change the set speed: boom");
});

test("a tap is refused if either the window shows Off or the newest live state says off", async () => {
  // Codex review 2026-12-16 round 3 A-4: never sent while Off is on screen, nor after an off not drawn yet
  let now = "off";
  const stale = page("on", () => now);
  stale.nodes.btnCruiseUp.handlers.click();
  await tick();
  assert.equal(stale.gets.length + stale.posts.length, 0);
  assert.equal(stale.toasts.length, 1);
  now = "on";
  const drawnOff = page("off", () => now);   // engaged since, but Off still on screen until the next redraw
  drawnOff.nodes.btnCruiseDown.handlers.click();
  await tick();
  assert.equal(drawnOff.gets.length + drawnOff.posts.length, 0);
  now = "";
  const unknown = page("", () => now);       // unknown on both: it goes, the car decides
  unknown.nodes.btnCruiseUp.handlers.click();
  await tick();
  assert.equal(unknown.gets.length, 1);
});

test("the shown set speed goes along only when the window shows a number", async () => {
  for (const [text, want] of [["83", 83], ["-", null], ["", null], ["1234", null]]) {
    const { nodes, gets, posts } = page("on", undefined, text);
    nodes.btnCruiseUp.handlers.click();
    await tick();
    gets[0].resolve({ ok: true, mono: 5.0 });
    await tick();
    assert.equal(posts[0].body.shown, want, text);
  }
});
