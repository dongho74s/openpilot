import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/obd_lamps.js", import.meta.url), "utf8");

function deferred() {
  let resolve;
  const promise = new Promise((r) => { resolve = r; });
  return { promise, resolve };
}

function fakeButton(id) {
  const classes = new Set();
  return {
    id, hidden: true, title: "", offsetWidth: 56, attrs: {}, handlers: {},
    classList: {
      add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c),
      toggle: (c, on) => (on ? classes.add(c) : classes.delete(c)),
    },
    setAttribute(k, v) { this.attrs[k] = v; },
    getAttribute(k) { return this.attrs[k]; },
    addEventListener(type, fn) { this.handlers[type] = fn; },
    click() { this.handlers.click(); },
  };
}

/* The drive-screen lamp buttons with a fake page: GET and POST answers are released by the test, in any order. */
function page(settings = { ObdHighBeamButton: 1, ObdReverseButton: 1 }) {
  const buttons = Object.fromEntries(
    ["btnObdHighBeamLamp", "btnObdHighBeam", "btnObdReverse", "btnObdReverseBlink"].map((id) => [id, fakeButton(id)]));
  const gets = [];
  const posts = [];
  const timers = [];
  const listeners = [];
  const context = vm.createContext({
    document: { hidden: false, getElementById: (id) => buttons[id] || null, addEventListener() {} },
    window: { addEventListener: (type, fn) => listeners.push({ type, fn }) },
    navigator: {},
    getUIText: (_k, fallback) => fallback,
    showAppToast() {},
    bulkGet: async (names) => Object.fromEntries(names.filter((n) => n in settings).map((n) => [n, settings[n]])),
    getJson: (url) => { const d = deferred(); gets.push({ url, ...d }); return d.promise; },
    postJson: (url, body) => { const d = deferred(); posts.push({ url, body, ...d }); return d.promise; },
    setTimeout: (fn) => { timers.push(fn); return timers.length; },
    clearTimeout() {},
    setInterval() {},
  });
  vm.runInContext(source, context);
  const paramchange = (name, value) => listeners
    .filter((l) => l.type === "carrot:paramchange").forEach((l) => l.fn({ detail: { name, value } }));
  return { buttons, gets, posts, timers, paramchange };
}

const tick = () => new Promise((r) => setImmediate(r));
const LAMP = "/api/obd/high_beam/lamp";
const answer = (on, lit = on) => ({ ok: true, button: true, on, lit, blinking: false, connected: true });

for (const [id, api] of [["btnObdHighBeamLamp", LAMP], ["btnObdReverse", "/api/obd/reverse_lamp"]]) {
  test(`${id}: a late poll answer after the press is ignored, so the next press switches off`, async () => {
    const { buttons, gets, posts, timers } = page();
    const btn = buttons[id];
    gets.find((g) => g.url === api).resolve(answer(false));
    await tick();
    // the next poll starts (timer fires) and stays in flight
    const n = gets.length;
    timers.forEach((fn) => fn());
    await tick();
    const poll = gets.slice(n).find((g) => g.url === api);
    assert.ok(poll, "a poll is in flight");
    btn.click();                                   // on
    posts[0].resolve(answer(true));
    await tick();
    poll.resolve(answer(false));                   // the stale off arrives after the press went through
    await tick();
    assert.equal(btn.getAttribute("aria-pressed"), "true");
    btn.click();                                   // off
    assert.deepEqual(JSON.parse(JSON.stringify(posts.map((p) => p.body))), [{ on: true }, { on: false }]);
  });

  test(`${id}: a stale poll answer arriving before the press's own answer is ignored`, async () => {
    const { buttons, gets, posts, timers } = page();
    const btn = buttons[id];
    gets.find((g) => g.url === api).resolve(answer(false));
    await tick();
    const n = gets.length;
    timers.forEach((fn) => fn());
    await tick();
    const poll = gets.slice(n).find((g) => g.url === api);
    btn.click();                                   // on, still in flight
    poll.resolve(answer(false));
    await tick();
    posts[0].resolve(answer(true));
    await tick();
    btn.click();                                   // off
    assert.deepEqual(JSON.parse(JSON.stringify(posts.map((p) => p.body))), [{ on: true }, { on: false }]);
  });
}

test("the five-flash buttons post one press and ignore presses while flashing", async () => {
  const { buttons, posts } = page();
  for (const [id, url] of [["btnObdHighBeam", "/api/obd/high_beam"], ["btnObdReverseBlink", "/api/obd/reverse_lamp/blink"]]) {
    const before = posts.length;
    buttons[id].handlers.click();
    buttons[id].handlers.click();
    await tick();
    assert.deepEqual(posts.slice(before).map((p) => p.url), [url]);
    assert.ok(buttons[id].classList.contains("is-firing"));
  }
});

test("the five-flash buttons show with their setting on, and the master switch unknown reads as on", async () => {
  const { buttons } = page();
  await tick();
  assert.equal(buttons.btnObdHighBeam.hidden, false);
  assert.equal(buttons.btnObdReverseBlink.hidden, false);
});

test("the five-flash buttons stay hidden while the OBD control master switch is off", async () => {
  const { buttons } = page({ ObdHighBeamButton: 1, ObdReverseButton: 1, ObdControl: 0 });
  await tick();
  assert.equal(buttons.btnObdHighBeam.hidden, true);
  assert.equal(buttons.btnObdReverseBlink.hidden, true);
});

test("switching the master switch off hides every lamp button at once", async () => {
  const { buttons, gets, paramchange } = page({ ObdHighBeamButton: 1, ObdReverseButton: 1, ObdControl: 1 });
  gets.forEach((g) => g.resolve(answer(false)));
  await tick();
  assert.ok(Object.values(buttons).every((b) => b.hidden === false));
  paramchange("ObdControl", 0);
  assert.ok(Object.values(buttons).every((b) => b.hidden === true));
});

test("switching the master switch back on asks the server again before showing the held-lamp buttons", async () => {
  const { buttons, gets, paramchange } = page({ ObdHighBeamButton: 1, ObdReverseButton: 1, ObdControl: 1 });
  gets.forEach((g) => g.resolve(answer(false)));
  await tick();
  paramchange("ObdControl", 0);
  const n = gets.length;
  paramchange("ObdControl", 1);
  assert.equal(buttons.btnObdHighBeamLamp.hidden, true);   // still hidden until the server answers
  const again = gets.slice(n).find((g) => g.url === LAMP);
  assert.ok(again, "a fresh GET went out");
  again.resolve(answer(false));
  await tick();
  assert.equal(buttons.btnObdHighBeamLamp.hidden, false);
});
