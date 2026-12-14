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
function page() {
  const buttons = Object.fromEntries(
    ["btnObdHighBeamLamp", "btnObdHighBeam", "btnObdReverse", "btnObdReverseBlink"].map((id) => [id, fakeButton(id)]));
  const gets = [];
  const posts = [];
  const timers = [];
  const context = vm.createContext({
    document: { hidden: false, getElementById: (id) => buttons[id] || null, addEventListener() {} },
    window: { addEventListener() {} },
    navigator: {},
    getUIText: (_k, fallback) => fallback,
    showAppToast() {},
    bulkGet: async () => ({ ObdHighBeamButton: 1, ObdReverseButton: 1 }),
    getJson: (url) => { const d = deferred(); gets.push({ url, ...d }); return d.promise; },
    postJson: (url, body) => { const d = deferred(); posts.push({ url, body, ...d }); return d.promise; },
    setTimeout: (fn) => { timers.push(fn); return timers.length; },
    clearTimeout() {},
    setInterval() {},
  });
  vm.runInContext(source, context);
  return { buttons, gets, posts, timers };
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
