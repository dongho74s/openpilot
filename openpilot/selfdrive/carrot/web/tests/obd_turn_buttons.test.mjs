import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const source = await readFile(new URL("../js/pages/obd_lamps.js", import.meta.url), "utf8");
const html = await readFile(new URL("../index.html", import.meta.url), "utf8");

function deferred() {
  let resolve;
  let reject;
  const promise = new Promise((res, rej) => { resolve = res; reject = rej; });
  return { promise, resolve, reject };
}

function fakeButton(id, side) {
  const classes = new Set();
  return {
    id, hidden: true, title: "", offsetWidth: 56, attrs: {}, handlers: {}, dataset: side ? { side } : {},
    classList: {
      add: (c) => classes.add(c), remove: (c) => classes.delete(c), contains: (c) => classes.has(c),
      toggle: (c, on) => (on ? classes.add(c) : classes.delete(c)),
    },
    setAttribute(k, v) { this.attrs[k] = v; },
    getAttribute(k) { return this.attrs[k]; },
    addEventListener(type, fn) { this.handlers[type] = fn; },
  };
}

/* Only the lane-change and hazard buttons on a fake page; GET and POST answers are released by the test. */
function page() {
  const buttons = {
    btnObdLaneLeft: fakeButton("btnObdLaneLeft", "left"),
    btnObdHazard: fakeButton("btnObdHazard"),
    btnObdLaneRight: fakeButton("btnObdLaneRight", "right"),
  };
  const gets = [];
  const posts = [];
  const timers = [];
  const toasts = [];
  const clock = { t: 1000 };
  const context = vm.createContext({
    document: { hidden: false, getElementById: (id) => buttons[id] || null, addEventListener() {} },
    window: { addEventListener() {} },
    navigator: {},
    Date: { now: () => clock.t },
    getUIText: (_k, fallback) => fallback,
    showAppToast: (message) => toasts.push(message),
    bulkGet: async () => ({}),
    getJson: (url) => { const d = deferred(); gets.push({ url, ...d }); return d.promise; },
    postJson: (url, body) => { const d = deferred(); posts.push({ url, body, ...d }); return d.promise; },
    setTimeout: (fn, ms) => { timers.push({ fn, ms }); return timers.length; },
    clearTimeout() {},
    setInterval() {},
  });
  vm.runInContext(source, context);
  return { buttons, gets, posts, timers, toasts, clock };
}

const tick = () => new Promise((r) => setImmediate(r));
const HAZARD = "/api/obd/hazard";
const TIMEOUT_MS = 6000;   // obd_lamps.js REQUEST_TIMEOUT_MS
// the dongle flashes `turn` and the BCM answered it (ack); mono: the device clock when the answer was made
const state = (turn = null, extra = {}) => ({ ok: true, button: true, on: false, lit: turn === "hazard", turn, ack: turn,
                                               flash: !!turn, connected: true, mono: 77.0, ...extra });

async function answerPolls(gets, answer) {
  for (const g of gets.splice(0)) g.resolve(answer);
  await tick();
}

/* The next poll: fire the timers due (not the request timeouts), then answer every GET in flight. */
async function poll(p, answer) {
  const due = p.timers.filter((t) => t.ms !== TIMEOUT_MS);
  p.timers.splice(0, p.timers.length, ...p.timers.filter((t) => t.ms === TIMEOUT_MS));
  for (const t of due) t.fn();
  await tick();
  await answerPolls(p.gets, answer);
}

/* Every request still waiting for its answer gives up. */
async function expire(p) {
  const due = p.timers.filter((t) => t.ms === TIMEOUT_MS);
  p.timers.splice(0, p.timers.length, ...p.timers.filter((t) => t.ms !== TIMEOUT_MS));
  for (const t of due) t.fn();
  await tick();
}

const plain = (v) => JSON.parse(JSON.stringify(v));

test("the three buttons are in the drive screen's control stack, in order", () => {
  const ids = ["btnObdLaneLeft", "btnObdHazard", "btnObdLaneRight", "btnObdHighBeamLamp"].map((id) => html.indexOf(`id="${id}"`));
  assert.ok(ids.every((i) => i > 0) && ids[0] < ids[1] && ids[1] < ids[2] && ids[2] < ids[3]);
  assert.match(html, /id="btnObdLaneLeft"[^>]*data-side="left"/);
  assert.match(html, /id="btnObdLaneRight"[^>]*data-side="right"/);
});

test("the buttons show with the setting on and stay hidden with it off", async () => {
  const on = page();
  await answerPolls(on.gets, state());
  assert.ok(Object.values(on.buttons).every((b) => b.hidden === false));
  const off = page();
  await answerPolls(off.gets, { ...state(), button: false });
  assert.ok(Object.values(off.buttons).every((b) => b.hidden === true));
});

test("a lane press posts its side and blinks while the dongle flashes that side", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state());
  clock.t += 250;
  buttons.btnObdLaneLeft.handlers.click();
  await tick();
  // the tap 0.25 s after the device said 77.0: 77.25 on its clock
  const sent = plain(posts.map((p) => [p.url, p.body]));
  assert.equal(sent.length, 1);
  assert.equal(sent[0][0], "/api/obd/lane_change");
  assert.equal(sent[0][1].side, "left");
  assert.equal(sent[0][1].press_mono, 77.25);
  assert.ok(typeof sent[0][1].page === "string" && sent[0][1].seq === 1);
  assert.ok(buttons.btnObdLaneLeft.classList.contains("is-firing"));
  posts[0].resolve({ ok: true });
  await tick();
  clock.t += 400;
  await poll(p, state("left", { ack: null }));   // flashed, the BCM has not answered: not lit yet
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-on"));
  assert.ok(buttons.btnObdLaneLeft.classList.contains("is-firing"));
  clock.t += 400;
  await poll(p, state("left"));
  assert.ok(buttons.btnObdLaneLeft.classList.contains("is-on"));
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-firing"));
  assert.ok(!buttons.btnObdLaneRight.classList.contains("is-on"));
  clock.t += 5000;
  await poll(p, state(null));                 // the change is over
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-on"));
  assert.deepEqual(toasts, []);
});

test("a press nothing came of says so once, after the server took it", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state());
  buttons.btnObdLaneRight.handlers.click();
  await tick();
  clock.t += 2000;
  await poll(p, state());                      // the POST is still in flight: not judged yet
  assert.deepEqual(toasts, []);
  posts[0].resolve({ ok: true });
  await tick();
  clock.t += 1000;
  await poll(p, state());
  assert.deepEqual(toasts, []);
  clock.t += 1000;
  await poll(p, state("right", { ack: null }));   // flashed but never answered: no change either
  assert.deepEqual(toasts, []);
  clock.t += 600;
  await poll(p, state());
  assert.equal(toasts.length, 1);
  assert.ok(!buttons.btnObdLaneRight.classList.contains("is-firing"));
  clock.t += 700;
  await poll(p, state());
  assert.equal(toasts.length, 1);
});

test("a refused press shakes and shows the server's reason", async () => {
  const { buttons, gets, posts, toasts } = page();
  await answerPolls(gets, state());
  buttons.btnObdLaneLeft.handlers.click();
  await tick();
  const err = new Error("x");
  err.errorCode = "obd_lane_change_no_hold";
  posts[0].reject(err);
  await tick();
  assert.ok(buttons.btnObdLaneLeft.classList.contains("is-error"));
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-firing"));
  assert.match(toasts[0], /Keep the turn signal on during lane changes/);
});

test("the hazard button switches the hazards and blinks while they flash", async () => {
  const { buttons, gets, posts } = page();
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  const post = posts.find((p) => p.url === HAZARD);
  const body = plain(post.body);
  assert.equal(body.on, true);
  assert.ok(typeof body.page === "string" && body.page && body.seq === 1);
  post.resolve(state("hazard", { on: true }));
  await tick();
  assert.ok(btn.classList.contains("is-on"));
  assert.equal(btn.getAttribute("aria-pressed"), "true");
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-on"));   // the lane buttons do not light for the hazards
});


test("the press time is the device clock's, read before the tap when there is a recent reading", async () => {
  const p = page();
  const { buttons, gets, posts, clock } = p;
  await answerPolls(gets, state(null, { mono: 50.0 }));     // read at local 1000 ms: offset 49.0 s
  clock.t += 3000;
  await poll(p, state(null, { mono: 52.5 }));               // a slower answer: offset 48.5 s, never ahead, not used
  clock.t += 1000;
  buttons.btnObdLaneRight.handlers.click();
  await tick();
  assert.equal(plain(posts[0].body).press_mono, 49.0 + 5.0);
});

test("with no recent reading of the device clock a press reads it first", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state(null, { mono: 10.0 }));
  clock.t += 31000;                                         // the reading is too old to use
  buttons.btnObdLaneLeft.handlers.click();
  await tick();
  await tick();
  assert.equal(posts.length, 0);
  clock.t += 200;                                           // its answer comes back 0.2 s after the tap
  await answerPolls(gets, state(null, { mono: 500.0 }));
  assert.equal(posts.length, 1);
  assert.equal(plain(posts[0].body).press_mono, 500.0 - 0.2);   // still not later than the tap
  assert.deepEqual(toasts, []);
});

test("a press whose clock reading or request gets no answer frees the button and says so", async () => {
  const p = page();
  const { buttons, gets, posts, toasts } = p;
  await answerPolls(gets, state());
  buttons.btnObdLaneLeft.handlers.click();
  await tick();
  assert.equal(posts.length, 1);
  await expire(p);
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-firing"));
  assert.ok(buttons.btnObdLaneLeft.classList.contains("is-error"));
  assert.match(toasts[0], /No answer from the car/);
  const q = page();                                         // never read the clock, and the read stalls too
  q.buttons.btnObdLaneRight.handlers.click();
  await tick();
  await expire(q);
  assert.equal(q.posts.length, 0);
  assert.match(q.toasts[0], /No answer from the car/);
});

test("a late or hazard-time press shows the server's reason", async () => {
  for (const [code, text] of [["obd_lane_change_late", /too late/], ["obd_lane_change_hazard", /hazards are on/]]) {
    const { buttons, gets, posts, toasts } = page();
    await answerPolls(gets, state());
    buttons.btnObdLaneRight.handlers.click();
    await tick();
    const err = new Error("x");
    err.errorCode = code;
    posts[0].reject(err);
    await tick();
    assert.match(toasts[0], text);
  }
});

test("hazards OFF goes out at once while an ON is stalled, and the late ON's refusal is quiet", async () => {
  const p = page();
  const { buttons, gets, posts, toasts } = p;
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();                                     // ON, stalled on a slow connection
  await tick();
  btn.handlers.click();                                     // OFF right after
  await tick();
  const sent = posts.filter((x) => x.url === HAZARD);
  assert.equal(sent.length, 2);
  const [on, off] = sent.map((x) => plain(x.body));
  assert.equal(on.on, true);
  assert.equal(off.on, false);
  assert.equal(on.page, off.page);
  assert.ok(off.seq > on.seq);
  sent[1].resolve(state(null, { on: false }));
  await tick();
  assert.equal(btn.getAttribute("aria-pressed"), "false");
  const stale = new Error("x");
  stale.errorCode = "obd_hazard_stale";
  sent[0].reject(stale);                                    // the ON landed late and the server dropped it
  await tick();
  assert.equal(btn.getAttribute("aria-pressed"), "false");
  assert.deepEqual(toasts, []);
  assert.ok(!btn.classList.contains("is-error"));
});

test("an older hazard answer never overrides a newer press", async () => {
  const p = page();
  const { buttons, gets, posts } = p;
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  btn.handlers.click();
  await tick();
  const sent = posts.filter((x) => x.url === HAZARD);
  sent[1].resolve(state(null, { on: false }));
  await tick();
  sent[0].resolve(state("hazard", { on: true }));           // the ON's answer arrives after the OFF's
  await tick();
  assert.equal(btn.getAttribute("aria-pressed"), "false");
  assert.ok(!btn.classList.contains("is-on"));
});

test("the hazard button lights only once the BCM answers the hazard turn-on", async () => {
  const { buttons, gets, posts } = page();
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  posts.find((x) => x.url === HAZARD).resolve(state("hazard", { on: true, lit: false, ack: null }));
  await tick();
  assert.ok(!btn.classList.contains("is-on") && btn.classList.contains("is-pending"));
});

test("the press time is the click event's own, when the page handles it late", async () => {
  const p = page();
  const { buttons, gets, posts, clock } = p;
  await answerPolls(gets, state(null, { mono: 77.0 }));     // read at local 1000 ms
  clock.t = 2900;                                           // the handler runs 1.8 s after the tap
  buttons.btnObdLaneLeft.handlers.click({ timeStamp: 1100 });
  await tick();
  assert.equal(plain(posts[0].body).press_mono, 77.1);      // the tap's time, so the server sees its real age
});

test("a poll sent before the press is not taken as the press's outcome", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state());
  for (const t of p.timers.splice(0)) t.fn();                // a poll goes out ...
  await tick();
  const early = gets.splice(0);
  clock.t += 100;
  buttons.btnObdLaneRight.handlers.click();                 // ... then the press
  await tick();
  posts[0].resolve({ ok: true });
  await tick();
  clock.t += 2700;
  for (const g of early) g.resolve(state());                // the early poll answers late: no verdict from it
  await tick();
  assert.deepEqual(toasts, []);
  await poll(p, state("right"));                            // a poll sent after it sees the answered flash
  assert.ok(buttons.btnObdLaneRight.classList.contains("is-on"));
  assert.deepEqual(toasts, []);
});

test("a lane press a newer one took over is dropped quietly", async () => {
  const { buttons, gets, posts, toasts } = page();
  await answerPolls(gets, state());
  buttons.btnObdLaneLeft.handlers.click();
  await tick();
  const err = new Error("x");
  err.errorCode = "obd_lane_change_stale";
  posts[0].reject(err);
  await tick();
  assert.deepEqual(toasts, []);
  assert.ok(!buttons.btnObdLaneLeft.classList.contains("is-error"));
});

test("a hazard ON carries its press time; one with no answer stays shown as asked", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state(null, { mono: 40.0 }));
  clock.t += 500;
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  const on = posts.filter((x) => x.url === HAZARD);
  assert.equal(plain(on[0].body).press_mono, 40.5);
  await expire(p);                                          // no answer: it may still have landed
  assert.equal(btn.getAttribute("aria-pressed"), "true");
  assert.match(toasts[0], /No answer from the car/);
  btn.handlers.click();                                     // so the next press asks for OFF
  await tick();
  const off = plain(posts.filter((x) => x.url === HAZARD)[1].body);
  assert.equal(off.on, false);
  assert.equal(off.press_mono, undefined);
});

test("a click handled a minute late keeps its own time, so the server sees its age", async () => {
  const p = page();
  const { buttons, gets, posts, clock } = p;
  await answerPolls(gets, state(null, { mono: 77.0 }));     // read at local 1000 ms
  clock.t = 61000;
  buttons.btnObdLaneLeft.handlers.click({ timeStamp: 1000 });
  await tick();
  assert.equal(plain(posts[0].body).press_mono, 77.0);
});

test("a poll answered in the same millisecond as the press is not its outcome", async () => {
  const p = page();
  const { buttons, gets, posts, toasts, clock } = p;
  await answerPolls(gets, state());
  for (const t of p.timers.splice(0)) t.fn();                // a poll goes out, the press is answered at the same time
  await tick();
  const early = gets.splice(0);
  buttons.btnObdLaneRight.handlers.click();
  await tick();
  posts[0].resolve({ ok: true });
  await tick();
  clock.t += 2700;
  for (const g of early) g.resolve(state());
  await tick();
  assert.deepEqual(toasts, []);
});

test("a hazard press lost on the network stays shown as asked", async () => {
  const p = page();
  const { buttons, gets, posts } = p;
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  posts.find((x) => x.url === HAZARD).reject(new TypeError("Failed to fetch"));   // no answer from the server
  await tick();
  assert.equal(btn.getAttribute("aria-pressed"), "true");
  btn.handlers.click();
  await tick();
  assert.equal(plain(posts.filter((x) => x.url === HAZARD)[1].body).on, false);
});

test("a hazard press refused by the server goes back", async () => {
  const { buttons, gets, posts } = page();
  await answerPolls(gets, state());
  const btn = buttons.btnObdHazard;
  btn.handlers.click();
  await tick();
  const err = new Error("x");
  err.status = 409;
  err.errorCode = "obd_turn_offroad";
  posts.find((x) => x.url === HAZARD).reject(err);
  await tick();
  assert.equal(btn.getAttribute("aria-pressed"), "false");
});
