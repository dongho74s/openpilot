import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";

import {
  createTapDetector,
  PSEUDO_FULLSCREEN_CLASS,
  ROOT_FULLSCREEN_CLASS,
  enterSlotFullscreen,
  exitSlotFullscreen,
  isSlotFullscreen,
  syncDriveFullscreenButtons,
  toggleSlotFullscreen,
} from "../src/features/drive/core/fullscreen.js";

function classList() {
  const set = new Set();
  return { add: (c) => set.add(c), remove: (c) => set.delete(c), contains: (c) => set.has(c) };
}

function fixture({ request } = {}) {
  const events = [];
  const doc = { fullscreenElement: null, documentElement: { classList: classList() } };
  const slot = { classList: classList(), ownerDocument: doc, closest: () => slot };
  if (request) slot.requestFullscreen = request(doc, slot);
  const button = { dataset: {}, attrs: {}, title: "", innerHTML: "", setAttribute(k, v) { this.attrs[k] = v; }, closest: () => slot };
  doc.querySelector = (sel) => (sel === `.${PSEUDO_FULLSCREEN_CLASS}` && slot.classList.contains(PSEUDO_FULLSCREEN_CLASS) ? slot : null);
  doc.querySelectorAll = () => [button];
  doc.exitFullscreen = async () => { doc.fullscreenElement = null; };
  const target = { document: doc, Event, CustomEvent, dispatchEvent: (e) => events.push(e.type),
    getUIText: (key, fallback) => ({ fullscreen: "전체화면", fullscreen_exit: "전체화면 해제" })[key] || fallback };
  return { doc, slot, button, target, events };
}

test("without the Fullscreen API (iPhone) the slot is pinned over the page and released again", async () => {
  const { doc, slot, target, events } = fixture();
  await enterSlotFullscreen(slot, target);
  assert.ok(isSlotFullscreen(slot) && slot.classList.contains(PSEUDO_FULLSCREEN_CLASS));
  assert.ok(doc.documentElement.classList.contains(ROOT_FULLSCREEN_CLASS));
  assert.ok(events.includes("resize"), "canvases are told to resize");
  await toggleSlotFullscreen(slot, target);
  assert.ok(!isSlotFullscreen(slot) && !doc.documentElement.classList.contains(ROOT_FULLSCREEN_CLASS));
});

test("the browser's fullscreen is used on the slot when it allows it, pinned when it refuses", async () => {
  const ok = fixture({ request: (doc, slot) => async () => { doc.fullscreenElement = slot; } });
  await enterSlotFullscreen(ok.slot, ok.target);
  assert.ok(isSlotFullscreen(ok.slot) && !ok.slot.classList.contains(PSEUDO_FULLSCREEN_CLASS));
  await exitSlotFullscreen(ok.slot, ok.target);
  assert.equal(ok.doc.fullscreenElement, null);

  const refused = fixture({ request: () => async () => { throw new Error("not allowed"); } });
  await enterSlotFullscreen(refused.slot, refused.target);
  assert.ok(refused.slot.classList.contains(PSEUDO_FULLSCREEN_CLASS));
});

test("buttons say which state their slot is in", async () => {
  const { slot, button, target } = fixture();
  syncDriveFullscreenButtons(target);
  assert.deepEqual([button.attrs["aria-pressed"], button.title], ["false", "전체화면"]);
  assert.ok(button.innerHTML.includes("<svg"));
  await enterSlotFullscreen(slot, target);
  syncDriveFullscreenButtons(target);
  assert.deepEqual([button.attrs["aria-pressed"], button.title], ["true", "전체화면 해제"]);
});

test("Carrot Vision's controls carry a fullscreen button, and the drive bundle installs the handler", () => {
  const html = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  assert.match(html, /id="btnStageFullscreen"[^>]*data-drive-fullscreen/);
  const entry = readFileSync(new URL("../src/entries/drive.js", import.meta.url), "utf8");
  assert.ok(entry.includes("installDriveFullscreen(target)"));
  const content = readFileSync(new URL("../src/features/drive/contents/traverse_live/content.js", import.meta.url), "utf8");
  assert.ok(content.includes("DRIVE_FULLSCREEN_ATTR"), "3D view and pretty mode have the button too");
});

test("a fullscreen request that never answers falls back to pinning the slot", async () => {
  const hung = fixture({ request: () => () => new Promise(() => {}) });
  hung.target.setTimeout = (fn) => setTimeout(fn, 5);
  await enterSlotFullscreen(hung.slot, hung.target);
  assert.ok(hung.slot.classList.contains(PSEUDO_FULLSCREEN_CLASS));
});

test("a tap toggles; a drag, a pinch, a long press or a button does not; the 3D view keeps its double tap", () => {
  let clock = 0, taps = 0;
  const timers = [];
  const opts = { onTap: () => { taps += 1; }, now: () => clock, setTimer: (fn, ms) => { timers.push({ fn, at: clock + ms }); return timers.length; },
    clearTimer: (id) => { timers[id - 1].fn = null; } };
  const run = () => { for (const t of timers) if (t.fn && t.at <= clock) { const fn = t.fn; t.fn = null; fn(); } };
  const ev = (type, x = 0, y = 0, id = 1, target = null) => ({ type, clientX: x, clientY: y, pointerId: id, target });
  const tap = (d, x = 0) => { d.down(ev("pointerdown", x)); clock += 80; d.up(ev("pointerup", x)); };

  const pretty = createTapDetector(opts);
  tap(pretty); assert.equal(taps, 1);
  pretty.down(ev("pointerdown")); pretty.move(ev("pointermove", 40)); pretty.up(ev("pointerup", 40)); assert.equal(taps, 1, "drag");
  pretty.down(ev("pointerdown")); clock += 600; pretty.up(ev("pointerup")); assert.equal(taps, 1, "long press");
  pretty.down(ev("pointerdown", 0, 0, 1)); pretty.down(ev("pointerdown", 50, 0, 2)); pretty.up(ev("pointerup", 0, 0, 2)); pretty.up(ev("pointerup", 0, 0, 1));
  assert.equal(taps, 1, "pinch");
  const button = { closest: () => ({}) };
  pretty.down(ev("pointerdown", 0, 0, 1, button)); clock += 50; pretty.up(ev("pointerup", 0, 0, 1, button)); assert.equal(taps, 1, "button");

  const three = createTapDetector({ ...opts, waitForDoubleMs: 330 });
  tap(three); clock += 340; run(); assert.equal(taps, 2, "single tap after the double-tap window");
  tap(three); clock += 100; tap(three); clock += 400; run(); assert.equal(taps, 2, "double tap resets the camera instead");
});
