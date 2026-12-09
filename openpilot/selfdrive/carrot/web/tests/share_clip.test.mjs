import assert from "node:assert/strict";
import test from "node:test";

import { clipShareWindow } from "../src/features/logs/share_clip.js";

test("the window centers on where the viewer stopped, in whole seconds", () => {
  assert.deepEqual(clipShareWindow({ center: 20.5, length: 20, segmentLength: 60, hasNext: false }),
    { start: 11, end: 31, maxEnd: 60, segmentLength: 60 });
});

test("the window stays inside the segment when there is no next one", () => {
  const w = clipShareWindow({ center: 58, length: 20, segmentLength: 60, hasNext: false });
  assert.equal(w.start, 40);
  assert.equal(w.end, 60);
  assert.deepEqual(clipShareWindow({ center: 1, length: 30, segmentLength: 60, hasNext: false }).start, 0);
});

test("the window may run on into a following segment but always starts inside this one", () => {
  const w = clipShareWindow({ center: 58, length: 20, segmentLength: 60, hasNext: true });
  assert.deepEqual([w.start, w.end, w.maxEnd], [48, 68, 120]);
  const late = clipShareWindow({ center: 80, length: 10, segmentLength: 60, hasNext: true });
  assert.ok(late.start <= 59 && late.end - late.start === 10);
});

test("a short segment limits the length", () => {
  const w = clipShareWindow({ center: 5, length: 60, segmentLength: 12.4, hasNext: false });
  assert.equal(w.start, 0);
  assert.ok(Math.abs(w.end - 12.4) < 1e-9);
});

test("an unknown duration falls back to a full minute", () => {
  assert.equal(clipShareWindow({ center: 30, length: 60, segmentLength: Number.NaN, hasNext: false }).end, 60);
});
