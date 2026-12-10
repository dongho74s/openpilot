import assert from "node:assert/strict";
import test from "node:test";

import {
  live360CameraKindForTrack,
  live360SnapTargetForAngle,
} from "../src/features/logs/live360.js";

test("snap target: angles showing a camera stay put", () => {
  assert.equal(live360SnapTargetForAngle(0, 1), null);
  assert.equal(live360SnapTargetForAngle(30, 1), null);
  assert.equal(live360SnapTargetForAngle(60, 1), null);
  assert.equal(live360SnapTargetForAngle(120, 1), null);
  assert.equal(live360SnapTargetForAngle(180, -1), null);
  assert.equal(live360SnapTargetForAngle(240, -1), null);
  assert.equal(live360SnapTargetForAngle(300, -1), null);
  assert.equal(live360SnapTargetForAngle(359, 1), null);
});

test("snap target: gap 60..120 settles on the nearest camera centre", () => {
  assert.equal(live360SnapTargetForAngle(61, 1), 0);
  assert.equal(live360SnapTargetForAngle(89, 1), 0);
  assert.equal(live360SnapTargetForAngle(91, 1), 180);
  assert.equal(live360SnapTargetForAngle(119, -1), 180);
  // Exact middle of the gap: the drag direction breaks the tie.
  assert.equal(live360SnapTargetForAngle(90, 1), 180);
  assert.equal(live360SnapTargetForAngle(90, -1), 0);
});

test("snap target: gap 240..300 settles on the nearest camera centre", () => {
  assert.equal(live360SnapTargetForAngle(241, -1), 180);
  assert.equal(live360SnapTargetForAngle(269, -1), 180);
  assert.equal(live360SnapTargetForAngle(271, 1), 360);
  assert.equal(live360SnapTargetForAngle(299, 1), 360);
  // Exact middle of the gap: the drag direction breaks the tie.
  assert.equal(live360SnapTargetForAngle(270, 1), 360);
  assert.equal(live360SnapTargetForAngle(270, -1), 180);
});

test("snap target: angles wrap around 360", () => {
  assert.equal(live360SnapTargetForAngle(450, 1), 180);
  assert.equal(live360SnapTargetForAngle(-90, 1), 360);
  assert.equal(live360SnapTargetForAngle(720, 1), null);
});

test("camera kind follows transceiver mid, arrival order as fallback", () => {
  assert.equal(live360CameraKindForTrack("0", 0), "wide");
  assert.equal(live360CameraKindForTrack("1", 1), "narrow");
  assert.equal(live360CameraKindForTrack("2", 2), "driver");
  assert.equal(live360CameraKindForTrack("", 0), "wide");
  assert.equal(live360CameraKindForTrack("", 2), "driver");
  assert.equal(live360CameraKindForTrack(null, 1), "narrow");
});
