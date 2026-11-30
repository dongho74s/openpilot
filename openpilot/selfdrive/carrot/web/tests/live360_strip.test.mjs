import assert from "node:assert/strict";
import test from "node:test";

import {
  live360CameraKindForTrack,
  live360SliceForRay,
  live360ViewForAngle,
} from "../src/features/logs/live360.js";

const approx = (actual, expected) => {
  assert.ok(
    Math.abs(actual - expected) < 1e-9,
    `expected ${expected}, got ${actual}`,
  );
};

test("360 strip joins the two cameras with no gap: every ray has an owner", () => {
  // Road centre (forward) and driver centre (cabin).
  assert.deepEqual(live360SliceForRay(0), { camera: "road", frac: 0.5 });
  assert.deepEqual(live360SliceForRay(120), { camera: "driver", frac: 0.5 });
  // Every 10 degrees across the whole strip belongs to one camera.
  for (let phi = 0; phi < 240; phi += 10) {
    const slice = live360SliceForRay(phi);
    assert.ok(slice.camera === "road" || slice.camera === "driver", `phi ${phi}`);
    assert.ok(slice.frac >= 0 && slice.frac <= 1, `phi ${phi} frac ${slice.frac}`);
  }
});

test("360 strip seam: road right edge meets driver left edge at +60 deg", () => {
  const roadEdge = live360SliceForRay(60);
  assert.equal(roadEdge.camera, "road");
  approx(roadEdge.frac, 1);
  const driverEdge = live360SliceForRay(61);
  assert.equal(driverEdge.camera, "driver");
  approx(driverEdge.frac, 1 / 120);
  // Just past the cabin the strip wraps back to the road left edge.
  const wrapped = live360SliceForRay(181);
  assert.equal(wrapped.camera, "road");
  approx(wrapped.frac, 1 / 120);
});

test("360 strip wraps at 240 deg, not 360", () => {
  assert.deepEqual(live360SliceForRay(240), { camera: "road", frac: 0.5 });
  assert.deepEqual(live360SliceForRay(300), { camera: "road", frac: 1 });
  assert.deepEqual(live360SliceForRay(-60), { camera: "road", frac: 0 });
  assert.deepEqual(live360SliceForRay(-30), { camera: "road", frac: 0.25 });
});

test("360 view label switches at the seam between front and cabin", () => {
  assert.equal(live360ViewForAngle(0), "road");
  assert.equal(live360ViewForAngle(59), "road");
  assert.equal(live360ViewForAngle(60), "road");
  assert.equal(live360ViewForAngle(61), "driver");
  assert.equal(live360ViewForAngle(120), "driver");
  assert.equal(live360ViewForAngle(179), "driver");
  // 180 is exactly on the wrap seam (half driver, half road) — the tie
  // goes to the front view.
  assert.equal(live360ViewForAngle(180), "road");
  assert.equal(live360ViewForAngle(181), "road");
  assert.equal(live360ViewForAngle(239), "road");
  assert.equal(live360ViewForAngle(240), "road");
});

test("front camera tracks map by transceiver mid: wide, narrow, driver", () => {
  assert.equal(live360CameraKindForTrack("0", 0), "wide");
  assert.equal(live360CameraKindForTrack("1", 1), "narrow");
  assert.equal(live360CameraKindForTrack("2", 2), "driver");
  // Missing mid falls back to arrival order.
  assert.equal(live360CameraKindForTrack("", 0), "wide");
  assert.equal(live360CameraKindForTrack("", 1), "narrow");
  assert.equal(live360CameraKindForTrack("", 2), "driver");
  assert.equal(live360CameraKindForTrack(null, 1), "narrow");
});
