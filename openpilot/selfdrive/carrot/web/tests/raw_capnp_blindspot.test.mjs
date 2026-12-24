import assert from "node:assert/strict";
import test from "node:test";

import "../js/realtime/raw_capnp.js";

// A cereal.Event(carState) serialized with pycapnp from car.capnp: rightBlindspot and
// blindspotApproach set (left beside, right approaching +18 km/h), so the pointer slot and
// nested-struct offsets pretty mode's beside/behind cars read are checked on the wire.
const CAR_STATE_BSM_BASE64 = "AAAAADQAAAAAAAAAAgABAAAAAAAAAAAAFQAAAAAAAAAAAAAAFgATAAAA4EAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAADAAAAAEAAgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAAAAAAAAAAQAAAACAAAACAAAAAIAAAABAAEAAAAAAAAAAAAAAAAAAQACAAAAkEEAAKBBAAAAAA==";

test("carState's blindspotApproach decodes for pretty mode's surrounding cars", () => {
  const bytes = Uint8Array.from(Buffer.from(CAR_STATE_BSM_BASE64, "base64"));
  const cs = globalThis.CarrotRawCapnp.decodeHudEvent("carState", bytes);
  assert.equal(cs.vEgo, 7);
  assert.equal(cs.rightBlindspot, true);
  assert.deepEqual(cs.blindspotApproach, {
    valid: true,
    left: { lit: true, state: "beside", approachKph: 0, lastApproachKph: 0 },
    right: { lit: true, state: "approaching", approachKph: 18, lastApproachKph: 20 },
  });
});
