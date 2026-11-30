import assert from "node:assert/strict";
import test from "node:test";

import "../js/realtime/raw_capnp.js";

// A cereal.Event(carState) serialized with pycapnp from car.capnp (ffa7046a): engineRpm, outsideAirTemp and
// vehicleCare set, so the slot and nested-struct offsets pretty mode's vehicle card reads are checked on the wire.
const CAR_STATE_CARE_BASE64 = "AAAAADAAAAAAAAAAAgABAADKmjsAAAAAFQAAAAAAAAAAAAAAFgAPAAAAoEEAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAABAzkQAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAACAAAAAEAAAAAAAAAAAAAAAQAAAAGAAAAAQAAAAAAYEDrAAAAUrgePwAAokKamUlBAAAAAAAAAAAAAAAAAAAAAAAAsEIAAKhBmplhQQAAFEI=";

test("carState's display-only vehicle readings decode for the vehicle card", () => {
  const bytes = Uint8Array.from(Buffer.from(CAR_STATE_CARE_BASE64, "base64"));
  const cs = globalThis.CarrotRawCapnp.decodeHudEvent("carState", bytes);
  assert.equal(cs.vEgo, 20);
  assert.equal(cs.engineRpm, 1650);
  assert.deepEqual(cs.outsideAirTemp, { valid: true, celsius: 3.5 });
  const care = cs.vehicleCare;
  assert.ok(care.fuelLevelValid && Math.abs(care.fuelLevel - 0.62) < 1e-6);
  assert.ok(care.engineValid && care.oilLifePercent === 81);
  assert.ok(care.batteryValid && Math.abs(care.batteryVoltage - 12.6) < 1e-5);
  assert.ok(care.engineTempValid && care.coolantTempC === 88 && care.intakeAirTempC === 21);
  assert.ok(care.systemVoltageValid && Math.abs(care.systemVoltage - 14.1) < 1e-5);
  assert.ok(care.generatorLoadValid && care.generatorLoadPercent === 37);
});
