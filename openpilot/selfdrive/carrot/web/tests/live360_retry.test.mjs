import assert from "node:assert/strict";
import test from "node:test";

import { live360RetryDelayMs } from "../src/features/logs/live360.js";

test("360 auto-reconnect backoff: 1s, 2s, 4s, 8s, then capped at 10s", () => {
  assert.equal(live360RetryDelayMs(0), 1000);
  assert.equal(live360RetryDelayMs(1), 2000);
  assert.equal(live360RetryDelayMs(2), 4000);
  assert.equal(live360RetryDelayMs(3), 8000);
  assert.equal(live360RetryDelayMs(4), 10000);
  assert.equal(live360RetryDelayMs(5), 10000);
  assert.equal(live360RetryDelayMs(20), 10000);
});

test("360 auto-reconnect backoff: invalid attempts start at 1s", () => {
  assert.equal(live360RetryDelayMs(-1), 1000);
  assert.equal(live360RetryDelayMs(NaN), 1000);
  assert.equal(live360RetryDelayMs(undefined), 1000);
});
