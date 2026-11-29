import assert from "node:assert/strict";
import test from "node:test";

import { resetAccessCache } from "../src/access.js";
import { Announcements, handle } from "../src/index.js";
import { b64url, b64urlDecode, validSubscription, vapidHeader } from "../src/push.js";

const T0 = Date.parse("2026-11-29T00:00:00Z");
const ORIGIN = "https://hyuklee.cc";

function fakeCtx() {
  const m = new Map();
  let chain = Promise.resolve();
  const ctx = {
    m,
    alarm: null,
    storage: {
      async get(k) {
        return m.has(k) ? structuredClone(m.get(k)) : undefined;
      },
      async put(k, v) {
        if (typeof k === "object") for (const [kk, vv] of Object.entries(k)) m.set(kk, structuredClone(vv));
        else m.set(k, structuredClone(v));
      },
      async delete(k) {
        return m.delete(k);
      },
      async list({ prefix = "", startAfter, limit = Infinity } = {}) {
        const keys = [...m.keys()].filter((k) => k.startsWith(prefix) && (!startAfter || k > startAfter)).sort();
        return new Map(keys.slice(0, limit).map((k) => [k, structuredClone(m.get(k))]));
      },
      async setAlarm(t) {
        ctx.alarm = t;
      },
    },
    blockConcurrencyWhile(fn) {
      const run = chain.then(fn, fn);
      chain = run.catch(() => {});
      return run;
    },
  };
  return ctx;
}

function env(extra = {}) {
  return { ZONE_NAME: "hyuklee.cc", ACCOUNT_ID: "acc", ZONE_ID: "zone", CF_API_TOKEN: "tok", ...extra };
}

function sub(i) {
  return { endpoint: `https://fcm.googleapis.com/fcm/send/abc${i}`, keys: { p256dh: "x", auth: "y" } };
}

function pushFake(status = () => 201) {
  const sent = [];
  async function fetchImpl(url, init) {
    sent.push({ url, init });
    return new Response(null, { status: status(url) });
  }
  return { sent, fetchImpl };
}

async function runAlarms(ann, ctx, max = 20) {
  let runs = 0;
  while (ctx.alarm !== null && runs < max) {
    ctx.alarm = null;
    await ann.alarm();
    runs++;
  }
  return runs;
}

test("only https endpoints of known push services are accepted", () => {
  assert.equal(validSubscription(sub(1)), true);
  assert.equal(validSubscription({ endpoint: "https://web.push.apple.com/QW" }), true);
  assert.equal(validSubscription({ endpoint: "https://wns2-par02p.notify.windows.com/w/?token=1" }), true);
  for (const endpoint of ["http://fcm.googleapis.com/x", "https://evil.example.com/x", "https://fcm.googleapis.com.evil.com/x",
    "https://user:pw@fcm.googleapis.com/x", "https://fcm.googleapis.com:8443/x", "javascript:alert(1)", "x".repeat(2000)]) {
    assert.equal(validSubscription({ endpoint }), false, endpoint);
  }
  assert.equal(validSubscription(null), false);
});

test("the VAPID header is a valid ES256 JWT for the push service origin", async () => {
  const ctx = fakeCtx();
  const ann = new Announcements(ctx, env());
  const { key } = await ann.vapid();
  assert.equal((await ann.vapid()).key, key, "the key pair is made once and kept");
  const header = await vapidHeader(ctx.m.get("vapid"), "https://fcm.googleapis.com/fcm/send/abc", T0, "https://hyuklee.cc");
  const m = header.match(/^vapid t=([^.]+)\.([^.]+)\.([^,]+), k=(.+)$/);
  assert.ok(m);
  assert.equal(m[4], key);
  const claims = JSON.parse(new TextDecoder().decode(b64urlDecode(m[2])));
  assert.equal(claims.aud, "https://fcm.googleapis.com");
  assert.equal(claims.sub, "https://hyuklee.cc");
  assert.ok(claims.exp > T0 / 1000);
  const pub = await crypto.subtle.importKey("raw", b64urlDecode(key), { name: "ECDSA", namedCurve: "P-256" }, false, ["verify"]);
  const ok = await crypto.subtle.verify({ name: "ECDSA", hash: "SHA-256" }, pub, b64urlDecode(m[3]), new TextEncoder().encode(`${m[1]}.${m[2]}`));
  assert.equal(ok, true);
  assert.ok(!JSON.stringify(await ann.stats()).includes("privateJwk"));
});

test("subscribe dedupes, caps per IP and in total, and unsubscribe removes", async () => {
  const ctx = fakeCtx();
  const ann = new Announcements(ctx, env({ MAX_SUBSCRIBERS: "3", MAX_SUBSCRIBE_PER_IP_DAY: "2" }));
  assert.equal((await ann.subscribe(sub(1), "3e07889d79b48064", "1.1.1.1", T0)).status, 200);
  assert.equal((await ann.subscribe(sub(1), undefined, "1.1.1.1", T0)).status, 200, "same endpoint again is fine");
  assert.equal((await ann.stats()).body.subscribers, 1);
  assert.equal((await ann.subscribe(sub(2), undefined, "1.1.1.1", T0)).status, 200);
  assert.equal((await ann.subscribe(sub(3), undefined, "1.1.1.1", T0)).status, 429);
  assert.equal((await ann.subscribe(sub(3), undefined, "2.2.2.2", T0)).status, 200);
  assert.equal((await ann.subscribe(sub(4), undefined, "3.3.3.3", T0)).status, 503);
  assert.equal((await ann.subscribe({ endpoint: "https://evil.example.com/x" }, undefined, "4.4.4.4", T0)).status, 400);
  await ann.unsubscribe(sub(2).endpoint);
  assert.equal((await ann.stats()).body.subscribers, 2);
});

test("an announcement is pushed to every subscriber in batches, and expired ones are dropped", async () => {
  const ctx = fakeCtx();
  const push = pushFake((url) => (url.endsWith("abc7") ? 410 : 201));
  const ann = new Announcements(ctx, env({ MAX_SUBSCRIBE_PER_IP_DAY: "1000" }), push.fetchImpl);
  for (let i = 0; i < 45; i++) await ann.subscribe(sub(i), undefined, "1.1.1.1", T0);
  const res = await ann.announce("  점검 안내 ", "오늘 밤 서버 점검이 있습니다.", T0, "op@example.com");
  assert.equal(res.status, 200);
  assert.equal(res.body.recipients, 45);
  assert.equal(await runAlarms(ann, ctx), 2, "40 then 5");
  assert.equal(push.sent.length, 45);
  assert.equal(new Set(push.sent.map((s) => s.url)).size, 45, "each phone once");
  for (const s of push.sent) {
    assert.equal(s.init.method, "POST");
    assert.equal(s.init.body, undefined, "no payload");
    assert.match(s.init.headers.authorization, /^vapid t=/);
    assert.equal(s.init.redirect, "manual");
  }
  assert.equal((await ann.stats()).body.subscribers, 44, "410 removed");
  assert.equal((await ann.stats()).body.sending, false);
  const latest = await ann.latest();
  assert.equal(latest.body.title, "점검 안내");
  assert.equal(latest.body.body, "오늘 밤 서버 점검이 있습니다.");
  for (const [t, b] of [["", "x"], ["x", ""], ["x".repeat(81), "y"], ["x", "y".repeat(1001)], [1, 2]]) {
    assert.equal((await ann.announce(t, b, T0, "op")).status, 400);
  }
});

test("only the last 20 announcements are kept", async () => {
  const ctx = fakeCtx();
  const ann = new Announcements(ctx, env(), pushFake().fetchImpl);
  for (let i = 0; i < 25; i++) await ann.announce(`t${i}`, "b", T0 + i, "op");
  const recent = await ann.recent(50);
  assert.equal(recent.body.items.length, 20);
  assert.equal(recent.body.items[0].title, "t24");
  assert.equal([...ctx.m.keys()].filter((k) => k.startsWith("ann:") && k !== "ann:index").length, 20);
});

// ----- routes -----

async function accessSetup() {
  const pair = await crypto.subtle.generateKey({ name: "RSASSA-PKCS1-v1_5", modulusLength: 2048, publicExponent: new Uint8Array([1, 0, 1]), hash: "SHA-256" }, true, ["sign", "verify"]);
  const jwk = await crypto.subtle.exportKey("jwk", pair.publicKey);
  const team = "hyuklee.cloudflareaccess.com";
  const certs = { keys: [{ kid: "k1", kty: "RSA", n: jwk.n, e: jwk.e, alg: "RS256" }] };
  async function token(claims) {
    const enc = new TextEncoder();
    const h = b64url(enc.encode(JSON.stringify({ alg: "RS256", kid: "k1" })));
    const c = b64url(enc.encode(JSON.stringify(claims)));
    const sig = await crypto.subtle.sign("RSASSA-PKCS1-v1_5", pair.privateKey, enc.encode(`${h}.${c}`));
    return `${h}.${c}.${b64url(sig)}`;
  }
  const fetchImpl = async (url) => {
    assert.equal(url, `https://${team}/cdn-cgi/access/certs`);
    return Response.json(certs);
  };
  const good = { aud: ["aud1"], iss: `https://${team}`, exp: T0 / 1000 + 600, email: "Admin@Example.com" };
  return { team, token, fetchImpl, good };
}

function routeSetup(extraEnv = {}) {
  const ctx = fakeCtx();
  const push = pushFake();
  const e = env({ ACCESS_TEAM_DOMAIN: "hyuklee.cloudflareaccess.com", ACCESS_AUD: "aud1", ADMIN_EMAIL: "admin@example.com", ...extraEnv });
  const ann = new Announcements(ctx, e, push.fetchImpl);
  const deps = { announcements: ann, now: () => T0 };
  return { ctx, ann, e, deps, push };
}

test("subscribe page, service worker, manifest and icons are served", async () => {
  const { e, deps } = routeSetup();
  const page = await handle(new Request(`${ORIGIN}/notify`), e, deps);
  assert.equal(page.status, 200);
  assert.match(page.headers.get("content-security-policy"), /frame-ancestors 'none'/);
  const html = await page.text();
  assert.match(html, /공지 알림 받기/);
  assert.match(html, /rel="manifest"/);
  const sw = await handle(new Request(`${ORIGIN}/sw.js`), e, deps);
  assert.match(sw.headers.get("content-type"), /javascript/);
  assert.match(await sw.text(), /showNotification/);
  const manifest = await (await handle(new Request(`${ORIGIN}/manifest.webmanifest`), e, deps)).json();
  assert.equal(manifest.start_url, "/notify");
  for (const p of ["/icon-192.png", "/icon-512.png", "/apple-touch-icon.png"]) {
    const r = await handle(new Request(`${ORIGIN}${p}`), e, deps);
    const bytes = new Uint8Array(await r.arrayBuffer());
    assert.deepEqual([...bytes.slice(1, 4)], [80, 78, 71], p);
  }
});

test("subscribing needs the site's own origin and JSON", async () => {
  const { e, deps } = routeSetup();
  const req = (headers, body) => new Request(`${ORIGIN}/api/v1/push/subscribe`, { method: "POST", headers, body });
  const body = JSON.stringify({ subscription: sub(1), dongle_id: "3e07889d79b48064" });
  assert.equal((await handle(req({ "content-type": "application/json" }, body), e, deps)).status, 403);
  assert.equal((await handle(req({ "content-type": "application/json", origin: "https://evil.example.com" }, body), e, deps)).status, 403);
  assert.equal((await handle(req({ "content-type": "text/plain", origin: ORIGIN }, body), e, deps)).status, 400);
  assert.equal((await handle(req({ "content-type": "application/json", origin: ORIGIN }, body), e, deps)).status, 200);
  const key = await (await handle(new Request(`${ORIGIN}/api/v1/push/vapid`), e, deps)).json();
  assert.match(key.key, /^[A-Za-z0-9_-]{80,}$/);
});

test("admin needs a valid Cloudflare Access login for the admin email", async () => {
  resetAccessCache();
  const a = await accessSetup();
  const { e, deps, push } = routeSetup();
  const d = { ...deps, fetch: a.fetchImpl };
  const get = (headers = {}) => handle(new Request(`${ORIGIN}/admin`, { headers }), e, d);
  assert.equal((await get()).status, 403);
  for (const claims of [{ ...a.good, aud: ["other"] }, { ...a.good, email: "x@example.com" }, { ...a.good, exp: T0 / 1000 - 1 },
    { ...a.good, iss: "https://evil.cloudflareaccess.com" }]) {
    assert.equal((await get({ "cf-access-jwt-assertion": await a.token(claims) })).status, 403, JSON.stringify(claims));
  }
  const tampered = (await a.token(a.good)).replace(/\.[^.]+$/, ".AAAA");
  assert.equal((await get({ "cf-access-jwt-assertion": tampered })).status, 403);
  const tok = await a.token(a.good);
  const page = await get({ "cf-access-jwt-assertion": tok });
  assert.equal(page.status, 200);
  assert.match(await page.text(), /공지 보내기/);

  const announce = (headers, body) => handle(new Request(`${ORIGIN}/api/v1/admin/announce`, { method: "POST", headers, body }), e, d);
  const payload = JSON.stringify({ title: "제목", body: "내용" });
  assert.equal((await announce({ "content-type": "application/json", origin: ORIGIN }, payload)).status, 403, "no login");
  assert.equal((await announce({ "cf-access-jwt-assertion": tok, "content-type": "application/json", origin: "https://evil.example.com" }, payload)).status, 403);
  const ok = await announce({ "cf-access-jwt-assertion": tok, "content-type": "application/json", origin: ORIGIN }, payload);
  assert.equal(ok.status, 200);
  const latest = await (await handle(new Request(`${ORIGIN}/api/v1/announcements/latest`), e, d)).json();
  assert.equal(latest.title, "제목");
  assert.equal(push.sent.length, 0, "sending happens in the alarm, not in the request");

  const off = routeSetup({ ACCESS_AUD: "" });
  assert.equal((await handle(new Request(`${ORIGIN}/admin`, { headers: { "cf-access-jwt-assertion": tok } }), off.e, { ...off.deps, fetch: a.fetchImpl })).status, 403, "admin is off without config");
});


test("pushes that fail for a while are tried again in later rounds, then given up", async () => {
  const ctx = fakeCtx();
  let calls = 0;
  const push = pushFake((url) => {
    calls++;
    if (url.endsWith("abc1")) return calls <= 2 ? 503 : 201;   // recovers on the second round
    if (url.endsWith("abc2")) return 429;                       // never recovers
    return 201;
  });
  const ann = new Announcements(ctx, env(), push.fetchImpl);
  for (let i = 0; i < 3; i++) await ann.subscribe(sub(i), undefined, "1.1.1.1", T0);
  await ann.announce("t", "b", T0, "op");
  await runAlarms(ann, ctx);
  const per = (n) => push.sent.filter((x) => x.url.endsWith(`abc${n}`)).length;
  assert.equal(per(0), 1);
  assert.equal(per(1), 2, "retried once, then delivered");
  assert.equal(per(2), 3, "three rounds, then given up");
  assert.equal((await ann.stats()).body.sending, false);
  assert.equal((await ann.stats()).body.subscribers, 3, "temporary failures do not unsubscribe");
});

test("an announcement posted during a sending batch keeps its own send job", async () => {
  const ctx = fakeCtx();
  let release;
  const gate = new Promise((r) => { release = r; });
  let first = true;
  const ann = new Announcements(ctx, env(), async () => {
    if (first) { first = false; await gate; }
    return new Response(null, { status: 201 });
  });
  await ann.subscribe(sub(0), undefined, "1.1.1.1", T0);
  await ann.announce("A", "a", T0, "op");
  ctx.alarm = null;
  const running = ann.alarm();                 // holds the first push
  const posting = ann.announce("B", "b", T0 + 1, "op");
  await new Promise((r) => setTimeout(r, 20));
  release();
  await running;
  await posting;
  const latest = (await ann.latest()).body;
  assert.equal(latest.title, "B");
  assert.equal(ctx.m.get("send")?.ann, latest.id, "B's send job survived A's batch");
});

test("oversized JSON bodies are refused", async () => {
  const { e, deps } = routeSetup();
  const big = JSON.stringify({ subscription: sub(1), pad: "x".repeat(8000) });
  const r = await handle(new Request(`${ORIGIN}/api/v1/push/subscribe`, {
    method: "POST", headers: { "content-type": "application/json", origin: ORIGIN }, body: big,
  }), e, deps);
  assert.equal(r.status, 400);
});
