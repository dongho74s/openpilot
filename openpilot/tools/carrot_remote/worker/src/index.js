// carrot-remote: hands each comma its own Cloudflare Tunnel on <dongle_id>.<ZONE_NAME>.
// Device traffic goes edge -> tunnel -> device and never runs this Worker; only registration and the short
// /<dongle_id> redirect do. Ownership and counters live in one SQLite-backed Durable Object, so two registrations
// for the same dongle (or the last slot of the day) are decided one at a time. Tunnels are locally managed: the
// device's own config file names the only origin (127.0.0.1:7001), so this account cannot repoint it.
// See docs/carrot_remote_access_20261129.md.

const API = "https://api.cloudflare.com/client/v4";
const DONGLE_RE = /^[0-9a-f]{16}$/;
const SECRET_RE = /^[0-9a-f]{64}$/;
const MAX_BODY = 1024;

export class CfError extends Error {
  constructor(step, status, errors) {
    super(`${step} failed (${status}): ${JSON.stringify(errors || []).slice(0, 300)}`);
    this.step = step;
  }
}

class Conflict extends Error {
  constructor(step) {
    super(step);
    this.step = step;
  }
}

function json(body, status = 200, extra = {}) {
  return new Response(JSON.stringify(body), {
    status,
    headers: { "content-type": "application/json; charset=utf-8", "cache-control": "no-store", ...extra },
  });
}

function page(title, body, status = 200) {
  const html = `<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="robots" content="noindex"><title>${title}</title><style>body{font:16px/1.6 system-ui,sans-serif;max-width:34rem;margin:3rem auto;padding:0 1rem;color:#222;background:#fafafa}code{background:#eee;padding:.1rem .3rem;border-radius:4px}</style></head><body>${body}</body></html>`;
  return new Response(html, {
    status,
    headers: { "content-type": "text/html; charset=utf-8", "cache-control": "no-store", "x-frame-options": "DENY" },
  });
}

const LANDING_HTML = ["당근파일럿 원격 접속",
  "<h1>당근파일럿 원격 접속</h1><p>기기 주소는 <code>https://&lt;동글아이디&gt;.hyuklee.cc</code> 또는 <code>hyuklee.cc/&lt;동글아이디&gt;</code>입니다.</p><p>원격 접속은 기기와 같은 망에서 당근웹을 열고 설정 › 기기 › 원격 접속에서 켭니다.</p>"];
const NOT_FOUND_HTML = ["찾을 수 없음", "<h1>등록된 기기가 없습니다</h1><p>주소의 동글아이디를 확인하세요. 기기에서 원격 접속을 켜야 이 주소가 생깁니다.</p>"];

function hex(buf) {
  return [...new Uint8Array(buf)].map((b) => b.toString(16).padStart(2, "0")).join("");
}

export async function sha256Hex(text) {
  return hex(await crypto.subtle.digest("SHA-256", new TextEncoder().encode(text)));
}

export function sameHex(a, b) {
  if (typeof a !== "string" || typeof b !== "string" || a.length !== b.length) return false;
  let diff = 0;
  for (let i = 0; i < a.length; i++) diff |= a.charCodeAt(i) ^ b.charCodeAt(i);
  return diff === 0;
}

function utcDay(now) {
  return new Date(now).toISOString().slice(0, 10);
}

function intVar(env, name, fallback) {
  const v = Number.parseInt(env[name] ?? "", 10);
  return Number.isFinite(v) && v > 0 ? v : fallback;
}

function makeApi(env, fetchImpl) {
  return async function api(step, method, path, body) {
    const res = await fetchImpl(`${API}${path}`, {
      method,
      redirect: "manual",
      headers: { authorization: `Bearer ${env.CF_API_TOKEN}`, "content-type": "application/json" },
      body: body === undefined ? undefined : JSON.stringify(body),
    });
    let data = null;
    try {
      const text = await res.text();
      if (text.length > 1_000_000) throw new Error("too large");
      data = JSON.parse(text);
    } catch {
      data = null;
    }
    if (res.status < 200 || res.status >= 300 || !data || data.success !== true || !("result" in data)) {
      throw new CfError(step, res.status, data && data.errors);
    }
    return data.result;
  };
}

async function findOrCreateTunnel(api, env, dongle, rec) {
  const acc = env.ACCOUNT_ID;
  const name = `carrot-${dongle}`;
  if (rec.tunnel_id) return rec.tunnel_id;
  const found = await api("find_tunnel", "GET", `/accounts/${acc}/cfd_tunnel?name=${name}&is_deleted=false`);
  if (Array.isArray(found) && found.length > 1) throw new Conflict("duplicate_tunnels");
  if (Array.isArray(found) && found.length === 1) {
    // Adopt a same-named tunnel only when it was created after this binding was claimed: a crash between
    // creating it and recording its id. An older one belongs to someone else (e.g. a reset left it behind).
    const createdAt = Date.parse(found[0].created_at || "");
    if (!rec.creating || !Number.isFinite(createdAt) || createdAt < rec.created - 60_000) {
      throw new Conflict("foreign_tunnel");
    }
    return found[0].id;
  }
  const created = await api("create_tunnel", "POST", `/accounts/${acc}/cfd_tunnel`, { name, config_src: "local" });
  if (!created || typeof created.id !== "string") throw new CfError("create_tunnel", 200, []);
  return created.id;
}

async function ensureDns(api, env, tunnelId, hostname) {
  const zone = env.ZONE_ID;
  const target = `${tunnelId}.cfargotunnel.com`;
  const records = await api("find_dns", "GET", `/zones/${zone}/dns_records?name=${hostname}`);
  if (Array.isArray(records) && records.length > 0) {
    const ours = records.length === 1 && records[0].type === "CNAME" && records[0].content === target;
    if (!ours) throw new Conflict("dns_conflict");
    if (records[0].proxied !== true) {
      await api("update_dns", "PATCH", `/zones/${zone}/dns_records/${records[0].id}`, { proxied: true });
    }
    return;
  }
  await api("create_dns", "POST", `/zones/${zone}/dns_records`, {
    type: "CNAME", name: hostname, content: target, proxied: true, comment: "carrot-remote",
  });
}

// All registry state, behind one Durable Object instance ("global"). Its storage calls are transactional and the
// whole registration runs inside blockConcurrencyWhile, so requests are handled strictly one after another.
export class Registry {
  constructor(ctx, env, fetchImpl) {
    this.ctx = ctx;
    this.env = env;
    this.fetchImpl = fetchImpl || ((...args) => fetch(...args));
  }

  async fetch(request) {
    const url = new URL(request.url);
    const body = await request.json();
    if (url.pathname === "/lookup") return Response.json(await this.lookup(body.dongle));
    if (url.pathname === "/register") {
      return Response.json(await this.register(body.dongle, body.secretHash, body.ip, body.now));
    }
    return new Response("not found", { status: 404 });
  }

  async lookup(dongle) {
    const rec = await this.ctx.storage.get(`dev:${dongle}`);
    return rec && rec.state === "ready" ? { ready: true } : { ready: false };
  }

  async register(dongle, secretHash, ip, now) {
    return this.ctx.blockConcurrencyWhile(() => this._register(dongle, secretHash, ip, now));
  }

  async _register(dongle, secretHash, ip, now) {
    const env = this.env;
    const storage = this.ctx.storage;
    const key = `dev:${dongle}`;
    let rec = await storage.get(key);
    if (rec) {
      if (!sameHex(rec.secret_sha256, secretHash)) return { status: 403, body: { error: "dongle_taken" } };
    } else {
      const day = utcDay(now);
      const total = (await storage.get("meta:devices")) || 0;
      if (total >= intVar(env, "MAX_DEVICES", 150)) return { status: 503, body: { error: "full" } };
      const dayCount = (await storage.get(`day:${day}`)) || 0;
      if (dayCount >= intVar(env, "MAX_NEW_PER_DAY", 30)) return { status: 429, body: { error: "busy_today" } };
      const ipCount = (await storage.get(`ip:${day}:${ip}`)) || 0;
      if (ipCount >= intVar(env, "MAX_NEW_PER_IP_DAY", 5)) return { status: 429, body: { error: "busy_ip" } };
      rec = { secret_sha256: secretHash, created: now, state: "claimed", creating: true };
      await storage.put({
        [key]: rec,
        "meta:devices": total + 1,
        [`day:${day}`]: dayCount + 1,
        [`ip:${day}:${ip}`]: ipCount + 1,
      });
    }

    const api = makeApi(env, this.fetchImpl);
    const hostname = `${dongle}.${env.ZONE_NAME}`;
    try {
      if (rec.state !== "ready") {
        const tunnelId = await findOrCreateTunnel(api, env, dongle, rec);
        if (rec.tunnel_id !== tunnelId) {
          rec = { ...rec, tunnel_id: tunnelId };
          await storage.put(key, rec);
        }
        await ensureDns(api, env, tunnelId, hostname);
        rec = { ...rec, state: "ready", ready_at: now, creating: false };
        await storage.put(key, rec);
      }
      const token = await api("get_token", "GET", `/accounts/${env.ACCOUNT_ID}/cfd_tunnel/${rec.tunnel_id}/token`);
      if (typeof token !== "string" || !token) throw new CfError("get_token", 200, []);
      return { status: 200, body: { hostname, tunnel_token: token } };
    } catch (err) {
      const step = err && err.step ? err.step : "internal";
      console.log(`register ${dongle} failed at ${step}: ${err && err.message}`);
      if (err instanceof Conflict) return { status: 409, body: { error: "conflict", step } };
      return { status: 502, body: { error: "provision_failed", step } };
    }
  }
}

function registry(env) {
  const stub = env.REGISTRY.get(env.REGISTRY.idFromName("global"));
  const call = async (path, payload) => {
    const res = await stub.fetch(`https://registry${path}`, { method: "POST", body: JSON.stringify(payload) });
    return res.json();
  };
  return {
    lookup: (dongle) => call("/lookup", { dongle }),
    register: (dongle, secretHash, ip, now) => call("/register", { dongle, secretHash, ip, now }),
  };
}

async function register(request, env, deps) {
  const now = deps.now ? deps.now() : Date.now();
  if (!(request.headers.get("content-type") || "").toLowerCase().startsWith("application/json")) {
    return json({ error: "bad_request" }, 400);
  }
  const len = Number.parseInt(request.headers.get("content-length") || "0", 10);
  if (len > MAX_BODY) return json({ error: "too_large" }, 413);
  let body;
  try {
    const text = await request.text();
    if (text.length > MAX_BODY) return json({ error: "too_large" }, 413);
    body = JSON.parse(text);
  } catch {
    return json({ error: "bad_json" }, 400);
  }
  if (!body || typeof body !== "object" || Array.isArray(body)) return json({ error: "bad_request" }, 400);
  const keys = Object.keys(body).sort().join(",");
  const dongle = body.dongle_id;
  const secret = body.secret;
  if (keys !== "dongle_id,secret" || !DONGLE_RE.test(dongle) || !SECRET_RE.test(secret)) {
    return json({ error: "bad_request" }, 400);
  }
  const ip = (request.headers.get("cf-connecting-ip") || "unknown").slice(0, 64);
  const result = await (deps.registry || registry(env)).register(dongle, await sha256Hex(secret), ip, now);
  return json(result.body, result.status);
}

export async function handle(request, env, deps = {}) {
  const url = new URL(request.url);
  if (url.pathname === "/api/v1/register") {
    if (request.method !== "POST") return json({ error: "method" }, 405, { allow: "POST" });
    return register(request, env, deps);
  }
  if (request.method !== "GET" && request.method !== "HEAD") return json({ error: "method" }, 405);
  if (url.pathname === "/") return page(...LANDING_HTML);
  const m = url.pathname.match(/^\/([0-9a-f]{16})\/?$/);
  if (m) {
    const found = await (deps.registry || registry(env)).lookup(m[1]);
    if (found.ready) {
      return new Response(null, { status: 302, headers: { location: `https://${m[1]}.${env.ZONE_NAME}/`, "cache-control": "no-store" } });
    }
  }
  return page(...NOT_FOUND_HTML, 404);
}

export default {
  fetch(request, env) {
    return handle(request, env);
  },
};
