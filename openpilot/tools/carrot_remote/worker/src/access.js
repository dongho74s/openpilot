// Operator check for /admin: a Cloudflare Access JWT (Cf-Access-Jwt-Assertion) signed by the team's keys, for this
// application's AUD, for ADMIN_EMAIL. The Access policy in front of /admin does the login; this check makes the
// Worker refuse on its own if that policy is missing or misconfigured. Without the three vars, admin is off.

import { b64urlDecode } from "./push.js";

let certCache = { team: "", at: 0, keys: [] };

async function teamKeys(team, fetchImpl, now) {
  if (certCache.team === team && now - certCache.at < 3600_000 && certCache.keys.length) return certCache.keys;
  const res = await fetchImpl(`https://${team}/cdn-cgi/access/certs`, { redirect: "manual" });
  if (res.status !== 200) throw new Error("certs");
  const data = await res.json();
  const keys = Array.isArray(data.keys) ? data.keys : [];
  certCache = { team, at: now, keys };
  return keys;
}

export function resetAccessCache() {
  certCache = { team: "", at: 0, keys: [] };
}

function decodePart(part) {
  return JSON.parse(new TextDecoder().decode(b64urlDecode(part)));
}

export async function accessIdentity(request, env, fetchImpl, now) {
  const team = env.ACCESS_TEAM_DOMAIN;
  const aud = env.ACCESS_AUD;
  const admin = (env.ADMIN_EMAIL || "").toLowerCase();
  if (!team || !aud || !admin || !/^[a-z0-9-]+\.cloudflareaccess\.com$/.test(team)) return null;
  const token = request.headers.get("cf-access-jwt-assertion");
  if (!token || token.length > 8192) return null;
  const parts = token.split(".");
  if (parts.length !== 3) return null;
  let header;
  let claims;
  try {
    header = decodePart(parts[0]);
    claims = decodePart(parts[1]);
  } catch {
    return null;
  }
  if (header.alg !== "RS256" || typeof header.kid !== "string") return null;
  let keys;
  try {
    keys = await teamKeys(team, fetchImpl, now);
  } catch {
    return null;
  }
  const jwk = keys.find((k) => k.kid === header.kid && k.kty === "RSA");
  if (!jwk) return null;
  const key = await crypto.subtle.importKey("jwk", { kty: "RSA", n: jwk.n, e: jwk.e, alg: "RS256", ext: true },
    { name: "RSASSA-PKCS1-v1_5", hash: "SHA-256" }, false, ["verify"]);
  const ok = await crypto.subtle.verify("RSASSA-PKCS1-v1_5", key, b64urlDecode(parts[2]),
    new TextEncoder().encode(`${parts[0]}.${parts[1]}`));
  if (!ok) return null;
  const nowS = Math.floor(now / 1000);
  const auds = Array.isArray(claims.aud) ? claims.aud : [claims.aud];
  if (!auds.includes(aud) || claims.iss !== `https://${team}` || !(claims.exp > nowS) || (claims.nbf && claims.nbf > nowS + 60)) {
    return null;
  }
  if (typeof claims.email !== "string" || claims.email.toLowerCase() !== admin) return null;
  return { email: claims.email.toLowerCase() };
}
