# carrot-remote Worker

Registers each comma's remote access tunnel on `hyuklee.cc` (design and threat notes:
`docs/carrot_remote_access_20261129.md`). Device traffic never runs this Worker; only `POST /api/v1/register`
and the `GET /<dongle_id>` redirect do.

## Test

```bash
node --test test/worker.test.mjs
```

## Deploy (account that owns hyuklee.cc)

1. Create an API token (My Profile → API Tokens → Create Custom Token) with exactly:
   - Account → Cloudflare Tunnel → Edit (that account only)
   - Zone → DNS → Edit (zone hyuklee.cc only)
2. Fill `account_id`, `ACCOUNT_ID` and `ZONE_ID` in `wrangler.jsonc` (both IDs are on the zone's Overview page; they
   are not secrets).
3. `wrangler deploy`, then `wrangler secret put CF_API_TOKEN` and paste the token. The token stays a Worker secret
   and is never written to a file, KV, logs or the device.
4. Check: `curl -s https://hyuklee.cc/` shows the landing page; `curl -s -X POST https://hyuklee.cc/api/v1/register`
   answers 400.

Limits on the free plan: MAX_DEVICES (150) stays below the zone's 200 DNS records; registrations and redirects are
the only Worker requests; the registry is one SQLite-backed Durable Object.

## Resetting a device (operator)

Needed when a dongle id was registered by someone else first, or a device lost `/data/carrot/remote/device_secret`
(factory reset, new storage). There is no public reset route. In the dashboard, for dongle `<id>`:

1. Zero Trust → Networks → Tunnels: delete `carrot-<id>-<op>` (this also ends its connectors).
2. DNS: delete the `<id>` CNAME record.
3. The registry record `dev:<id>` in the Durable Object. There is no tool for this yet (follow-up: an operator-only
   path that is not a public route); until then a reset is not possible without a code change.

The registry refuses to adopt a tunnel older than the claim, so a leftover tunnel blocks re-registration (409)
instead of being handed to a new owner.
