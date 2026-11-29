# Carrot web remote access through hyuklee.cc, 2026-11-29

Goal: a comma on this branch can open its Carrot web from anywhere at a fixed address,
`https://<dongle_id>.hyuklee.cc` (also `https://hyuklee.cc/<dongle_id>`), without Tailscale or a phone hotspot and
without its owner touching Cloudflare. Friends' devices work the same way.

Status: implemented and tested on a Mac only (Python gate, watchdog, Worker with fakes). Not deployed: no Worker,
no device, no real tunnel yet. Off by default on every device.

## Why this shape

- workers.dev cannot front a Cloudflare Tunnel. Quick tunnels (trycloudflare) promise no uptime, change address on
  every start and cap concurrent requests.
- A Worker that relays every request would spend the free 100k requests/day in a few hundred page opens (one Carrot
  web open is ~250 requests plus realtime traffic).
- Tailscale Funnel needs each device inside the owner's tailnet.
- So: one Cloudflare Tunnel per device on the zone `hyuklee.cc`, created by a small provisioning Worker. Device
  traffic goes edge -> tunnel -> device and never runs the Worker. Free-plan limits: 1,000 tunnels per account,
  200 DNS records per zone (this zone is new), so the Worker stops at MAX_DEVICES=150; Universal SSL covers
  `*.hyuklee.cc` one label deep, so device names are `<dongle_id>.hyuklee.cc`.

## Parts

### Provisioning Worker (`openpilot/tools/carrot_remote/worker`)

- `POST /api/v1/register` with exactly `{dongle_id, secret}` (16 lowercase hex; 64 hex generated once on the
  device). Everything is decided inside one SQLite-backed Durable Object under `blockConcurrencyWhile`, so
  concurrent first registrations end with exactly one owner, and the daily/per-IP/total caps are exact.
- First registration: claim (store `sha256(secret)`), create tunnel `carrot-<id>` with `config_src: local`, create
  the proxied CNAME, mark ready. Later registrations need the same secret (constant-time compare) and only fetch the
  token. A retry resumes after a partial failure; a same-named tunnel older than the claim, or a DNS record that
  points anywhere else, is a 409 conflict and is never adopted or overwritten.
- `GET /<dongle_id>` 302s to the device only when ready. No listing, no public admin route.
- The API token (Tunnel Edit on the account, DNS Edit on the zone) is a Worker secret only.

### Device: remote listener and gate (carrot_server)

- `0.0.0.0:7000` stays as it was. `127.0.0.1:7001` is added to the same aiohttp app. `server/remote_gate.py`
  decides by the accepting socket; an unreadable socket counts as remote. Loopback is not "local" on 7001.
- Remote requests must carry the registered Host, and the registration must match the current DongleId (a copied
  `/data` stays closed). Raw paths with `..`, `//`, `\` or encoded forms are refused.
- Without a session: login page, `POST /remote/api/login`, `/health` and static assets with a fixed list of asset
  extensions (no `.html`, no source maps, no listings). Assets are cached for a year only when the `v` query equals
  the file's real fingerprint.
- Login: scrypt, one hash at a time with at most 8 waiting, 4 KiB body, exact Origin, 5 failures per client lock
  5 minutes, 20 overall lock 10 minutes. Cookie `__Host-carrot_remote` (Secure, HttpOnly, SameSite=Strict, Path=/,
  no Domain), 30 days, stored hashed. Changing the password, "log out all" or turning remote off ends sessions, and
  requests already running (WebSockets, video) are cancelled within about a second.
- With a session: `REMOTE_ROUTES` only, matched on aiohttp's resolved route. Writes need the exact Origin. Settings:
  `/api/params_bulk` reads only catalog settings plus a short list of device fields (no serial, no keys);
  `/api/param_set` writes only catalog settings, never `Rc2RemoteControl`, `JoystickDebugMode`,
  `LongitudinalManeuverMode`, and only while offroad. Snapshot and web settings answers are trimmed (network, SSH,
  profiles, upload/support URLs). Live view: `/ws/compact_state` and `/ws/camera/road`. Dashcam: lists, thumbnails
  and video (heavy ones offroad only). Raw rlog/qlog downloads are refused: initData carries Params values.
  Everything else (terminals, tools, update, reboot, SSH keys, restore, Mapbox keys, uploads, raw WebSockets,
  profiles, history, Navi state) is refused remotely. Every private answer is `no-store, private`, set when headers
  go out, so streams are covered too.
- Management (password, on/off, log out all) is local only: private peer address, a Host that is an IP, a single
  label, `localhost` or `*.ts.net` (so a DNS-rebinding page fails), JSON, and an Origin equal to that Host. A
  disable while an enable is still running wins.
- State lives in `/data/carrot/remote/` (0700, files 0600), not in Params, so it never reaches params backups, QR
  backups, history or the settings snapshot.

### Device: connector (`scripts/carrot_remote_watchdog.sh`)

- Started by `launch_chffrplus.sh` next to the Carrot web watchdog, outside manager (a fork of the live manager
  mid-drive hangs on this kernel, `docs/rc2_midrive_swap_20261129.md`). It runs cloudflared only while `enabled`,
  the token, `config.yml` and the binary are present and the binary's sha256 matches the recorded pin; restarts with
  backoff; restarts on a new token; stops it when remote is turned off. The token goes in `TUNNEL_TOKEN`, not argv.
- `config.yml` (written by Carrot web) is the tunnel's only ingress: `<host> -> http://127.0.0.1:7001`, then 404.
  The tunnel is locally managed, so the Cloudflare account cannot point it at 7000 through the API.
- cloudflared 2026.11.0 linux-arm64 is pinned by URL and sha256 and stored as `/data/carrot/remote/cloudflared`,
  separate from the support tunnel's unpinned copy.

## Trust (also in the user guide)

- hyuklee.cc operator / Cloudflare account: terminates TLS for every device, can read traffic including passwords,
  replace pages, impersonate or stop the service. A dashboard "migrate to remote-managed" on a device's tunnel would
  let the account choose its ingress again; that, and anything the operator deploys, is inside this trust.
- Registration is first come, first served. A dongle id is not secret; someone who registers it first blocks the
  owner and could put up a fake login page. Device identity proof is a follow-up.
- `tunnel_token` lets its holder run a connector for that hostname (impersonation). `device_secret` lets its holder
  fetch the token again. Both are only on the device, readable by its own user and root.
- Remote login holders see settings, live view and dashcam, and change catalog settings offroad.

## Not done

- No device, Cloudflare or browser-on-phone test yet; the fork hang and LTE behaviour only show on the device.
- No operator reset tool for a registry record (see the Worker README).
- Device identity proof at registration; per-uid firewall so the connector can reach nothing but 7001.
- Remote replay and change history (raw logs and history are refused), Navi state, popular values.
- Commit-time offroad recheck (the gate checks right before the handler runs) and resource budgets measured on a
  device.
