"""Local, stationary-only registration of a classic Bluetooth OBD adapter."""
import asyncio
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import threading
import time

from aiohttp import web

from openpilot.selfdrive.carrot import obd_control as oc
from openpilot.selfdrive.carrot.bluetooth.model import atomic_json, read_json

from . import bluetooth

SCAN_SECONDS = 8
RESULT_TTL = 90


@dataclass
class Discovery:
  devices: dict[str, str] = field(default_factory=dict)
  ble: set[str] = field(default_factory=set)   # heard without a classic Class of Device: probe BLE first
  expires: float = 0
  legacy_address: str = ""
  legacy_name: str = ""
  lookup_after: float = 0


DISCOVERY = web.AppKey("obd_discovery", Discovery)


# The whole check, both transports included, gives up before the browser does (45 s): a registration the page already
# showed as failed must not land later.
PROBE_DEADLINE_S = 38.0


class Rejected(Exception):
  pass


def candidate(device):
  """Any nearby Bluetooth device but a phone, whatever its name: registering it connects over classic Bluetooth
  (RFCOMM) or BLE (GATT) and keeps it only if it answers the ELM327 adapter commands (update). A remembered BlueZ object without a
  discovery signal is not evidence of a nearby adapter. A device with no name comes from BlueZ with its Alias, the
  address written with dashes: that is no name (it would sort among the named ones and show the address twice)."""
  mac = str(device.get("address", "")).upper()
  name = str(device.get("name") or "").strip()[:64]
  if name.upper().replace("-", ":") == mac:
    name = ""
  if oc.ADDRESS.fullmatch(mac) and not device.get("phone") and type(device.get("rssi")) is int:
    return mac, name
  return None


def context(params):
  bt = bluetooth.runtime()
  supported = stationary = enabled = False
  if params is not None:
    model = params.get("CarName")
    if isinstance(model, bytes):
      model = model.decode("utf-8", errors="replace")
    supported = oc.is_gm(model)
    enabled = params.get_bool("ObdControl")
    stationary = bt["stationary"] and not params.get_bool("IsEngaged")
  return {"supported": supported, "enabled": enabled, "stationary": stationary, "started": bool(bt.get("started"))}


def pending_release():
  return any(os.path.lexists(path) for path in (oc.LIT_PATH, oc.TURN_PATH, oc.SHOW_PATH))


def device_state(mac, ctx):
  if not ctx["supported"]:
    return "unsupported"
  if not mac:
    return "unregistered"
  status = read_json(oc.STATUS_PATH, {})
  stamp = status.get("mono") if isinstance(status, dict) else None
  fresh = type(stamp) in (int, float) and 0 <= time.monotonic() - stamp < 3 and status.get("dongle") == mac
  if fresh and status.get("connected") is True and (ctx["started"] or pending_release()):
    return "connected"
  if pending_release():
    return "releasing"
  if not ctx["enabled"]:
    return "disabled"
  if not ctx["started"] or (fresh and status.get("state") == "idle"):
    return "standby"
  if fresh or (isinstance(status, dict) and status.get("connected") is True):
    return "disconnected"
  return "standby"


async def device_name(app, mac):
  meta = read_json(oc.ADDRESS_PATH + ".json", {})
  if isinstance(meta, dict) and meta.get("address") == mac and isinstance(meta.get("name"), str):
    return meta["name"][:64]
  # A legacy registration contains only an address. Look up its display name
  # in the BlueZ cache, without starting discovery, pairing or writing files.
  cache = app[DISCOVERY]
  if mac != cache.legacy_address or time.monotonic() >= cache.lookup_after:
    cache.legacy_address, cache.legacy_name, cache.lookup_after = mac, "", time.monotonic() + 60
    try:
      snapshot = await asyncio.wait_for(app[bluetooth.CLIENT].snapshot(), 2)
      cache.legacy_name = next((str(d.get("name") or "")[:64] for d in snapshot["devices"]
                                if d.get("address") == mac), "")
    except Exception:
      pass
  return cache.legacy_name


def response(data, status=200):
  return web.json_response(data, status=status, headers={"Cache-Control": "no-store"})


async def status(request):
  mac = oc.saved_address(oc.ADDRESS_PATH)
  name = await device_name(request.app, mac) if mac else ""
  ctx = context(request.app["params"])
  return response({"ok": True, **ctx, "state": device_state(mac, ctx),
                   "registered": {"address": mac, "name": name,
                                  "transport": oc.saved_transport(oc.ADDRESS_PATH, mac)} if mac else None})


def check(params, operation, expected):
  ctx = context(params)
  if not ctx["supported"]:
    raise Rejected("unsupported")
  if not ctx["stationary"]:
    raise Rejected("stationary")
  if operation == "reconnect" and not ctx["enabled"]:
    raise Rejected("disabled")
  if pending_release():
    raise Rejected("releasing")
  if oc.saved_address(oc.ADDRESS_PATH) != expected:
    raise Rejected("changed")


def saved_meta(mac):
  meta = read_json(oc.ADDRESS_PATH + ".json", {})
  return meta if isinstance(meta, dict) and meta.get("address") == mac else {}


def update(params, operation, expected, mac, name, ble_first=False, cancelled=None, clock=time.monotonic, deadline=None):
  # Keep the lease in the worker even if the browser disconnects during ATZ; what it found is saved only if the request
  # is still waiting for it (not cancelled, within PROBE_DEADLINE_S of the request's arrival: aiohttp does not cancel a
  # handler whose client went away, so the deadline is what keeps a late answer from landing after the page gave up).
  if deadline is None:
    deadline = clock() + PROBE_DEADLINE_S
  with oc.dongle_lock(oc.ADDRESS_PATH, exclusive=True):
    check(params, operation, expected)
    if operation != "forget" and clock() >= deadline:
      raise Rejected("probe")   # the wait for the dongle took the whole time
    meta = Path(oc.ADDRESS_PATH + ".json")
    if operation == "forget":
      # the address first: a meta left behind names no registration
      os.unlink(oc.ADDRESS_PATH)
      meta.unlink(missing_ok=True)
      oc._sync_dir(oc.ADDRESS_PATH)
      return
    saved = oc.saved_transport(oc.ADDRESS_PATH, mac)
    first = saved if operation == "reconnect" else ("ble" if ble_first else "classic")
    try:
      # ElmLink initialization uses only adapter AT commands. Never issue a
      # vehicle request from this web endpoint or keep the session: classic
      # RFCOMM or BLE GATT, whichever answers (the expected one first).
      transport = oc.probe(mac, first, deadline=deadline, clock=clock)
    except (OSError, ValueError) as exc:
      raise Rejected("probe") from exc
    # Local addition: on reconnect, also run the read-only BCM probe (TesterPresent + module ids,
    # nothing lit) so a Trailblazer BCM can be checked before any lamp setting is turned on.
    bcm_probe = None
    if operation == "reconnect" and clock() < deadline:
      try:
        link = oc.dongle_connect(mac, transport)
        try:
          bcm_probe = link.probe_bcm()
        finally:
          link.close()
      except (OSError, ValueError):
        bcm_probe = None
    if (cancelled is not None and cancelled.is_set()) or clock() > deadline:
      raise Rejected("probe")   # the page gave up on it
    check(params, operation, expected)
    if operation == "register":
      # The replaced dongle's transport stays in the meta until the address file names the new one.
      known = {expected: oc.saved_transport(oc.ADDRESS_PATH, expected)} if expected and expected != mac else {}
      atomic_json(meta, {"address": mac, "name": name, "transport": transport, "transports": {**known, mac: transport}})
    elif saved != transport:
      # reconnect: remember how it answered now (a registration from before BLE has no meta: classic)
      old = saved_meta(mac)
      atomic_json(meta, {"address": mac, "name": str(old.get("name", ""))[:64], "transport": transport,
                         "transports": {mac: transport}})
    # An atomic replacement also wakes the controller out of its retry delay.
    oc._write_file(oc.ADDRESS_PATH, mac + "\n")
    return bcm_probe


async def scan(app, expected):
  cache = app[DISCOVERY]
  cache.devices.clear()
  cache.ble.clear()
  cache.expires = 0
  client = app[bluetooth.CLIENT]
  try:
    snapshot = await asyncio.wait_for(client.scan_snapshot(SCAN_SECONDS), SCAN_SECONDS + 15)
  except BlockingIOError as exc:
    raise Rejected("busy") from exc
  except Exception as exc:
    raise Rejected("bluetooth") from exc
  check(app["params"], "scan", expected)
  # A device already connected to the comma is another program's (the registered dongle aside, which obd_control may
  # hold): registering it would write ELM327 commands into whatever it is.
  cache.devices = dict(pair for d in snapshot["devices"]
                       if (pair := candidate(d)) and (not d.get("connected") or pair[0] == expected))
  cache.ble = {str(d.get("address", "")).upper() for d in snapshot["devices"] if d.get("classic") is False} & set(cache.devices)
  if expected in cache.devices:
    cache.legacy_address, cache.legacy_name = expected, cache.devices[expected]
    cache.lookup_after = time.monotonic() + RESULT_TTL
  cache.expires = time.monotonic() + RESULT_TTL
  # Named devices first (an OBD adapter usually has a name), then by name and address.
  return [{"address": mac, "name": name}
          for mac, name in sorted(cache.devices.items(), key=lambda d: (not d[1], d[1].lower(), d[0]))]


async def mutate(request):
  deadline = time.monotonic() + PROBE_DEADLINE_S   # from the request's arrival: the page waits 45 s from sending it
  bluetooth.guard(request, stationary=False)
  app = request.app
  operation = request.match_info["operation"]
  if request.content_length is None or request.content_length > 1024:
    return response({"ok": False, "error": "invalid"}, 400)
  try:
    body = json.loads(await request.read())
    if not isinstance(body, dict) or "expected" not in body:
      raise ValueError
    expected = body["expected"]
    if expected is not None and (not isinstance(expected, str) or not oc.ADDRESS.fullmatch(expected)):
      raise ValueError
    if operation in ("forget", "reconnect") and not expected:
      raise ValueError
    if app[bluetooth.LOCK].locked():
      raise Rejected("busy")
    async with app[bluetooth.LOCK]:
      check(app["params"], operation, expected)
      if operation == "scan":
        return response({"ok": True, "devices": await scan(app, expected)})
      cache = app[DISCOVERY]
      mac, name, ble_first = expected, "", False
      if operation == "register":
        mac = body.get("address")
        if not isinstance(mac, str) or mac not in cache.devices or time.monotonic() >= cache.expires:
          raise Rejected("expired")
        name, ble_first = cache.devices[mac], mac in cache.ble
      cancelled = threading.Event()
      try:
        bcm_probe = await asyncio.to_thread(update, app["params"], operation, expected, mac, name, ble_first,
                                            cancelled, deadline=deadline)
      except asyncio.CancelledError:
        cancelled.set()   # the browser went away: the worker thread runs on, but must not save
        raise
      cache.devices.clear()
      return response({"ok": True, **({"probe": bcm_probe} if bcm_probe else {})})
  except (ValueError, TypeError):
    return response({"ok": False, "error": "invalid"}, 400)
  except Rejected as exc:
    return response({"ok": False, "error": str(exc)}, 409)
  except BlockingIOError:
    return response({"ok": False, "error": "inUse"}, 409)
  except OSError:
    return response({"ok": False, "error": "storage"}, 500)


def register(app):
  app[DISCOVERY] = Discovery()
  app.router.add_get("/api/obd/device", status)
  app.router.add_post("/api/obd/device/{operation:scan|register|reconnect|forget}", mutate)
