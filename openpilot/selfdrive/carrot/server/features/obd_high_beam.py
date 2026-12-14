"""Carrot web high-beam button: POST /api/obd/high_beam asks obd_control for one high-beam flash.

obd_control (Traverse, ObdHighBeamButton on, car on) reads the press time from BEAM_PATH and flashes the high beam twice
through the OBD dongle (BCM CPID 02 middle pair, bit 0x02). The press carries time.monotonic(), the clock obd_control
reads on the same device, so a press it cannot start within 2 s is dropped there. The remote tunnel lets it through
too (remote_gate.REMOTE_ROUTES, session + exact Origin).
"""
from __future__ import annotations

import json
import os
import time
from urllib.parse import urlsplit

from aiohttp import web

BEAM_PATH = "/dev/shm/obd-high-beam"       # obd_control.BEAM_PATH
STATUS_PATH = "/dev/shm/obd-control.json"  # obd_control.STATUS_PATH


def _params():
  from openpilot.common.params import Params   # native: on the device only
  return Params()


def _status(path: str = STATUS_PATH) -> dict:
  try:
    with open(path) as f:
      st = json.load(f)
  except (OSError, ValueError):
    return {}
  return st if isinstance(st, dict) else {}


def write_press(path: str = BEAM_PATH, now=time.monotonic) -> None:
  tmp = f"{path}.{os.getpid()}.tmp"
  with open(tmp, "w") as f:
    f.write(f"{now():.6f}\n")   # not rounded up past the moment obd_control reads its clock
  os.replace(tmp, path)


def _cross_site(request: web.Request) -> bool:
  """A write started from another site (the local listener has no session gate; features/bluetooth.py guards alike)."""
  origin = request.headers.get("Origin")
  return bool(origin and urlsplit(origin).netloc != request.host) or request.headers.get("Sec-Fetch-Site") == "cross-site"


async def api_obd_high_beam(request: web.Request) -> web.Response:
  if _cross_site(request):
    return web.json_response({"ok": False, "error": "same-origin requests only"}, status=403)
  if request.content_type != "application/json":
    return web.json_response({"ok": False, "error": "application/json required"}, status=415)
  params = _params()
  if not params.get_bool("ObdHighBeamButton"):
    return web.json_response({"ok": False, "error": "high beam button is off", "error_code": "obd_high_beam_off"},
                             status=409)
  if not params.get_bool("IsOnroad"):
    return web.json_response({"ok": False, "error": "the car is off", "error_code": "obd_high_beam_offroad"}, status=409)
  if not _status().get("connected"):
    return web.json_response({"ok": False, "error": "OBD dongle not connected", "error_code": "obd_high_beam_no_dongle"},
                             status=409)
  try:
    write_press()
  except OSError as e:
    return web.json_response({"ok": False, "error": f"could not pass the press on: {e}"}, status=500)
  return web.json_response({"ok": True})


def register(app: web.Application) -> None:
  app.router.add_post("/api/obd/high_beam", api_obd_high_beam)
