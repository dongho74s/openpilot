"""Carrot web remote's cruise set-speed buttons (the Drive tab's remote window, always there).

POST /api/cruise/speed_step {"dir": "up"|"down", "press_mono": s, "page": str, "seq": int} passes one press to
VCruiseCarrot (selfdrive/car/cruise.py) through the web command journal's 'speed' channel (bluetooth.model.WEB_RUNTIME,
WEB_SPEED_ACTIONS; an entry lives 0.4 s). VCruiseCarrot moves the set speed to the next multiple of 5 (km/h, mph on an
imperial car) up or down, only while openpilot is engaged and sets the speed itself; a press it cannot take then is
dropped, and the remote window's set speed (from the live stream) shows whether it moved.

press_mono, page and seq work as for the lane-change buttons (features/obd_turn_buttons.py): a press that took more than
PRESS_MAX_AGE_S to get here (a slow phone network through the remote tunnel, say), or that is numbered no higher than one
the page already sent, is refused, so the set speed never moves seconds after the tap or from a press the driver already
followed with another. GET answers {"mono"}, the device clock the page estimates press times on. Both routes work through
the remote tunnel too (remote_gate.REMOTE_ROUTES), like the lane-change buttons.
"""
from __future__ import annotations

import time

from aiohttp import web

from .obd_turn_buttons import LANE_PRESS_EARLY_S, _json_body, _params, _pb, _press_age, _refuse, _stale_press

SPEED_ACTIONS = {"up": "speedUp5", "down": "speedDown5"}
PRESS_MAX_AGE_S = 1.5   # from the tap to here, as for a lane change

_writer = None


def send_speed_step(action: str, now=time.monotonic) -> None:
  """One speedUp5/speedDown5 event in the web command journal (VCruiseCarrot reads it once, within 0.4 s)."""
  global _writer
  from openpilot.selfdrive.carrot.bluetooth.model import WEB_RUNTIME, CommandWriter
  if _writer is None:
    _writer = CommandWriter(root=WEB_RUNTIME)
  _writer.speed("web", action, now())


async def api_cruise_speed_step_get(request: web.Request) -> web.Response:
  return web.json_response({"ok": True, "mono": time.monotonic()})


async def api_cruise_speed_step(request: web.Request) -> web.Response:
  body, error = await _json_body(request)
  if error is not None:
    return error
  action = SPEED_ACTIONS.get(body.get("dir"))
  if action is None:
    return web.json_response({"ok": False, "error": "dir must be up or down"}, status=400)
  if _stale_press("speed", body):   # first: a newer press outranks this one even if it was refused
    return _refuse("a newer press was already taken", "cruise_step_stale")
  if not _pb(_params(), "IsOnroad"):
    return _refuse("the car is off", "cruise_step_offroad")
  age = _press_age(body.get("press_mono"))   # last, right before passing it on: every wait above counts
  if age is None or not -LANE_PRESS_EARLY_S <= age <= PRESS_MAX_AGE_S:
    return _refuse("the press arrived too late" if age is not None else "press time missing", "cruise_step_late")
  try:
    send_speed_step(action)
  except OSError as e:
    return web.json_response({"ok": False, "error": f"could not pass the press on: {e}"}, status=500)
  return web.json_response({"ok": True})


def register(app: web.Application) -> None:
  app.router.add_get("/api/cruise/speed_step", api_cruise_speed_step_get)
  app.router.add_post("/api/cruise/speed_step", api_cruise_speed_step)
