"""One log line for every press of the remote window's buttons (lane change, hazards, high beam, reverse lamps, cruise
set speed), with its outcome, to carrot_server's output (/tmp/carrot_server.log on the device).

Why (2026-12-16): "presses get lost now and then, or the link drops" after a drive could not be checked: the car's
processes log a press only once it reaches them, and a refused one (too late, stale, no dongle, ...) left no trace.

  [press] /api/obd/lane_change side=right 409 obd_lane_change_late age=1.83s took=3ms via=remote

age: from the tap (the page's estimate on the device clock, never later than the real tap) to now, from a body the
handler read ("-" otherwise); took: the server's own time on it; via: the remote access tunnel or the local listener.
Presses the remote gate turns away are logged there.
"""
from __future__ import annotations

import json
import math
import time

from aiohttp import web

from . import remote_gate

PRESS_PATHS = frozenset({"/api/obd/lane_change", "/api/obd/hazard", "/api/obd/high_beam", "/api/obd/high_beam/lamp",
                         "/api/obd/reverse_lamp", "/api/obd/reverse_lamp/blink", "/api/cruise/speed_step"})


def _line(request: web.Request, status: int, resp, t0: float) -> str:
  # only a body the handler already read (aiohttp keeps it): never waits for one it did not need, as the high beam and
  # reverse lamp flashes do not (Codex review 2026-12-16 round 2 P2-2: a slow body held their answer back)
  raw = getattr(request, "_read_bytes", None)
  try:
    body = json.loads(raw) if raw else {}
  except Exception:
    body = {}
  body = body if isinstance(body, dict) else {}
  press = body.get("press_mono")
  try:
    age = f"{time.monotonic() - press:.2f}s" if type(press) in (int, float) and math.isfinite(press) else "-"
  except OverflowError:
    age = "-"
  code = "ok" if status < 400 else "error"
  if status >= 400 and isinstance(getattr(resp, "body", None), bytes):
    try:
      answer = json.loads(resp.body)
      code = str(answer.get("error_code") or code)[:40] if isinstance(answer, dict) else code
    except ValueError:
      pass
  what = next((f"{k}={str(body[k]).lower()}" for k in ("side", "dir", "on")
               if type(body.get(k)) in (str, bool) and len(str(body[k])) <= 8), "-")
  via = "remote" if remote_gate.is_remote(request) else "local"
  took = (time.monotonic() - t0) * 1000
  return f"[press] {request.path} {what} {status} {code} age={age} took={took:.0f}ms via={via}"


@web.middleware
async def press_log_mw(request: web.Request, handler):
  if request.method != "POST" or request.path not in PRESS_PATHS:
    return await handler(request)
  t0 = time.monotonic()
  status, resp = 500, None
  try:
    resp = await handler(request)
    status = resp.status
    return resp
  except web.HTTPException as e:
    status = e.status
    raise
  finally:
    try:
      print(_line(request, status, resp, t0), flush=True)
    except Exception:
      pass
