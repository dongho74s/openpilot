"""Comma hotspot on/off for the drive screen's right-column toggle.

The hotspot is the NetworkManager connection WifiManager creates
(openpilot/system/ui/lib/wifi_manager.py: connection id "Hotspot", SSID
weedle-<dongle>). Toggling it here activates/deactivates that same
connection with nmcli, so the comma UI, HotspotOnBoot and this button all
drive one state. Nothing is persisted: HotspotOnBoot stays the boot-time
choice, this is only the live switch.

Local page only: the route is deliberately absent from
remote_gate.REMOTE_ROUTES, so the remote tunnel cannot flip the hotspot
(and cut its own path) from outside.
"""
from __future__ import annotations

import asyncio

from aiohttp import web

HOTSPOT_CONNECTION = "Hotspot"
_NMCLI_TIMEOUT_S = 20.0


def parse_active_connections(output: str) -> list[str]:
  """Names from `nmcli -t -f NAME con show --active` (colon-escaped)."""
  names = []
  for raw in output.splitlines():
    name = raw.replace("\\:", ":").strip()
    if name:
      names.append(name)
  return names


def hotspot_active(active_names: list[str]) -> bool:
  return HOTSPOT_CONNECTION in active_names


def toggle_command(enabled: bool) -> list[str]:
  return ["nmcli", "con", "up" if enabled else "down", HOTSPOT_CONNECTION]


async def _run_nmcli(args: list[str]) -> tuple[int, str]:
  proc = await asyncio.create_subprocess_exec(
    *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
  try:
    out, _ = await asyncio.wait_for(proc.communicate(), timeout=_NMCLI_TIMEOUT_S)
  except asyncio.TimeoutError:
    proc.kill()
    await proc.wait()
    raise
  return proc.returncode or 0, out.decode("utf-8", "replace")


async def _hotspot_state() -> bool:
  code, out = await _run_nmcli(["nmcli", "-t", "-f", "NAME", "con", "show", "--active"])
  if code != 0:
    raise RuntimeError(out.strip() or "nmcli con show failed")
  return hotspot_active(parse_active_connections(out))


async def api_hotspot_get(request: web.Request) -> web.Response:
  try:
    enabled = await _hotspot_state()
  except Exception as exc:
    return web.json_response({"ok": False, "error": str(exc)}, status=503)
  return web.json_response({"ok": True, "enabled": enabled})


async def api_hotspot_post(request: web.Request) -> web.Response:
  try:
    body = await request.json()
  except Exception:
    body = {}
  if not isinstance(body, dict) or not isinstance(body.get("enabled"), bool):
    return web.json_response({"ok": False, "error": "enabled (bool) required"}, status=400)
  enabled = body["enabled"]
  try:
    if await _hotspot_state() != enabled:
      code, out = await _run_nmcli(toggle_command(enabled))
      if code != 0:
        return web.json_response({"ok": False, "error": out.strip() or "nmcli failed"}, status=503)
    # Report the state NetworkManager settled in, not the one requested.
    actual = await _hotspot_state()
  except Exception as exc:
    return web.json_response({"ok": False, "error": str(exc)}, status=503)
  return web.json_response({"ok": True, "enabled": actual})


def register(app: web.Application) -> None:
  app.router.add_get("/api/hotspot", api_hotspot_get)
  app.router.add_post("/api/hotspot", api_hotspot_post)
