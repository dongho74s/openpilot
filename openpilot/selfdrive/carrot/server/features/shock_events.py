"""Parked shock events: list + audio/video clip download for the web UI."""
from __future__ import annotations

import re
from pathlib import Path

from aiohttp import web

from openpilot.system.carrot_shock import EVENTS_PATH, read_events

# shock-<id>.wav, shock-<id>-{wide,road,driver}.mp4/.h264 (legacy
# single video clip has no camera suffix).
_CLIP_NAME = re.compile(r"^shock-[A-Za-z0-9-]+(-(wide|road|driver))?\.(wav|mp4|h264)$")
_CONTENT_TYPES = {".wav": "audio/wav", ".mp4": "video/mp4", ".h264": "video/h264"}


async def api_shock_events(request: web.Request) -> web.Response:
  events = read_events(EVENTS_PATH, limit=50)
  return web.json_response({"ok": True, "events": events})


async def api_shock_clip(request: web.Request) -> web.StreamResponse:
  name = request.match_info["name"]
  if not _CLIP_NAME.match(name):
    raise web.HTTPNotFound()
  clip_path = Path(EVENTS_PATH).parent / "clips" / name
  if not clip_path.is_file():
    raise web.HTTPNotFound()
  return web.FileResponse(clip_path, headers={"Content-Type": _CONTENT_TYPES[clip_path.suffix]})


def register(app: web.Application) -> None:
  app.router.add_get("/api/shock_events", api_shock_events)
  app.router.add_get("/api/shock_events/clip/{name}", api_shock_clip)
