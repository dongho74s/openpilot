"""UTF-8 JSON for high-volume read endpoints. Keep aiohttp for non-plain payloads."""
from aiohttp import web

from openpilot.common.visuals import native_visuals

_native = native_visuals("web")


def read_response(payload, *, normalize=None):
  if _native is not None:
    data = _native.json_bytes(payload)
    if data is not None:
      return web.Response(body=data, content_type="application/json", charset="utf-8")
  return web.json_response(normalize(payload) if normalize else payload)
