#!/usr/bin/env python3
import argparse
import logging
import os
import socket

from aiohttp import web
from openpilot.common.realtime import set_core_affinity

from .server.app import make_app
from .server.config import DEFAULT_SETTINGS_PATH, WEB_DIR
from .server.services.remote_access import REMOTE_PORT
from .server.services.settings import settings_cache as _settings_cache


def main():
  # Core affinity is tunable via env. The default shares the background core
  # pool used by Carrot WebRTC; its dedicated video encoder is pinned separately.
  # Format: comma-separated core ids, e.g. CARROT_WEB_CORES="2,3".
  try:
    cores_env = os.environ.get("CARROT_WEB_CORES", "")
    cores = [int(c) for c in cores_env.split(",") if c.strip() != ""] or [0, 1, 2, 3]
    set_core_affinity(cores)
  except Exception:
    print("[carrot_server] failed to set core affinity")

  parser = argparse.ArgumentParser()
  parser.add_argument("--host", type=str, default="0.0.0.0")
  parser.add_argument("--port", type=int, default=7000)
  parser.add_argument("--settings", type=str, default=DEFAULT_SETTINGS_PATH,
                      help="path to carrot_settings.json")
  args = parser.parse_args()

  _settings_cache["path"] = args.settings

  if not os.path.isdir(WEB_DIR):
    raise RuntimeError(f"web dir not found: {WEB_DIR}")
  if not os.path.exists(_settings_cache["path"]):
    print(f"[WARN] settings file not found: {_settings_cache['path']}")

  logging.getLogger("aiohttp.access").setLevel(logging.WARNING)
  print(f"[carrot_server] serving {WEB_DIR} on {args.host}:{args.port}")
  socks = []
  remote_sock = _remote_socket(args.port)
  if remote_sock is not None:
    socks.append(remote_sock)
    print(f"[carrot_server] remote access listener on 127.0.0.1:{REMOTE_PORT}")
  web.run_app(make_app(), host=args.host, port=args.port, sock=socks or None)


def _remote_socket(local_port: int):
  """Loopback-only listener for the remote access tunnel (docs/carrot_remote_access_20261129.md)."""
  if REMOTE_PORT <= 0 or REMOTE_PORT == local_port:
    return None
  sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
  try:
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("127.0.0.1", REMOTE_PORT))
    sock.listen(128)
    sock.setblocking(False)
    return sock
  except OSError as exc:
    print(f"[carrot_server] remote access listener unavailable: {exc}")
    sock.close()
    return None


if __name__ == "__main__":
  main()
