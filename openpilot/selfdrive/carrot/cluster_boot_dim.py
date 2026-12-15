#!/usr/bin/env python3
"""Turn the external HUD's backlight off early in boot.

The TURZX panel shows its own boot logo from the moment the comma powers its USB port until a host command sets its
brightness, and cluster_autorun sends one only once manager is up: on 2026-12-16 the panel enumerated 4 s into boot and
was dimmed 54 s in. launch_chffrplus.sh starts this in the background first thing (7 s into boot) and goes on without
waiting; it retries until the panel shows up, for at most BOOT_DIM_WINDOW_S, and leaves a HUD that is off alone.

It is kept light on purpose: importing cluster_autorun (native Params, hardware) alone took 3.5 s on the device, so the
HUD setting is read straight from its Params file and only the USB display module is loaded.
"""
from __future__ import annotations

import locale
import os
import sys
import time
from pathlib import Path

BOOT_DIM_WINDOW_S = 20.0
RETRY_S = 0.5
PARAMS_DIR = Path("/data/params/d")
HUD_PARAM = "ClusterHud"
CLUSTER_DIR = Path(__file__).resolve().parent / "cluster"


def _hud_mode() -> int:
  try:
    return int((PARAMS_DIR / HUD_PARAM).read_text().strip() or 0)
  except (OSError, ValueError):
    return 0


def _dim_once(product: int) -> bool:
  """Send brightness 0 the way cluster_autorun's standby dim does; False while the panel is not there yet."""
  from cluster_usb_display import TuringUsbDisplay, find_supported_usb_product

  if find_supported_usb_product(product) is None:
    return False
  display = TuringUsbDisplay(brightness=0, display_fps=0, expected_product_id=product)
  try:
    display.dim_for_standby()
    return True
  except Exception as exc:
    print(f"[cluster_boot_dim] dim failed: {exc}", flush=True)
    return False
  finally:
    display.close()


def main() -> int:
  for candidate in ("C.UTF-8", "C"):
    try:
      locale.setlocale(locale.LC_ALL, candidate)
    except locale.Error:
      continue
    os.environ["LC_ALL"] = candidate
    break
  if str(CLUSTER_DIR) not in sys.path:
    sys.path.insert(0, str(CLUSTER_DIR))
  from cluster_usb_display import product_id_for_hud_mode
  from cluster_wifi_protocol import load_config

  product = product_id_for_hud_mode(_hud_mode())
  if product is None:
    return 0
  try:
    if product == 0x0092 and load_config() is not None:
      return 0   # an S3 Wi-Fi bridge stands in for the USB panel; cluster_autorun handles it
  except (RuntimeError, OSError):
    return 0
  deadline = time.monotonic() + BOOT_DIM_WINDOW_S
  while time.monotonic() < deadline:
    if _dim_once(product):
      print(f"[cluster_boot_dim] sent brightness 0 at uptime {time.clock_gettime(getattr(time, "CLOCK_BOOTTIME", time.CLOCK_MONOTONIC)):.1f} s", flush=True)
      return 0
    time.sleep(RETRY_S)
  print("[cluster_boot_dim] external HUD not found in time", flush=True)
  return 1


if __name__ == "__main__":
  sys.exit(main())
