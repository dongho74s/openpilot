#!/usr/bin/env python3
"""Turn the external HUD's backlight off early in boot.

The TURZX panel shows its own boot logo from the moment the comma powers its USB port until a host command sets its
brightness, and cluster_autorun sends one only once manager is up: on 2026-12-16 the panel enumerated 4 s into boot and
was dimmed 54 s in. launch_chffrplus.sh starts this in the background first thing (7 s into boot) and goes on without
waiting; it retries until the panel shows up, for at most BOOT_DIM_WINDOW_S, and leaves a HUD that is off alone.
"""
from __future__ import annotations

import sys
import time

BOOT_DIM_WINDOW_S = 20.0
RETRY_S = 0.5


def main() -> int:
  from openpilot.selfdrive.carrot import cluster_autorun as autorun

  autorun._configure_autorun_locale()
  autorun._ensure_cluster_paths()
  from cluster_usb_display import product_id_for_hud_mode

  product = product_id_for_hud_mode(autorun._read_hud_mode(autorun.Params()))
  if product is None:
    return 0
  deadline = time.monotonic() + BOOT_DIM_WINDOW_S
  while time.monotonic() < deadline:
    if autorun._turn_off_supported_usb_device(product, "boot logo"):
      return 0
    time.sleep(RETRY_S)
  print("[cluster_boot_dim] external HUD not found in time", flush=True)
  return 1


if __name__ == "__main__":
  sys.exit(main())
