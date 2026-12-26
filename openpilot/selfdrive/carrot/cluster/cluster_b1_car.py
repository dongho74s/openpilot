"""Tire pressures and distance-to-empty from the Carrot-B1 board, for the HUD and welcome screen.

Both live only on the low-speed CAN, which the comma hears through the board. The board POSTs raw
frames to the web server (b1_wifi.frames_post), which decodes the TPMS and range frames into
B1_CAR_PATH stamped with time.monotonic. Tire pressures only arrive every 1.5-2.5 min while
driving (Trailblazer, 2026-12-25) and change slowly, so the last ones stay for B1_TIRES_MAX_AGE_S, over a
reboot too (b1_wifi.restore_tires); the range stays for B1_CAR_MAX_AGE_S. Older counts as no reading.
"""
from __future__ import annotations

import json
import math
import os
import time

try:
  from cluster_models import TpmsInfo
except ModuleNotFoundError:
  from openpilot.selfdrive.carrot.cluster.cluster_models import TpmsInfo

B1_CAR_PATH = "/dev/shm/b1-car.json"
B1_CAR_MAX_AGE_S = 600.0
B1_TIRES_MAX_AGE_S = 12 * 3600.0   # b1_wifi.B1_TIRES_KEEP_S
B1_CAR_READ_S = 1.0
KPA_TO_PSI = 0.145038


def _fresh(status: dict, key: str, now: float, max_age: float = B1_CAR_MAX_AGE_S) -> bool:
  stamp = status.get(key + "Mono", status.get("mono"))
  return type(stamp) in (int, float) and math.isfinite(stamp) and 0.0 <= now - stamp <= max_age


def decode_b1_car(status: dict, now: float) -> tuple[TpmsInfo, float | None]:
  """(pressures in psi, range km) from one b1-car.json record; stale or nonsense parts are empty."""
  tpms = TpmsInfo()
  tires = status.get("tiresKpa")
  if isinstance(tires, dict) and _fresh(status, "tiresKpa", now, B1_TIRES_MAX_AGE_S):
    psi = {}
    for key in ("fl", "fr", "rl", "rr"):
      value = tires.get(key)
      psi[key] = value * KPA_TO_PSI if type(value) in (int, float) and 0.0 < value < 600.0 else None
    tpms = TpmsInfo(**psi)
  range_km = status.get("rangeKm")
  if not (type(range_km) in (int, float) and math.isfinite(range_km) and 0.0 < range_km < 3000.0
          and _fresh(status, "rangeKm", now)):
    range_km = None
  return tpms, range_km


class B1CarReader:
  def __init__(self, path: str = B1_CAR_PATH, mono=time.monotonic) -> None:
    self.path, self.mono = path, mono
    self.next_read = 0.0
    self.mtime_ns: int | None = None
    self.status: dict = {}

  def read(self) -> tuple[TpmsInfo, float | None]:
    now = self.mono()
    if now >= self.next_read:
      self.next_read = now + B1_CAR_READ_S
      try:
        mtime_ns = os.stat(self.path).st_mtime_ns
        if mtime_ns != self.mtime_ns:
          self.mtime_ns = mtime_ns
          with open(self.path) as f:
            status = json.load(f)
          self.status = status if isinstance(status, dict) else {}
      except (OSError, ValueError):
        self.mtime_ns, self.status = None, {}
    return decode_b1_car(self.status, now)
