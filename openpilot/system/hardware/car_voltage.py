"""The car battery's voltage as the car itself measures it, for the low-voltage shutdown and the parked display.

The panda measures at the OBD port and reads low: 13.1 V where the Trailblazer's own cluster showed 14.1 V
(2026-12-26). The shutdown setting compared that reading, so 11.8 V really meant about 12.8 V, a healthy battery. The
car sends its own measurement (0x12A byte3, vehicle_care.decode_system_voltage) only while its bus is awake, so
CarVoltage learns the difference then and corrected_mv() adds it to the panda's reading once the car sleeps.

Ignition on and off are learned apart: the comma draws more while driving, which drops more in the wiring. Until the
difference with the ignition off is known, the running one counts less RUNNING_MARGIN_MV, so the battery is never
drained on a guess. A panda reading below RAW_FLOOR_MV is never raised.
"""
from collections import deque
import json
import os
import statistics

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.vehicle_care import decode_system_voltage

OFFSET_PATH = "/data/car-voltage-offset.json"
FINGERPRINTS = ("CHEVROLET_TRAILBLAZER", "CHEVROLET_TRAILBLAZER_CC")   # cars whose 0x12A was checked against their own cluster
VOLTAGE_ADDRESS, VOLTAGE_BUS = 0x12A, 0
OFFSET_MAX_MV = 1500
RUNNING_MARGIN_MV = 300
RAW_FLOOR_MV = 10500
SAMPLES_MIN, SAMPLES_MAX = 10, 60
SAMPLE_INTERVAL_S = 1.0
SETTLE_S = 5.0            # after the ignition changes, while both voltages move
SAVE_STEP_MV = 50


def _valid(value) -> bool:
  return type(value) is int and 0 <= value <= OFFSET_MAX_MV


def read_offsets(path: str | None = None) -> dict[str, int]:
  try:
    with open(path or OFFSET_PATH) as f:
      saved = json.load(f)
    return {key: saved[key] for key in ("parked", "running") if _valid(saved.get(key))}
  except (OSError, ValueError, AttributeError):
    return {}


def offset_mv(offsets: dict[str, int]) -> int:
  if "parked" in offsets:
    return offsets["parked"]
  return max(0, offsets.get("running", 0) - RUNNING_MARGIN_MV)


def corrected_mv(raw_mv, path: str | None = None):
  """The panda's reading with the learned difference; unchanged when nothing is learned or it is already very low."""
  return raw_mv if raw_mv < RAW_FLOOR_MV else raw_mv + offset_mv(read_offsets(path))


class CarVoltage:
  """Learns the difference in hardwared's loop. read_can gives the last (address, data, bus) frames, newest batch first."""
  def __init__(self, read_can, path: str | None = None):
    self.read_can = read_can
    self.path = path or OFFSET_PATH
    self.offsets = read_offsets(self.path)
    self.samples = {key: deque(maxlen=SAMPLES_MAX) for key in ("parked", "running")}
    self.ignition: bool | None = None
    self.changed_at = 0.0
    self.sampled_at = float("-inf")

  def update(self, raw_mv, ignition: bool, fingerprint: str, now: float) -> None:
    if ignition != self.ignition:
      self.ignition, self.changed_at = ignition, now
      self.samples["running" if ignition else "parked"].clear()
    if (raw_mv is None or fingerprint not in FINGERPRINTS or now - self.changed_at < SETTLE_S or
        now - self.sampled_at < SAMPLE_INTERVAL_S):
      return
    try:
      self._sample(raw_mv, "running" if ignition else "parked", now)
    except Exception:   # a display-grade reading must never stop hardwared
      self.sampled_at = now + 60.0
      cloudlog.exception("car voltage reading failed")

  def _sample(self, raw_mv, key: str, now: float) -> None:
    for address, data, bus in self.read_can() or ():
      if address != VOLTAGE_ADDRESS or bus != VOLTAGE_BUS:
        continue
      volts = decode_system_voltage(data)
      difference = None if volts is None else round(volts * 1000 - raw_mv)
      if _valid(difference):
        self.sampled_at = now
        self._learn(key, difference)
      return

  def _learn(self, key: str, difference: int) -> None:
    samples = self.samples[key]
    samples.append(difference)
    if len(samples) < SAMPLES_MIN:
      return
    value = round(statistics.median(samples))
    if key in self.offsets and abs(value - self.offsets[key]) < SAVE_STEP_MV:
      return
    offsets = {**self.offsets, key: value}
    try:
      with open(self.path + ".tmp", "w") as f:
        json.dump(offsets, f)
      os.replace(self.path + ".tmp", self.path)
    except OSError:
      return
    self.offsets = offsets
    cloudlog.info(f"car voltage: {key} difference {value} mV")
