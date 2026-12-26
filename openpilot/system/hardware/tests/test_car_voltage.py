import json

import pytest

from openpilot.system.hardware import car_voltage as cv

CAR = "CHEVROLET_TRAILBLAZER"


def frame(volts):
  return (0x12A, bytes([0x10, 0xF0, 0x70, round(volts / 0.125), 0, 0, 0x30, 0x85]), 0)


def learn(path, raw, volts, ignition, fingerprint=CAR, seconds=20, start=100.0, meter=None):
  meter = meter or cv.CarVoltage(lambda: [(0x120, bytes(5), 0), frame(volts)], path)
  for tick in range(seconds * 2):
    meter.update(raw, ignition, fingerprint, start + tick * 0.5)
  return meter


@pytest.fixture
def path(tmp_path):
  return str(tmp_path / "offset.json")


def test_nothing_learned_changes_nothing(path):
  assert cv.corrected_mv(11700, path) == 11700


def test_parked_difference_is_added(path):
  learn(path, 11600, 12.5, False)
  assert json.loads(open(path).read()) == {"parked": 900}
  assert cv.corrected_mv(11700, path) == 12600   # healthy: 11.8 V no longer powers the comma off
  assert cv.corrected_mv(10850, path) == 11750   # truly low: it still does


def test_running_difference_counts_less_until_the_parked_one_is_known(path):
  meter = learn(path, 13125, 14.125, True)       # the photos of 2026-12-26
  assert cv.corrected_mv(11700, path) == 12400
  meter.read_can = lambda: [frame(12.5)]
  learn(path, 11700, 12.5, False, start=200.0, meter=meter)
  assert cv.read_offsets(path) == {"running": 1000, "parked": 800}
  assert cv.corrected_mv(11700, path) == 12500


def test_a_very_low_reading_is_never_raised(path):
  learn(path, 11600, 12.5, False)
  assert cv.corrected_mv(10499, path) == 10499


@pytest.mark.parametrize("raw, volts, fingerprint", [
  (11600, 12.5, "CHEVROLET_TRAVERSE"), (11600, 12.5, ""), (None, 12.5, CAR),
  (11600, 14.0, CAR),    # 2.4 V apart: not wiring
  (13000, 12.0, CAR),    # the car below the panda
  (11600, 0.0, CAR),     # no reading
])
def test_nonsense_is_not_learned(path, raw, volts, fingerprint):
  learn(path, raw, volts, False, fingerprint)
  assert cv.read_offsets(path) == {}


def test_no_samples_right_after_the_ignition_changes_or_while_the_car_sleeps(path):
  learn(path, 11600, 12.5, False, seconds=5)
  assert cv.read_offsets(path) == {}
  learn(path, 11600, 12.5, False, meter=cv.CarVoltage(lambda: None, path))
  assert cv.read_offsets(path) == {}


@pytest.mark.parametrize("content", ["", "[]", '{"parked": 9000}', '{"parked": -5}', '{"parked": "900"}', '{"parked": true}'])
def test_a_damaged_file_is_ignored(path, content):
  with open(path, "w") as f:
    f.write(content)
  assert cv.corrected_mv(11700, path) == 11700


def test_shutdown_gate_uses_the_corrected_voltage(path, monkeypatch):
  from openpilot.system.hardware.automatic_shutdown import automatic_shutdown_reason
  from openpilot.system.hardware.tests.test_automatic_shutdown import Messages, request
  learn(path, 11600, 12.5, False)
  sm = Messages()
  sm["peripheralState"].voltage = 11700
  assert automatic_shutdown_reason(request(), sm, 100.) == "low_voltage"
  monkeypatch.setattr(cv, "OFFSET_PATH", path)
  assert automatic_shutdown_reason(request(), sm, 100.) is None
  sm["peripheralState"].voltage = 10800
  assert automatic_shutdown_reason(request(), sm, 100.) == "low_voltage"


def test_a_failing_read_does_not_reach_hardwared(path):
  def broken():
    raise RuntimeError("no socket")
  learn(path, 11600, 12.5, False, meter=cv.CarVoltage(broken, path))
  assert cv.read_offsets(path) == {}


def test_a_day_with_the_hardwared_order_shuts_down_at_the_cars_voltage(path):
  """The panda 0.9 V low: a battery falling 1 mV a step powers the comma off at the car's 11.8 V, not at 12.7 V."""
  learn(path, 11600, 12.5, False)
  low = next(raw for raw in range(11900, 10000, -1) if cv.corrected_mv(raw, path) < 11800)
  assert low + 900 == 11799
