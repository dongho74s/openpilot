"""A cancel press in P no longer shuts the device down (2026-12-05); it still cancels as before."""
import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.car.car_specific import CarSpecificEvents

EventName = log.OnroadEvent.EventName


class RecordingParams:
  def __init__(self):
    self.writes = []

  def get_bool(self, _key, *_args, **_kwargs):
    return False

  def put_bool(self, key, value, *_args, **_kwargs):
    self.writes.append((key, value))

  put_bool_nonblocking = put_bool


@pytest.mark.parametrize("pressed", [True, False])
def test_cancel_in_park_cancels_without_shutdown(pressed):
  CP = car.CarParams.new_message(brand="gm", networkLocation="fwdCamera", pcmCruise=False)
  events = CarSpecificEvents(CP)
  events.params = RecordingParams()
  CS = car.CarState.new_message(gearShifter="park", buttonEvents=[{"type": "cancel", "pressed": pressed}])
  CS.cruiseState.available = True
  names = events.update(CS, car.CarState.new_message(), car.CarControl.new_message()).names
  assert EventName.buttonCancel in names
  assert ("DoShutdown", True) not in events.params.writes
