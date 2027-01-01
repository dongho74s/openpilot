"""The comma's own screens flash with the outside lamps, the driver's signal and openpilot's alike (turn_lamps)."""
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import obd_control, turn_lamps
from openpilot.selfdrive.carrot.cluster.cluster_obd_turn import ObdTurnReader


class Reader:
  value = (None, False)

  def read(self):
    return self.value


def car(left=False, right=False, hazard=False):
  return NS(leftBlinker=left, rightBlinker=right, hazardLights=hazard)


def shown(lamps):
  return lamps.left, lamps.left_lit, lamps.right, lamps.right_lit


def test_the_rhythm_is_obd_controls():
  assert (turn_lamps.FLASH_ON_S, turn_lamps.FLASH_OFF_S) == (obd_control.BLINK_ON_S, obd_control.BLINK_OFF_S)
  assert turn_lamps.FLASH_ON_S + turn_lamps.FLASH_OFF_S == pytest.approx(obd_control.LEVER_BEAT_S)


@pytest.mark.parametrize("start", [100.0, 100.33, 100.71])
def test_the_drivers_signal_starts_lit_whenever_it_comes_on(start):
  lamps = turn_lamps.TurnLamps(Reader())
  lamps.update(car(), start - 1)
  assert shown(lamps) == (False,) * 4
  for after, lit in ((0, True), (0.39, True), (0.41, False), (0.74, False), (0.76, True), (1.16, False), (1.51, True)):
    lamps.update(car(left=True), start + after)
    assert shown(lamps) == (True, lit, False, False), after


def test_another_side_starts_over_and_hazards_light_both():
  lamps = turn_lamps.TurnLamps(Reader())
  lamps.update(car(left=True), 0.0)
  lamps.update(car(right=True), 0.5)
  assert shown(lamps) == (False, False, True, True)
  lamps.update(car(hazard=True), 1.0)
  assert shown(lamps) == (True,) * 4
  lamps.update(None, 1.1)
  assert shown(lamps) == (False,) * 4


def test_openpilots_signal_follows_the_dongle(tmp_path):
  path, now = tmp_path / "status", [50.0]
  lamps = turn_lamps.TurnLamps(ObdTurnReader(str(path), lambda: now[0], sides=("left", "right", "hazard"), read_s=0))

  def tell(turn, flash):
    path.write_text(json.dumps({"turn": turn, "flash": flash, "mono": now[0]}) + " " * int(now[0] * 10 % 97))
    import os
    os.utime(path, ns=(int(now[0] * 1e9),) * 2)
  # the lever's one-touch signal ends and the dongle goes on: each screen edge is the dongle's own, late ones too
  lamps.update(car(left=True), 47.75)
  for at, turn, flash in ((50.0, "left", True), (50.45, "left", False), (50.9, "left", True), (51.3, None, False)):
    now[0] = at
    tell(turn, flash)
    lamps.update(car(), at)
    assert shown(lamps) == (turn == "left", flash, False, False)
  now[0] = 52.0
  tell("hazard", True)
  lamps.update(car(), 52.0)
  assert shown(lamps) == (True,) * 4
