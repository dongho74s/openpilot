"""Which turn lamps are lit right now, for the comma's own screens: one rhythm with the car's outside lamps and cluster.

- The driver's lever (carState.leftBlinker/rightBlinker) and the hazards: GM sends that a signal is on, not each flash,
  so the flashes are counted from the moment it comes on, lit first, 0.40 s lit and 0.35 s dark (the stock flasher; a
  one-touch signal of the Trailblazer reads on 2.25-2.31 s = three of them, as on the Traverse).
- A side openpilot flashes through the OBD dongle (automatic lane change; carState never shows it): lit exactly while
  obd_control says so, as the external HUD and the B1 board do.
Display only.
"""
from openpilot.selfdrive.carrot.cluster.cluster_obd_turn import ObdTurnReader

FLASH_ON_S = 0.40    # obd_control.BLINK_ON_S
FLASH_OFF_S = 0.35   # obd_control.BLINK_OFF_S
READ_S = 0.01        # look at obd_control's status every drawn frame


class TurnLamps:
  def __init__(self, reader=None):
    self.reader = reader or ObdTurnReader(sides=("left", "right", "hazard"), read_s=READ_S)
    self.reset()

  def reset(self):
    self.car, self.since = (False, False), 0.0
    self.left = self.right = False           # the signal is on
    self.left_lit = self.right_lit = False   # its lamp is lit this moment

  def update(self, car_state, now: float) -> None:
    """Once per drawn frame; now: a monotonic time in seconds, car_state: None while it is not known."""
    hazard = bool(getattr(car_state, "hazardLights", False))
    car = (hazard or bool(getattr(car_state, "leftBlinker", False)), hazard or bool(getattr(car_state, "rightBlinker", False)))
    if car != self.car:
      self.car, self.since = car, now   # another signal: the flasher starts over with a lit phase
    lit = (now - self.since) % (FLASH_ON_S + FLASH_OFF_S) < FLASH_ON_S
    side, obd_lit = self.reader.read()
    obd = (side in ("left", "hazard"), side in ("right", "hazard"))
    self.left, self.right = car[0] or obd[0], car[1] or obd[1]
    self.left_lit = obd_lit if obd[0] else car[0] and lit
    self.right_lit = obd_lit if obd[1] else car[1] and lit
