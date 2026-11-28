"""Keep the car's control frames flowing while manager swaps controlsd and joystickd for the RC 2 switch.

card sends CAN only while carControl is alive. When the RC 2 switch (Carrot web Rc2RemoteControl) changes during a
drive, manager stops one controls process once openpilot has been disengaged for a second and spawns the other
(process_config._SwitchWhenDisengaged). The new process needs seconds before its first carControl (on a parked comma 4
about 2 s for joystickd and 4.5 s for controlsd just to import). Without our frames a GM ECM and steering module fault
cruise and LKAS within about half a second, and the fault holds until the car is restarted (route 0000027a on
2026-11-29: accFaulted 0.54 s after the last sendcan).

While such a swap is under way, meaning the switch asks for the other mode than the last live controls process ran,
and the last real carControl was fully inactive, the bridge stands in with that carControl made inactive, for at most
MAX_GAP_S. Any other gap is left as before and card goes quiet: a controls process that stops on its own, one that
stops while engaged, and the start of a drive before any controls process has been seen.
"""
from openpilot.cereal import car

MAX_GAP_S = 20.0  # spawned controlsd imports in about 4.5 s on a parked comma 4; leave room for a busy onroad CPU

VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert


def is_inactive(cc) -> bool:
  return not (cc.enabled or cc.latActive or cc.longActive)


def inactive_control(last_cc, steering_angle_deg: float):
  """last_cc without anything that acts: no lateral or longitudinal control, no cruise buttons, no alerts."""
  cc = last_cc.copy() if hasattr(last_cc, 'as_reader') else last_cc.as_builder()  # card starts from a builder
  cc.enabled = cc.latActive = cc.longActive = False
  cc.actuators = car.CarControl.Actuators.new_message()
  cc.actuators.steeringAngleDeg = steering_angle_deg  # angle cars hold the measured angle
  cc.cruiseControl.cancel = cc.cruiseControl.resume = cc.cruiseControl.override = False
  cc.hudControl.visualAlert = VisualAlert.none
  cc.hudControl.audibleAlert = AudibleAlert.none
  return cc.as_reader()


class ControlsSwapBridge:
  def __init__(self, max_gap_s: float = MAX_GAP_S):
    self.max_gap_s = max_gap_s
    self.controls_joystick: bool | None = None  # mode of the last live controls process; None until one is seen
    self.lost_at: float | None = None           # when carControl stopped being alive
    self.lost_inactive = False                  # the last real carControl before the gap was fully inactive
    self.swapping = False                       # a swap was seen during this gap; holds until carControl returns

  def update(self, now: float, cc_alive: bool, controls_alive: bool, controls_joystick: bool,
             joystick_wanted: bool, last_cc) -> bool:
    """Call every card frame. True: send inactive_control(last_cc, ...) this frame instead of nothing."""
    if controls_alive:
      self.controls_joystick = controls_joystick
    if cc_alive:
      self.lost_at = None
      self.swapping = False
      return False
    if self.lost_at is None:
      self.lost_at = now
      self.lost_inactive = is_inactive(last_cc)
      self.swapping = False
    # card reads the switch 10 times a second, so the swap may show only after the gap began; once seen it holds,
    # also if the switch is flipped back before the new process came up (manager then swaps again)
    if self.controls_joystick is not None and joystick_wanted != self.controls_joystick:
      self.swapping = True
    return self.lost_inactive and self.swapping and now - self.lost_at <= self.max_gap_s
