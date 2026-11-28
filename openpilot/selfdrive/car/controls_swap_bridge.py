"""Keep the car's control frames flowing while manager swaps controlsd and joystickd for the RC 2 switch.

card sends CAN only while carControl is alive. When the RC 2 switch (Carrot web Rc2RemoteControl) changes during a
drive, manager stops one controls process and spawns the other (process_config._SwitchWhenDisengaged). The new process
needs seconds before its first carControl (on a parked comma 4 about 2 s for joystickd and 4.5 s for controlsd just to
import). Without our frames a GM ECM and steering module fault cruise and LKAS within about half a second, and the fault
holds until the car is restarted (route 0000027a on 2026-11-29: accFaulted 0.54 s after the last sendcan).

manager sets Rc2ControlsSwap before it stops the old process and clears it once the new one answers. While it is set,
card actuates nothing (its guard in controls_update), and when carControl goes missing the bridge stands in with the
last applied carControl made inactive, for at most MAX_GAP_S. Without the flag nothing changes: a controls process
that stops on its own, or while manager is still waiting to swap, leaves card quiet as before.
"""
from openpilot.cereal import car

MAX_GAP_S = 20.0  # spawned controlsd imports in about 4.5 s on a parked comma 4; leave room for a busy onroad CPU

VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert


def actuates(cc) -> bool:
  return cc.latActive or cc.longActive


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
    self.lost_at: float | None = None  # when carControl went missing with a swap flagged
    self.lost_quiet = False            # the last carControl card applied before that actuated nothing

  def update(self, now: float, cc_alive: bool, swapping: bool, last_cc) -> bool:
    """Call every card frame. True: send inactive_control(last_cc, ...) this frame instead of nothing."""
    if cc_alive or not swapping:
      self.lost_at = None
      return False
    if self.lost_at is None:
      self.lost_at = now
      self.lost_quiet = not actuates(last_cc)
    return self.lost_quiet and now - self.lost_at <= self.max_gap_s
