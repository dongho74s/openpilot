"""Traverse with a comma pedal (gas interceptor) on its SDGM openpilot-long setup: a light accelerator tap out of the
ECM's ACC standstill, so a start after a stop needs no foot (user request 2026-12-13, "자동재출발때 쓸거야").

rlogs 000002ea/000002eb (2026-12-12, seven engaged stops): after the stop the ECM's AcceleratorPedal2 CruiseState stayed
4 (STANDSTILL) and the ECM ignored 0x2CB. LongControl went starting and sent gas 1346 with the friction brake off, yet the
wheels stayed still until the driver pressed the accelerator, 0.5-1.2 s later; the ECM was ACTIVE 0.1 s after that. A
synthesized RES does not reach the ECM through the SDGM (auto_resume.py), so the pedal presses the accelerator instead.

TraversePedalTap (Params, read every 0.5 s) is the press in 1/255 of the pedal command, as CarControllerParams'
SNG_INTERCEPTOR_GAS (18, the Bolt's tap out of the same ECM state); 0 turns the tap off.
"""
from opendbc.car import structs
from opendbc.car.gm.values import AccState, CAR

LongCtrlState = structs.CarControl.Actuators.LongControlState

TAP_DEFAULT = 18
TAP_MAX = 60
TAP_MAX_COMMANDS = 25  # 25 Hz commands: at most 1 s of pressing per start, then the ECM is left in its standstill
TAP_MAX_SPEED = 0.5  # m/s either way: a car that rolls is no longer waiting for the tap


def supports_traverse_pedal(CP) -> bool:
  return bool(CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and CP.openpilotLongitudinalControl and
              CP.enableGasInterceptorDEPRECATED)


def tap_strength(value) -> int:
  """The stored TraversePedalTap, clipped to 0..TAP_MAX; unreadable values give the default."""
  try:
    return min(max(int(value), 0), TAP_MAX)
  except (TypeError, ValueError, OverflowError):
    return TAP_DEFAULT


class TraversePedalTap:
  def __init__(self):
    self.strength = TAP_DEFAULT
    self.commands = 0  # tap commands sent in this start

  def update(self, CC, CS, stopping: bool, manual_hold: bool, start_guard: bool) -> float:
    """The pedal command (0..1) for this 25 Hz longitudinal command: the tap, or 0.

    Only while LongControl is starting from the ECM's standstill with the wheels still, and never with the driver's gas
    or brake, the driver's hold, soft hold or the planner's start guard (a red light) holding the car."""
    if not (CC.longActive and CC.actuators.longControlState == LongCtrlState.starting):
      self.commands = 0
      return 0.
    if (self.strength <= 0 or self.commands >= TAP_MAX_COMMANDS or stopping or manual_hold or start_guard or
        CS.pcm_acc_status != AccState.STANDSTILL or CS.out.gasPressed or CS.out.brakePressed or
        not abs(CS.out.vEgo) < TAP_MAX_SPEED):
      return 0.
    self.commands += 1
    return self.strength / 255.
