"""Traverse with a comma pedal (gas interceptor) on its SDGM openpilot-long setup: a light accelerator tap out of the
ECM's ACC standstill, so a start after an engaged stop needs no foot (user request 2026-12-13, "자동재출발때 쓸거야").

rlogs 000002ea/000002eb (2026-12-12, seven engaged stops): after the stop the ECM's AcceleratorPedal2 CruiseState stayed
4 (STANDSTILL) and the ECM ignored 0x2CB. LongControl went starting and sent gas 1346 with the friction brake off, yet the
wheels stayed still until the driver pressed the accelerator, 0.5-1.2 s later; the ECM was ACTIVE 0.1 s after that. A
synthesized RES does not reach the ECM through the SDGM (auto_resume.py), so the pedal presses the accelerator instead.

TraversePedalTap (Params, read every 0.5 s) is the press in 1/255 of the pedal command, as CarControllerParams'
SNG_INTERCEPTOR_GAS (18, the Bolt's tap out of the same ECM state); 0 turns the tap off.

One tap budget per stop made while engaged, at most TAP_MAX_COMMANDS commands and TAP_MAX_NANOS from the first press
(Codex review 2026-12-13 R1, R2): engaging at a standstill gets none, a start that goes back to stopping and starting
again at the same stop does not get a new one, and once the ECM has left its standstill after a tap that stop is done,
rolling or not. The stop is followed on every controller frame (observe), the press only on the 25 Hz commands (update).
Only with the wheels still and a full, fault-free pedal sensor frame from the last PEDAL_MAX_AGE_NS of command time.
"""
from opendbc.car import structs
from opendbc.car.gm.values import AccState, CAR

LongCtrlState = structs.CarControl.Actuators.LongControlState

TAP_DEFAULT = 18
TAP_MAX = 60
TAP_MAX_COMMANDS = 25  # 25 Hz commands: at most 1 s of pressing per stop, then the ECM is left in its standstill
TAP_MAX_NANOS = 1_000_000_000  # and never past 1 s from the first press, should the commands come slower
MOVED_SPEED = 0.5  # m/s: engaged driving faster than this ends a stop; the next engaged stop gets its own tap
PEDAL_MAX_AGE_NS = 250_000_000  # a GAS_SENSOR frame older than this: the pedal is not trusted for a tap
PEDAL_STATE_NO_FAULT = 0  # GAS_SENSOR STATE
PEDAL_SENSOR_LEN = 6  # GAS_SENSOR: a shorter frame has no STATE (it would read as 0)


def supports_traverse_pedal(CP) -> bool:
  return bool(CP.carFingerprint == CAR.CHEVROLET_TRAVERSE and CP.openpilotLongitudinalControl and
              CP.enableGasInterceptorDEPRECATED)


def tap_strength(value, current: int) -> int:
  """The stored TraversePedalTap clipped to 0..TAP_MAX; an unreadable value keeps `current` (a tap turned off stays off)."""
  try:
    return min(max(int(value), 0), TAP_MAX)
  except (TypeError, ValueError, OverflowError):
    return current


def pedal_healthy(state, sensor_ts_nanos: int, now_nanos: int) -> bool:
  """GAS_SENSOR's last frame reports no fault (carstate gives -1 for a short frame) and is fresh at now_nanos, the
  command time, so a host that stopped receiving CAN does not keep the last frame young."""
  return state == PEDAL_STATE_NO_FAULT and sensor_ts_nanos > 0 and 0 <= now_nanos - sensor_ts_nanos <= PEDAL_MAX_AGE_NS


class TraversePedalTap:
  def __init__(self):
    self.strength = 0  # off until the setting has been read (the controller reads it on its first frame)
    self.commands = 0  # tap commands sent in this stop
    self.first_press_nanos = 0
    self.moved_engaged = False  # engaged and driving since the last stop
    self.stop_ready = False  # this stop was made engaged and has not finished its tap

  def observe(self, CC, CS) -> None:
    """Every controller frame: follows the stop, so a single frame of disengagement or of the ECM leaving its
    standstill between two commands is not missed."""
    if not CC.longActive:
      self.moved_engaged = self.stop_ready = False
      self.commands = 0
      return
    if self.commands > 0 and CS.pcm_acc_status != AccState.STANDSTILL:
      self.stop_ready = False  # the ECM left its standstill after the tap, rolling or not: this stop is done
    if CS.out.vEgo > MOVED_SPEED and not CS.out.standstill:
      self.moved_engaged = True
      self.stop_ready = False
    elif CS.out.standstill and self.moved_engaged:  # an engaged stop: one tap budget
      self.moved_engaged = False
      self.stop_ready = True
      self.commands = 0

  def update(self, CC, CS, stopping: bool, manual_hold: bool, start_guard: bool, pedal_ok: bool,
             now_nanos: int) -> float:
    """The pedal command (0..1) for this 25 Hz longitudinal command: the tap, or 0. observe() has seen this frame.

    Only while LongControl is starting from the ECM's standstill after an engaged stop, with the wheels still and the
    pedal healthy, and never with the driver's gas or brake, the driver's hold, soft hold or the planner's start guard
    (a red light) holding the car."""
    starting = CC.longActive and CC.actuators.longControlState == LongCtrlState.starting
    if (not self.stop_ready or not starting or self.strength <= 0 or self.commands >= TAP_MAX_COMMANDS or
        (self.commands > 0 and now_nanos - self.first_press_nanos >= TAP_MAX_NANOS) or stopping or manual_hold or
        start_guard or not pedal_ok or not CS.out.standstill or CS.pcm_acc_status != AccState.STANDSTILL or
        CS.out.gasPressed or CS.out.brakePressed):
      return 0.
    if self.commands == 0:
      self.first_press_nanos = now_nanos
    self.commands += 1
    return self.strength / 255.
