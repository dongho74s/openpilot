"""Low-speed lane alert (user request 2026-12-16): below the car's minimum steering speed openpilot does not steer, so a
car left to itself drifts out of its lane. selfdrived raises lowSpeedLaneDeparture (a "take the wheel" warning with
sound) while all of these hold:

- openpilot would steer (engaged or Always Lateral, steering allowed) but does not because the car is slow: carControl
  latActive off, or on for less than LAT_RAMP_S (the Traverse EPS torque builds over about 0.5 s after it turns on,
  measured 2026-12-16 over 50 starts, so steering is not really there until about 12 km/h on the cluster when pulling
  away), at a speed from MIN_SPEED up to the car's minimum steering speed plus SPEED_MARGIN;
- in drive and moving, no turn signal for BLINKER_HOLD_S, no lane change under way;
- the driver is not holding the wheel: no steeringPressed for HANDS_OFF_S;
- a lane line the model sees (probability > LINE_PROB) is within NEAR_M of the car's centre on its side (the camera
  offset of the stock LDW, controls/lib/ldw.py), for NEAR_S. The stock LDW's 1.08 m never fired at low speed over 40
  Traverse drives (12/11-12/16; the closest came 3 cm short); 1.15 m (the body of the 2.0 m wide Traverse about 15 cm
  from the line's centre, 8 cm from its inner edge) fired 4 times there, at 6-11 km/h, each 0.8-1.6 s.

It stays on while that holds, and at least MIN_ON_S unless the driver steers or openpilot steers again (or would no
longer steer at all); after that it ends once the line moves away, the speed leaves the band and so on.
A new one needs the line to have moved REARM_M further away (or gone) and COOLDOWN_S since the last one ended, so a car
that keeps close to a line (a narrow street) is warned once, not over and over. Alert only: nothing here steers or
brakes.
"""
from openpilot.selfdrive.controls.lib.ldw import CAMERA_OFFSET
from openpilot.selfdrive.controls.lib.latcontrol import MIN_LATERAL_CONTROL_SPEED

LAT_RAMP_S = 1.0
MIN_SPEED = 3 / 3.6         # m/s: slower than a walk, a line this close is a parking manoeuvre
SPEED_MARGIN = 1.0          # m/s (3.6 km/h) above the minimum steering speed, for the torque ramp above
BLINKER_HOLD_S = 5.0
HANDS_OFF_S = 1.0
LINE_PROB = 0.5
NEAR_M = 1.15
NEAR_S = 0.3
REARM_M = 0.2
COOLDOWN_S = 5.0
MIN_ON_S = 1.5


def line_gaps(lane_lines, lane_line_probs) -> tuple[float | None, float | None]:
  """(left, right) distance past the near threshold for the two lines next to the car, in metres; > 0 is outside the
  threshold (farther), <= 0 is near. None for a line the model does not see."""
  if len(lane_lines) < 3 or len(lane_line_probs) < 3:
    return None, None
  left = right = None
  if lane_line_probs[1] > LINE_PROB and len(lane_lines[1].y):
    left = -float(lane_lines[1].y[0]) - (NEAR_M + CAMERA_OFFSET)
  if lane_line_probs[2] > LINE_PROB and len(lane_lines[2].y):
    right = float(lane_lines[2].y[0]) - (NEAR_M - CAMERA_OFFSET)
  return left, right


class LowSpeedLaneAlert:
  def __init__(self):
    self.on = False
    self.on_at = float('-inf')
    self.armed = True
    self.near_since: float | None = None
    self.ended_at = float('-inf')
    self.lat_on_at: float | None = None
    self.blinker_at = float('-inf')
    self.pressed_at = float('-inf')

  def update(self, now: float, *, lat_expected: bool, lat_active: bool, v_ego: float, min_steer_speed: float,
             standstill: bool, drive: bool, blinker: bool, lane_change: bool, steering_pressed: bool,
             model_ok: bool, gaps: tuple[float | None, float | None]) -> bool:
    """One selfdrived frame; True while the alert should be raised."""
    if lat_active:
      self.lat_on_at = now if self.lat_on_at is None else self.lat_on_at
    else:
      self.lat_on_at = None
    if blinker:
      self.blinker_at = now
    if steering_pressed:
      self.pressed_at = now

    known = [g for g in gaps if g is not None] if model_ok else []
    if not known or min(known) > REARM_M:
      self.armed = True        # the line moved well away (or is not seen): the next approach may warn again

    steering_off = not lat_active or (self.lat_on_at is not None and now - self.lat_on_at < LAT_RAMP_S)
    limit = max(min_steer_speed, MIN_LATERAL_CONTROL_SPEED) + SPEED_MARGIN
    slow = MIN_SPEED < v_ego < limit and not standstill
    hands_off = now - self.pressed_at >= HANDS_OFF_S
    quiet = now - self.blinker_at >= BLINKER_HOLD_S and not lane_change
    near = bool(known) and min(known) <= 0.0
    holds = lat_expected and steering_off and slow and drive and hands_off and quiet and near

    if self.on:
      if holds or (now - self.on_at < MIN_ON_S and lat_expected and steering_off and not steering_pressed):
        return True
      self.on = False
      self.ended_at = now
      self.near_since = None
      return False

    if not holds:
      self.near_since = None
      return False
    self.near_since = now if self.near_since is None else self.near_since
    if self.armed and now - self.near_since >= NEAR_S and now - self.ended_at >= COOLDOWN_S:
      self.on, self.on_at, self.armed = True, now, False
      return True
    return False
