"""Low-speed braking on the Bolt's camera longitudinal (values.is_bolt_camera_long: the Bolt ACC with pedal in mode 1 and
the Bolt EUV without a pedal), BoltLowSpeedBrake (user request 2026-12-04, "fix both").

Why: crawling in a queue the Bolt's friction brake bites late. Below about 10 km/h the EV regen of 0x2CB slows the car
hardly at all, so the friction brake (0x315) is the only brake, and after it is asked for it takes 0.5-0.8 s before the
wheels slow (rlogs of the Bolt ACC with pedal 2efbab78: 00000065--2eb3873d9b--91 at 7.9 s and 40.6 s, --92 at 16.1 s,
00000054--3178139cec--92 at 21.1 s and 47.9 s; at 12 km/h about 0.4 s). The planner allows LongActuatorDelay (0.2 s).
On 91 at 40.6 s (18:58:31) a lead slowing from 6 to 1.5 km/h 4.5 m ahead got a request rising to -0.77, the wheels
answered 0.7 s late, pid piled the command up to -1.1, and the car then stopped at -0.9 to -1.0 m/s^2 from 5 km/h, 1.7 m
behind the lead (the driver's "the brake went on strangely at low speed").

Two parts, both only on that car and only at low speed:
- EARLY (planner): the aTarget published for LongControl may take the plan's own acceleration EARLY_BRAKE_V seconds
  further ahead than the action time, when that is a deceleration stronger than the aTarget, and only while the aTarget
  itself is not accelerating. The plan's acceleration at that time is used, not get_accel_from_plan's average over it: a
  plan that reaches its stop within the window makes that average stronger than the plan ever brakes (its formula
  assumes the speed keeps falling at a linear rate past the stop), while the plan's own acceleration there is about 0.
  So a stop's end is not braked harder, and a start or a pull-away is never turned into braking.
- PREFILL (CarController): while pid asks for any deceleration past PREFILL_REQUEST_BP[-1], the friction brake gets at
  least a small share of it (up to PREFILL_MAX_BRAKE counts, as BRAKE_LOOKUP would give for about -0.2 m/s^2), even where
  the gas/brake hysteresis coasts on its gas side or fades its brake side in. That is about what the request asks for
  anyway, since regen does next to nothing there, and the brake that follows rises from it instead of from 0. Never with
  gas above ZERO_GAS. Whether a light brake shortens the bite on this car has not been checked in a car.
"""
import math

import numpy as np

BOLT_LOW_SPEED_BRAKE_PARAM = "BoltLowSpeedBrake"
BOLT_LOW_SPEED_BRAKE_OFF = 0
BOLT_LOW_SPEED_BRAKE_EARLY = 1  # EARLY only
BOLT_LOW_SPEED_BRAKE_PREFILL = 2  # EARLY and PREFILL
BOLT_LOW_SPEED_BRAKE_DEFAULT = BOLT_LOW_SPEED_BRAKE_PREFILL

# m/s -> s added to the planner's action time for the braking side. The measured late bite was 0.5-0.8 s at 4-7 km/h
# and about 0.4 s at 12 km/h against the 0.2 s of LongActuatorDelay.
EARLY_BRAKE_BP = [8. / 3.6, 15. / 3.6, 25. / 3.6]
EARLY_BRAKE_V = [0.6, 0.3, 0.0]
EARLY_BRAKE_MIN_SPEED = 2. / 3.6  # m/s: below this LongControl's stopping owns the stop

PREFILL_SPEED_BP = [10. / 3.6, 15. / 3.6]  # m/s: full share up to 10 km/h, none from 15 km/h
PREFILL_REQUEST_BP = [-0.25, -0.05]  # m/s^2: brake request (pitch-compensated brake input) for the full share .. none
PREFILL_MAX_BRAKE = 20  # 0x315 counts (BRAKE_LOOKUP gives about 100 per m/s^2)


def low_speed_brake_mode(value) -> int:
  """BoltLowSpeedBrake as read (None when unreadable) -> 0, 1 or 2; unreadable keeps the default."""
  if value is None:
    return BOLT_LOW_SPEED_BRAKE_DEFAULT
  try:
    return int(np.clip(int(float(value)), BOLT_LOW_SPEED_BRAKE_OFF, BOLT_LOW_SPEED_BRAKE_PREFILL))
  except (TypeError, ValueError, OverflowError):
    return BOLT_LOW_SPEED_BRAKE_DEFAULT


def read_low_speed_brake_mode(params) -> int:
  """BoltLowSpeedBrake through Params.get (cast in Python, None when unreadable; get_int's C++ parse could end the
  process on a bad value), never raising."""
  try:
    value = params.get(BOLT_LOW_SPEED_BRAKE_PARAM)
  except Exception:
    value = None
  return low_speed_brake_mode(None if isinstance(value, bool) else value)


def early_brake_extra_time(v_ego: float) -> float:
  if not math.isfinite(v_ego) or v_ego < EARLY_BRAKE_MIN_SPEED:
    return 0.
  return float(np.interp(v_ego, EARLY_BRAKE_BP, EARLY_BRAKE_V))


def early_brake_target(a_target: float, plan_accels, t_idxs, action_t: float, v_ego: float) -> float:
  """a_target, or the plan's acceleration early_brake_extra_time(v_ego) beyond action_t when that brakes harder. Never
  when a_target accelerates or is not finite."""
  extra = early_brake_extra_time(v_ego)
  if extra <= 0. or not math.isfinite(a_target) or a_target > 0. or len(plan_accels) != len(t_idxs):
    return a_target
  a_ahead = float(np.interp(action_t + extra, t_idxs, plan_accels))
  if not math.isfinite(a_ahead) or a_ahead >= a_target:
    return a_target
  return a_ahead


def brake_prefill(v_ego: float, brake_request: float) -> int:
  """Friction brake counts to keep at least, for a pid brake request at v_ego (0 above PREFILL_SPEED_BP[-1], at or
  above PREFILL_REQUEST_BP[-1], and for values that are not finite)."""
  if not (math.isfinite(v_ego) and math.isfinite(brake_request)) or v_ego <= 0.:
    return 0
  share = float(np.interp(v_ego, PREFILL_SPEED_BP, [1., 0.])) * \
          float(np.interp(brake_request, PREFILL_REQUEST_BP, [1., 0.]))
  return int(round(PREFILL_MAX_BRAKE * share))
