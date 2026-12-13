"""Lane change toward a car coming up fast from behind: alert only, no steering or braking change.

The blind-spot zone lights 20-40 m behind us for a car closing at 15 km/h or more (Traverse logs: it reaches our
front bumper 4-6 s later), but only right beside us for a slower one, so the zone alone cannot tell "a car is
beside you" from "a car is about to arrive". carState.blindspotApproach (card, GM 0x142) carries that zone's
approach speed; laneChangeFastCar is raised while exactly one blinker is on toward a lit zone whose car came up at
LaneChangeFastCarWarn km/h or faster and is still approaching or beside us, engaged or not.
"""

FAST_CAR_MIN_SPEED_MS = 30. / 3.6  # openpilot's lane-change floor is about 30 km/h; below it turns, not lane changes
FAST_CAR_DEFAULT_KPH = 15

# car.CarState.BlindspotApproach.State (selfdrive/car/blindspot_approach.py)
BESIDE, APPROACHING = 1, 2


def signaled_fast_car(CS) -> tuple[str, float] | None:
  """("left"|"right", km/h) of the car in the lit zone the single blinker points to, if it came up from behind."""
  approach = getattr(CS, "blindspotApproach", None)
  if approach is None or not approach.valid or bool(CS.leftBlinker) == bool(CS.rightBlinker):
    return None
  name, side = ("left", approach.left) if CS.leftBlinker else ("right", approach.right)
  if not side.lit or not (side.state == APPROACHING or side.state == BESIDE) or side.lastApproachKph <= 0.:
    return None
  return name, float(side.lastApproachKph)


def fast_car_side(CS, threshold_kph: float) -> tuple[str, float] | None:
  """signaled_fast_car() at threshold_kph or faster while we drive at FAST_CAR_MIN_SPEED_MS or more; off at 0."""
  if threshold_kph <= 0 or CS.vEgo < FAST_CAR_MIN_SPEED_MS:
    return None
  found = signaled_fast_car(CS)
  return found if found is not None and found[1] >= threshold_kph else None


def blind_spot_alerts(bsm_abort: bool, fast_car: bool) -> tuple[str, ...]:
  """The blind-spot alert event names to raise: a lane change turned back for the blind-spot signal (LaneChangeBsmAbort,
  modelV2.meta.laneChangeBsmAbort) replaces the fast-car alert while it is up. Both are MID and an equal priority lets
  whichever started later hide the other, while the turn-back is the one that says what the car is doing."""
  if bsm_abort:
    return ("laneChangeBsmAbort",)
  return ("laneChangeFastCar",) if fast_car else ()
