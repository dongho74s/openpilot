"""Always Lateral on/off notice (user request 2026-12-07): selfdrived raises alwaysLateralOn/Off for one frame when it
changes, and the alert's duration keeps it on the C4 and the Navdy banner for 3 s (events.py)."""
from openpilot.cereal import log

EventName = log.OnroadEvent.EventName


def always_lateral_change(previous: bool | None, CS) -> tuple[int | None, bool]:
  """Always Lateral as controlsd applies it: card's value for this drive (carState.alwaysLateral) together with the
  steering allowance (carState.latEnabled), both of which lateral_control_allowed needs while nothing is engaged.
  Returns (event or None, value): alwaysLateralOn/Off when it changed since `previous`; None for the first value."""
  on = bool(CS.alwaysLateral and CS.latEnabled)
  if previous is None or on == previous:
    return None, on
  return (EventName.alwaysLateralOn if on else EventName.alwaysLateralOff), on
