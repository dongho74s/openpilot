"""Eligibility shared by the mirror prompt, the lane-change gate and the lamp controller."""
import json
import math

OBD_STATUS = "/dev/shm/obd-control.json"
ROAD_MAX_NS = 2_500_000_000


def current_highway(nav, now_ns):
  # This is the original observation, never the time of the last IPC heartbeat.
  stamp = getattr(nav, "currentHighwayMonoTime", 0)
  return (nav.externalNavigationSource in ("network", "navdy") and nav.externalNavigationActive and
          nav.roadLimitSpeedValid and 80 <= nav.nRoadLimitSpeed <= 120 and
          type(stamp) is int and stamp > 0 and 0 <= now_ns - stamp < ROAD_MAX_NS)


def pass_link_status(now_ns, path=OBD_STATUS):
  """Read the atomic OBD heartbeat. A saved address or an enabled setting is insufficient."""
  try:
    with open(path, encoding="utf-8") as f:
      status = json.loads(f.read(4096))
    if not isinstance(status, dict) or status.get("connected") is not True or status.get("pass_ready") is not True:
      return None
    stamp = status.get("mono")
    if (status.get("error") != "" or type(stamp) not in (int, float) or not math.isfinite(stamp) or
        stamp <= 0 or not 0 <= now_ns - round(stamp * 1e9) <= 550_000_000):
      return None
    return status
  except (OSError, ValueError, TypeError, OverflowError, RecursionError):
    return None
