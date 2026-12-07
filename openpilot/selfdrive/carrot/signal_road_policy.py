"""Suspend signal-specific control only on a fresh, explicit vNavi road class."""
import time

NAVI_TIMEOUT = 2.0
ROAD_TIMEOUT = 10.0  # v2 JSON stream's advertised stale_timeout_ms

# TMap roadCategory (laneCurrent.roadCategory, 0..12): 0 = expressway
# (고속도로), 1 = urban expressway (도시고속도로), 2 = national road
# (국도). Log-verified 2026-11-28 route 11d: the Seohaean Expressway
# (서해안고속도로) reported 0, and Guam-ro in Gunsan — part of national
# routes 21/27 (국도 제21호선/제27호선) — reported 2. The 0/1 motorway
# reading is also the one signal_detection_suspended already relies on.
NATIONAL_ROAD_CATEGORY = 2


def on_national_road(sm, now=None):
  """True only on a fresh, explicit vNavi national-road (국도) class.

  Same fail-open shape as signal_detection_suspended: any missing,
  invalid, stale or off-route input reads as "not a national road", so
  the auto overtake keeps its current behaviour when the nav is off or
  the road class is unknown.
  """
  now = time.monotonic() if now is None else now
  try:
    if not (sm.seen['carrotNavi'] and sm.valid['carrotNavi'] and sm.alive['carrotNavi']):
      return False
    if not 0 <= now - sm.recv_time['carrotNavi'] <= NAVI_TIMEOUT:
      return False
    navi = sm['carrotNavi']
    lane = navi.laneCurrent
    if navi.schemaVersion != 1 or not navi.connected or not navi.sessionId:
      return False
    if navi.navigationStatus.meta.present and navi.navigationStatus.offRoute:
      return False
    # roadCategory defaults to zero in old messages and when the source omits it.
    # Neither case is evidence of a national road.
    return bool(lane.meta.present and lane.roadCategoryValid and lane.roadCategory == NATIONAL_ROAD_CATEGORY
                and lane.meta.receivedMonoTimeNanos > 0
                and 0 <= now - lane.meta.receivedMonoTimeNanos / 1e9 <= ROAD_TIMEOUT)
  except (AttributeError, KeyError, TypeError):
    return False


def signal_detection_suspended(sm, now=None):
  now = time.monotonic() if now is None else now
  try:
    if not (sm.seen['carrotNavi'] and sm.valid['carrotNavi'] and sm.alive['carrotNavi']):
      return False
    if not 0 <= now - sm.recv_time['carrotNavi'] <= NAVI_TIMEOUT:
      return False
    navi = sm['carrotNavi']
    lane = navi.laneCurrent
    if navi.schemaVersion != 1 or not navi.connected or not navi.sessionId:
      return False
    if navi.navigationStatus.meta.present and navi.navigationStatus.offRoute:
      return False
    # roadCategory defaults to zero in old messages and when the source omits it.
    # Neither case is evidence of a motorway.
    return bool(lane.meta.present and lane.roadCategoryValid and lane.roadCategory in (0, 1)
                and lane.meta.receivedMonoTimeNanos > 0
                and 0 <= now - lane.meta.receivedMonoTimeNanos / 1e9 <= ROAD_TIMEOUT)
  except (AttributeError, KeyError, TypeError):
    return False
