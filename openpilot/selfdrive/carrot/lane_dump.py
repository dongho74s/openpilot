"""Pure interval decision for the carrotNavi laneCurrent dump.

Kept import-free (no msgq/cereal) so it can be unit-tested without the
message bus. carrot_serv.py calls it from _update_carrot_navi.
"""

LANE_DUMP_MIN_INTERVAL_S = 1.0  # change-triggered, at most once a second
LANE_DUMP_HEARTBEAT_S = 30.0  # heartbeat even when the values never change


def lane_dump_due(lane_now, last, last_t, now_t):
  """Whether the laneCurrent dump should fire now.

  lane_now/last are (count, currentLane) tuples; last_t is the monotonic
  time of the last dump, now_t is the current monotonic time.
  """
  return (now_t - last_t >= LANE_DUMP_HEARTBEAT_S or
          (lane_now != last and now_t - last_t >= LANE_DUMP_MIN_INTERVAL_S))
