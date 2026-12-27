"""ATC auto lane-change start trigger (1번: 시간 기준 시작).

The start trigger is remaining time, not fixed distance: one lane change
takes ~5-8 s (wait + execution), so ATC becomes active when
xDistToTurn / max(v_ego, 5 m/s) <= 25 s. A fixed distance means very
different times per speed (350 m is ~12 s at 100 km/h but ~42 s at
30 km/h). The nav data has no lane count, so time alone decides.

CarrotServ cannot be imported on this VM without stubbing the compiled
extensions (msgq.ipc_pyx, params_pyx) and zmq (pre-existing: the stock
test_carrot_navi_serv.py fails the same way). Stub them here, following
test_desire_helper_overtake.py; the start-trigger logic touches none of
them.
"""
import importlib
import sys
from types import ModuleType, SimpleNamespace

try:
  importlib.import_module("msgq.ipc_pyx")
except ModuleNotFoundError:
  _ipc_pyx = ModuleType("msgq.ipc_pyx")
  for _name in ("Context", "Poller", "SubSocket", "PubSocket", "SocketEventHandle"):
    setattr(_ipc_pyx, _name, type(_name, (), {}))
  for _name in ("toggle_fake_events", "set_fake_prefix", "get_fake_prefix",
                "delete_fake_prefix", "wait_for_one_event"):
    setattr(_ipc_pyx, _name, lambda *a, **k: None)
  for _name in ("MultiplePublishersError", "IpcError"):
    setattr(_ipc_pyx, _name, type(_name, (Exception,), {}))
  sys.modules["msgq.ipc_pyx"] = _ipc_pyx

if "openpilot.common.params_pyx" not in sys.modules:
  try:
    importlib.import_module("openpilot.common.params_pyx")
  except ModuleNotFoundError:
    _params_pyx = ModuleType("openpilot.common.params_pyx")

    class _Stub:
      pass

    _params_pyx.Params = _Stub
    _params_pyx.ParamKeyFlag = _Stub
    _params_pyx.ParamKeyType = _Stub
    _params_pyx.UnknownKeyName = Exception
    sys.modules["openpilot.common.params_pyx"] = _params_pyx

try:
  importlib.import_module("zmq")
except ModuleNotFoundError:
  _zmq = ModuleType("zmq")

  class _ZmqSocket:
    def setsockopt(self, *a, **k):
      pass

    def send(self, *a, **k):
      pass

    def connect(self, *a, **k):
      pass

  class _ZmqContext:
    def socket(self, *a, **k):
      return _ZmqSocket()

  _zmq.Context = _ZmqContext
  _zmq.PUSH = 8
  _zmq.LINGER = 17
  _zmq.NOBLOCK = 1
  _zmq.error = SimpleNamespace(Again=type("Again", (Exception,), {}))
  sys.modules["zmq"] = _zmq

from openpilot.selfdrive.carrot.carrot_serv import CarrotServ
from openpilot.selfdrive.controls.lib.desire_lib.constants import (
  ATC_MIN_SPEED_MPS, ATC_TOLLGATE_WINDOW_M, ATC_TRIGGER_TIME_S,
)

from openpilot.selfdrive.controls.lib.desire_lib.merge_assist import TollgatePassed

# x_turn_info values (carrot_serv.py): 1 turn left, 2 turn right,
# 3 fork left, 4 fork right, 5 rotary, 6 toll gate, 7/8 arrive/uturn.
FORK_LEFT = 3
TURN_LEFT = 1
ARRIVE = 7


def _serv(n_road_limit_speed=100, road_width=10):
  serv = CarrotServ.__new__(CarrotServ)
  serv.autoTurnControlSpeedTurn = 20
  serv.autoTurnControlTurnEnd = 5
  serv.nRoadLimitSpeed = n_road_limit_speed
  serv.nTBTNextRoadWidth = road_width
  serv.autoNaviSpeedDecelRate = 0.7
  serv.autoTurnMapChange = 0
  serv.atc_activate_count = 0
  serv.atc_paused = False
  return serv


def _call(serv, v_ego_kph, x_turn_info, x_dist_to_turn, check_steer=False, sm=None):
  return serv.update_auto_turn(v_ego_kph, sm, x_turn_info, x_dist_to_turn, check_steer)


def _type(serv, v_ego_kph, x_turn_info, x_dist_to_turn):
  return _call(serv, v_ego_kph, x_turn_info, x_dist_to_turn)[1]


def test_trigger_constants():
  assert ATC_TRIGGER_TIME_S == 25.0
  assert ATC_MIN_SPEED_MPS == 5.0


def test_fork_active_within_25s_at_100kph():
  # 100 km/h = 27.8 m/s, so the 25 s start distance is ~694 m.
  serv = _serv()
  assert _type(serv, 100, FORK_LEFT, 750) == "fork left prepare"
  assert _type(serv, 100, FORK_LEFT, 690) == "fork left"
  # Boundary: 694 m is 24.98 s (active), 695 m is 25.02 s (prepare).
  assert _type(serv, 100, FORK_LEFT, 694) == "fork left"
  assert _type(serv, 100, FORK_LEFT, 695) == "fork left prepare"


def test_fork_active_within_25s_at_30kph():
  # 30 km/h = 8.3 m/s, so the 25 s start distance is ~208 m. The old
  # fixed distance for road limit 100 was 350 m, so 250 m used to be
  # active already; now it is still prepare until ~208 m.
  serv = _serv(n_road_limit_speed=100)
  assert _type(serv, 30, FORK_LEFT, 250) == "fork left prepare"
  assert _type(serv, 30, FORK_LEFT, 200) == "fork left"
  # Boundary: 208 m is 24.96 s (active), 209 m is 25.08 s (prepare).
  assert _type(serv, 30, FORK_LEFT, 208) == "fork left"
  assert _type(serv, 30, FORK_LEFT, 209) == "fork left prepare"


def test_min_speed_floor():
  # At (near) standstill the speed floor of 5 m/s applies, so the start
  # distance is 125 m however slow the car is.
  serv = _serv()
  assert _type(serv, 0, FORK_LEFT, 130) == "fork left prepare"
  assert _type(serv, 0, FORK_LEFT, 120) == "fork left"
  assert _type(serv, 5, FORK_LEFT, 130) == "fork left prepare"
  assert _type(serv, 5, FORK_LEFT, 120) == "fork left"


def test_turn_boundary_still_distance_based():
  # The turn itself still starts at the road-width boundary (60 m for a
  # 10 m wide road), not at the 25 s time boundary (~694 m at 100 km/h).
  serv = _serv(road_width=10)
  assert _type(serv, 100, TURN_LEFT, 750) == "turn left prepare"
  assert _type(serv, 100, TURN_LEFT, 100) == "atc left"
  assert _type(serv, 100, TURN_LEFT, 50) == "turn left"


def test_arrive_decel_uses_atc_dist_not_start():
  # Types 7/8 (arrive/uturn) decelerate from atc_dist (5 m) at stop speed
  # (1 km/h); the start change must not touch that. The prepare/active
  # flip only changes the type suffix.
  serv = _serv()
  desired, atc_type, atc_speed, atc_dist = _call(serv, 100, ARRIVE, 750)
  assert atc_type == "straight prepare"
  assert (atc_speed, atc_dist) == (1, 5)
  assert desired == serv.calculate_current_speed(750 - 5, 1, 2.0, 0.7)
  desired, atc_type, atc_speed, atc_dist = _call(serv, 100, ARRIVE, 100)
  assert atc_type == "straight"
  assert (atc_speed, atc_dist) == (1, 5)
  assert desired == serv.calculate_current_speed(100 - 5, 1, 2.0, 0.7)


def test_activate_count_follows_time_based_start():
  # check_steer=True: the count ramps up inside the time-based window
  # and back down outside it, and the fork-steering pause check uses the
  # same window (no pause without steering input).
  serv = _serv()
  sm = {"carState": SimpleNamespace(steeringPressed=False, steeringTorque=0.0)}
  assert _call(serv, 100, FORK_LEFT, 250, True, sm)[1] == "fork left"
  assert serv.atc_activate_count == 1
  assert not serv.atc_paused
  assert _call(serv, 100, FORK_LEFT, 750, True, sm)[1] == "fork left prepare"
  assert serv.atc_activate_count == 0


def test_unknown_turn_info_stays_none():
  serv = _serv()
  desired, atc_type, atc_speed, atc_dist = _call(serv, 100, 0, 100)
  assert atc_type == "none"
  assert (desired, atc_speed, atc_dist) == (250, 0, 0)


def _tollgate_serv(turn_info, dist, next_info=-1, next_dist=0):
  serv = _serv()
  serv.tollgate = TollgatePassed()
  serv.tollgate_left_m = 0.
  serv.xTurnInfo, serv.xDistToTurn = turn_info, dist
  serv.xTurnInfoNext, serv.xDistToTurnNext = next_info, next_dist
  return serv


def test_turn_after_tollgate_is_taken_up_once_past_the_gate():
  serv = _tollgate_serv(6, 20, TURN_LEFT, 320)
  serv._update_tollgate(0.)
  assert serv._atc_guidance() == (6, 20)   # never before the gate
  assert serv.tollgate_left_m == 0.
  serv.xDistToTurn, serv.xDistToTurnNext = -1, 299
  serv._update_tollgate(21.)
  assert serv._atc_guidance() == (TURN_LEFT, 299)
  # 30 km/h: 25 s is only 208 m, but right after the gate 400 m counts
  assert _type(serv, 30, *serv._atc_guidance()) == "atc left"
  assert _type(serv, 30, FORK_LEFT, 401) == "fork left prepare"


def test_tollgate_window_ends():
  serv = _tollgate_serv(6, 5)
  serv._update_tollgate(0.)
  serv.xTurnInfo, serv.xDistToTurn = FORK_LEFT, 1500
  serv._update_tollgate(5.)
  assert serv.tollgate_left_m == ATC_TOLLGATE_WINDOW_M
  serv._update_tollgate(ATC_TOLLGATE_WINDOW_M)
  assert serv.tollgate_left_m == 0.
  assert _type(serv, 30, FORK_LEFT, 300) == "fork left prepare"
