from types import SimpleNamespace

import pytest

from opendbc.car import car_helpers
from opendbc.car.structs import CarParams
from opendbc.car.vin import VIN_UNKNOWN


def test_skip_fw_query_keeps_can_fingerprint(monkeypatch):
  fingerprint = {0: {0x123: 8}, 1: {}, 2: {}, 3: {}, 4: {}, 5: {}, 6: {}, 7: {}}
  obd_multiplexing = []

  def unexpected_query(*args, **kwargs):
    raise AssertionError("active vehicle query was called")

  monkeypatch.setattr(car_helpers, "get_vin", unexpected_query)
  monkeypatch.setattr(car_helpers, "get_present_ecus", unexpected_query)
  monkeypatch.setattr(car_helpers, "get_fw_versions_ordered", unexpected_query)
  monkeypatch.setattr(car_helpers, "can_fingerprint", lambda can_recv: (None, fingerprint))

  result = car_helpers.fingerprint(lambda **kwargs: [], lambda msg: None, obd_multiplexing.append, 1, None, skip_fw_query=True)

  assert result[1] == fingerprint
  assert result[2] == VIN_UNKNOWN
  assert result[3] == []
  assert obd_multiplexing == [False]


@pytest.mark.parametrize(("forced_candidate", "expected_candidate", "expected_skip", "expected_source"), [
  ("FORCED_CAR", "FORCED_CAR", True, CarParams.FingerprintSource.fixed),
  (None, "AUTO_CAR", False, CarParams.FingerprintSource.can),
])
def test_only_valid_manual_selection_skips_fw_query(monkeypatch, forced_candidate, expected_candidate, expected_skip, expected_source):
  fingerprint = {0: {0x123: 8}}
  fingerprint_args = {}

  class FakeParams:
    def get(self, key):
      return "Selected Car" if key == "CarSelected3" else ""

    def put(self, key, value):
      pass

  class FakeCarInterface:
    @staticmethod
    def get_params(candidate, fingerprints, car_fw, alpha_long_allowed, is_release, docs):
      return SimpleNamespace(carFingerprint=candidate)

    def __init__(self, CP):
      self.CP = CP

  def fake_fingerprint(*args, **kwargs):
    fingerprint_args.update(kwargs)
    return "AUTO_CAR", fingerprint, VIN_UNKNOWN, [], CarParams.FingerprintSource.can, True

  monkeypatch.setattr(car_helpers, "Params", FakeParams)
  monkeypatch.setattr(car_helpers, "get_selected_car_platform", lambda selected_car: forced_candidate)
  monkeypatch.setattr(car_helpers, "fingerprint", fake_fingerprint)
  monkeypatch.setattr(car_helpers, "interfaces", {"FORCED_CAR": FakeCarInterface, "AUTO_CAR": FakeCarInterface})

  CI = car_helpers.get_car(lambda **kwargs: [], lambda msg: None, lambda enabled: None, False, False)

  assert fingerprint_args["skip_fw_query"] is expected_skip
  assert CI.CP.carFingerprint == expected_candidate
  assert CI.CP.fingerprintSource == expected_source
  assert CI.CP.carFw == []
  assert CI.CP.carVin == VIN_UNKNOWN


class LateInterface:
  def __init__(self, wanted):
    self.wanted = wanted

  def late_fingerprint_messages(self, candidate, fingerprint):
    return {bus: {a for a in addrs if fingerprint.get(bus, {}).get(a) != 8} for bus, addrs in self.wanted.items()}


def packets(*msgs):
  return [[SimpleNamespace(src=src, address=address, dat=b"\x00" * length) for src, address, length in msgs]]


def test_late_fingerprint_adds_only_the_requested_messages():
  fingerprints = {0: {0x123: 8}, 1: {0x420: 8}}
  feed = iter([packets((1, 0x460, 8), (0, 0x201, 6)), [], packets((1, 0x461, 8), (1, 0x999, 8), (129, 0x462, 8)),
               packets((1, 0x462, 8))])
  calls = []

  def can_recv(wait_for_one=False):
    calls.append(wait_for_one)
    return next(feed)

  missing = car_helpers.wait_for_late_fingerprint(can_recv, LateInterface({1: {0x460, 0x461, 0x462}}), "CAR", fingerprints)

  assert missing == {}
  assert fingerprints == {0: {0x123: 8}, 1: {0x420: 8, 0x460: 8, 0x461: 8, 0x462: 8}}  # no pedal, no 0x999, no loopback
  assert calls == [True] * 4  # stops as soon as the last one arrives


def test_late_fingerprint_gives_up_after_the_timeout():
  clock = iter(range(100))
  fingerprints = {1: {}}

  missing = car_helpers.wait_for_late_fingerprint(lambda wait_for_one=False: packets((1, 0x460, 8)),
                                                  LateInterface({1: {0x460, 0x461}}), "CAR", fingerprints,
                                                  timeout=5.0, monotonic=lambda: float(next(clock)))

  assert missing == {1: {0x460, 0x461}}
  assert fingerprints == {1: {}}  # half a stream is not written


def test_late_fingerprint_stops_after_its_packet_budget():
  calls = []

  def can_recv(wait_for_one=False):
    calls.append(1)
    return packets((1, 0x123, 8)) * 2  # two packets per read, as drain_sock can return

  missing = car_helpers.wait_for_late_fingerprint(can_recv, LateInterface({1: {0x460}}), "CAR", {1: {}}, frames=50,
                                                  monotonic=lambda: 0.0)

  assert missing == {1: {0x460}}
  assert len(calls) == 25


def test_late_fingerprint_needs_every_message_within_one_window():
  # 0x460 alone at packet 1, 0x461 alone at packet 30: pieces seconds apart never count.
  apart = [packets((1, 0x460, 8))] + [packets((0, 0x1, 8))] * 28 + [packets((1, 0x461, 8))] + [packets((0, 0x1, 8))] * 30
  feed = iter(apart)
  fingerprints = {1: {}}
  missing = car_helpers.wait_for_late_fingerprint(lambda wait_for_one=False: next(feed), LateInterface({1: {0x460, 0x461}}),
                                                  "CAR", fingerprints, frames=60, window=15, monotonic=lambda: 0.0)
  assert missing == {1: {0x460, 0x461}}
  assert fingerprints == {1: {}}

  # The same two, then a whole cycle together: that one counts.
  feed = iter(apart[:40] + [packets((1, 0x460, 8))] + [packets((0, 0x1, 8))] * 6 + [packets((1, 0x461, 8))])
  missing = car_helpers.wait_for_late_fingerprint(lambda wait_for_one=False: next(feed), LateInterface({1: {0x460, 0x461}}),
                                                  "CAR", fingerprints, frames=60, window=15, monotonic=lambda: 0.0)
  assert missing == {}
  assert fingerprints == {1: {0x460: 8, 0x461: 8}}


def test_late_fingerprint_read_count_is_bounded_when_can_recv_returns_at_once():
  calls = []

  def can_recv(wait_for_one=False):
    calls.append(1)
    return []

  missing = car_helpers.wait_for_late_fingerprint(can_recv, LateInterface({1: {0x460}}), "CAR", {1: {}},
                                                  max_recvs=7, monotonic=lambda: 0.0)

  assert missing == {1: {0x460}}
  assert len(calls) == 7


def test_late_fingerprint_does_not_read_when_nothing_is_missing():
  def can_recv(wait_for_one=False):
    raise AssertionError("read CAN although nothing was missing")

  assert car_helpers.wait_for_late_fingerprint(can_recv, LateInterface({1: {0x460}}), "CAR", {1: {0x460: 8}}) == {}
  assert car_helpers.wait_for_late_fingerprint(can_recv, object, "CAR", {1: {}}) == {}  # interface without the hook


def test_get_car_waits_for_late_messages_before_get_params(monkeypatch):
  fingerprint = {0: {0x123: 8}, 1: {0x420: 8}}
  seen = {}
  stored = {}

  class FakeParams:
    def get(self, key):
      return ""

    def put(self, key, value):
      stored[key] = value

  class FakeCarInterface(LateInterface):
    @staticmethod
    def get_params(candidate, fingerprints, car_fw, alpha_long_allowed, is_release, docs):
      seen["radar"] = fingerprints[1].get(0x460)
      return SimpleNamespace(carFingerprint=candidate)

    def __call__(self, CP):
      return SimpleNamespace(CP=CP)

  fake = FakeCarInterface({1: {0x460}})
  fake.get_params = FakeCarInterface.get_params
  monkeypatch.setattr(car_helpers, "Params", FakeParams)
  monkeypatch.setattr(car_helpers, "get_selected_car_platform", lambda selected_car: None)
  monkeypatch.setattr(car_helpers, "fingerprint", lambda *a, **k: ("AUTO_CAR", fingerprint, VIN_UNKNOWN, [],
                                                                   CarParams.FingerprintSource.can, True))
  monkeypatch.setattr(car_helpers, "interfaces", {"AUTO_CAR": fake})

  car_helpers.get_car(lambda wait_for_one=False: packets((1, 0x460, 8)), lambda msg: None, lambda enabled: None, False, False)

  assert seen["radar"] == 8
  assert "1120: 8" in stored["FingerPrints"]


def test_late_fingerprint_starts_over_after_a_can_pause():
  # 0x460 arrives, CAN stalls for 2 s (reads return nothing), then 0x461 alone: not one radar cycle.
  clock = {"t": 0.0}
  reads = iter([packets((1, 0x460, 8))] + [[]] * 100 + [packets((1, 0x461, 8))] + [packets((0, 0x1, 8))] * 20)

  def can_recv(wait_for_one=False):
    clock["t"] += 0.02
    return next(reads)

  fingerprints = {1: {}}
  missing = car_helpers.wait_for_late_fingerprint(can_recv, LateInterface({1: {0x460, 0x461}}), "CAR", fingerprints,
                                                  frames=22, monotonic=lambda: clock["t"])
  assert missing == {1: {0x460, 0x461}}
  assert fingerprints == {1: {}}


def test_late_fingerprint_does_not_take_packets_past_its_budget_from_one_read():
  # The 3rd packet of a single read would complete the radar, but the budget is 2.
  feed = iter([packets((1, 0x460, 8)) + packets((0, 0x1, 8)) + packets((1, 0x461, 8))])
  fingerprints = {1: {}}
  missing = car_helpers.wait_for_late_fingerprint(lambda wait_for_one=False: next(feed), LateInterface({1: {0x460, 0x461}}),
                                                  "CAR", fingerprints, frames=2, monotonic=lambda: 0.0)
  assert missing == {1: {0x460, 0x461}}
  assert fingerprints == {1: {}}
