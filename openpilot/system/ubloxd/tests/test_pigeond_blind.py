import struct

import pytest

pytest.importorskip("serial")

from openpilot.system.ubloxd import pigeond


def nav_sat(satellites):
  body = struct.pack("<IBB2x", 1000, 1, satellites) + bytes(12 * satellites)
  return pigeond.add_ubx_checksum(pigeond.NAV_SAT + struct.pack("<H", len(body)) + body)


def drive(blind, seconds, dat, moving=True, start=0.):
  return [n for n in range(int(seconds * 10)) if blind.update(dat, moving, start + n * .1)]


def test_a_receiver_that_sees_nothing_is_cleared_once_after_minutes_of_driving():
  blind = pigeond.BlindReceiver()
  assert drive(blind, 3600, nav_sat(0), moving=False) == []          # in a garage
  cleared = drive(blind, 900, nav_sat(0), start=3600.)
  assert len(cleared) == 1 and abs(cleared[0] / 10 - pigeond.BLIND_DRIVE_S) < 2


def test_one_satellite_is_enough_to_leave_it_alone():
  blind = pigeond.BlindReceiver()
  assert drive(blind, 200, nav_sat(0)) == []
  assert not blind.update(nav_sat(1), True, 200.)
  assert drive(blind, 900, nav_sat(0), start=200.) == []             # a tunnel later


def test_a_report_cut_anywhere_is_read():
  report = b"\x01\x35" + nav_sat(5)
  for cut in range(len(report)):
    blind = pigeond.BlindReceiver()
    assert blind.saw_satellite(report[:cut]) or blind.saw_satellite(report[cut:]), cut
  assert not pigeond.BlindReceiver().saw_satellite(nav_sat(0) * 3)


@pytest.mark.parametrize("answer", [True, TimeoutError("No response from ublox")])
def test_the_running_receiver_is_cleared_and_started_again(monkeypatch, answer):
  calls, clock = [], [0.]

  class Pigeon:
    def receive(self):
      clock[0] += .5
      return nav_sat(0)

    def reset_device(self):
      calls.append("reset")
      if isinstance(answer, Exception):
        raise answer
      return answer

  class Sub(dict):
    alive = valid = {"carState": True}

    def update(self, _):
      self["carState"] = type("CarState", (), {"vEgo": 15.})
  monkeypatch.setattr(pigeond, "TTYPigeon", Pigeon)
  monkeypatch.setattr(pigeond, "init", lambda _: calls.append("init"))
  monkeypatch.setattr(pigeond, "save_almanac", lambda _: None)
  monkeypatch.setattr(pigeond.time, "monotonic", lambda: clock[0])
  monkeypatch.setattr(pigeond.messaging, "PubMaster", lambda _: type("Pub", (), {"send": lambda *a: None})())
  monkeypatch.setattr(pigeond.messaging, "SubMaster", lambda _: Sub())
  pigeond.run_receiving(900)
  assert calls == ["init", "reset", "init"]
