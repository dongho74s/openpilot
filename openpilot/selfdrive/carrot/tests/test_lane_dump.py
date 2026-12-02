"""Tests for the laneCurrent dump interval decision.

The decision is a pure function (lane_dump.py, no msgq/cereal), so these
tests run without the message bus. The dump path in carrot_serv
(_update_carrot_navi) is not covered by test_carrot_navi_serv.py, which
does not collect in this environment.
"""
from openpilot.selfdrive.carrot.lane_dump import lane_dump_due


def test_change_after_1s():
  # Changed value, 1 s since the last dump: fires.
  assert lane_dump_due((3, 1), (2, 1), 100.0, 101.0)


def test_change_too_soon():
  # Changed value, only 0.5 s since the last dump: a flickering value
  # must not spam the log.
  assert not lane_dump_due((3, 1), (2, 1), 100.0, 100.5)


def test_heartbeat_30s():
  # Unchanged value, 30 s since the last dump: heartbeat fires.
  assert lane_dump_due((2, 1), (2, 1), 100.0, 130.0)


def test_no_heartbeat_before_30s():
  # Unchanged value, 29 s since the last dump: not yet.
  assert not lane_dump_due((2, 1), (2, 1), 100.0, 129.0)


def test_first_call():
  # First call (last_t = 0, now large): the heartbeat fires immediately.
  assert lane_dump_due((3, 1), (-1, -1), 0.0, 1000.0)
