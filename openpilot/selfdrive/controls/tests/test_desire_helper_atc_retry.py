"""ATC auto lane-change retry control (3번: 실패/재시도).

Cooldown 5 s (failure only), at most 2 retries per guidance, no auto retry
after a driver cancel. DT_MDL is 0.05 s, so 1 s settle = 20 frames and
5 s cooldown = 100 frames.
"""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.constants import ATC_ARRIVAL_SETTLE_S

OFF = log.LaneChangeState.off
PRE = log.LaneChangeState.preLaneChange
STARTING = log.LaneChangeState.laneChangeStarting
FINISHING = log.LaneChangeState.laneChangeFinishing


def make_car_state(right_blinker=False, left_blinker=False, v_ego_kph=72.0,
                   steering_pressed=False, steering_torque=0.0,
                   trailer_connected=False):
  return SimpleNamespace(
    canValid=True,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    vEgo=v_ego_kph / 3.6,
    aEgo=0.0,
    trailerConnected=trailer_connected,
    steeringTorque=steering_torque,
    steeringPressed=steering_pressed,
  )


def configure_side(side):
  """Right (or left) side open for a pure ATC auto start: last lane, clear
  edge, no object, no BSD hold."""
  side.lane_available = True
  side.edge_available = True
  side.dist_to_edge_far = 2.0
  side.lane_change_available_geom = False
  side.lane_change_available = True
  side.side_object_detected = False
  side.bsd_hold_counter = 0
  side.lane_line_info_mod = 0
  side.lane_line_info_edge_detect = False
  side.lane_change_available_released = False
  side.lane_available_trigger = True
  side.lane_appeared = False
  side.lane_exist_count.counter = 0


def make_model(yaw_rate=0.0, model_speed_kph=72.0, right_line_y=2.0):
  """Model data with a constant-curvature near path. yaw_rate is the model
  yaw rate (rad/s) on every node; model speed is constant. The lane lines
  are straight (right line right_line_y out) unless a crossing is
  simulated by varying right_line_y across frames."""
  n = 33
  return SimpleNamespace(
    orientationRate=SimpleNamespace(z=[yaw_rate] * n),
    velocity=SimpleNamespace(x=[model_speed_kph / 3.6] * n),
    laneLines=[
      SimpleNamespace(y=[-2.0]),
      SimpleNamespace(y=[-2.0]),
      SimpleNamespace(y=[right_line_y]),
      SimpleNamespace(y=[2.0]),
    ],
  )


def make_radar(lead_dist=None, lead_kph=None):
  """Radar with a leadOne, or no lead (both None)."""
  if lead_dist is None:
    return SimpleNamespace()
  return SimpleNamespace(
    leadOne=SimpleNamespace(status=True, dRel=lead_dist, vLead=lead_kph / 3.6),
  )


class TestAtcRetry:
  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar, **kwargs: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    # _atc_prev_x_dist_to_turn starts at 0, so the first frame would look
    # like a new guidance (300 - 0 > 50) and reset the retry budget.
    # Sync it with the setup distance so a preset count survives frame 1.
    self.helper._atc_prev_x_dist_to_turn = 300
    configure_side(self.helper.right)
    configure_side(self.helper.left)
    self.carrot_man = SimpleNamespace(
      atcType="fork right",
      xDistToTurn=300,
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )

  def update(self, car=None, lateral_active=True, lane_change_prob=0.0):
    self.helper.update(
      car or make_car_state(),
      SimpleNamespace(),
      lateral_active,
      lane_change_prob,
      self.carrot_man,
      SimpleNamespace(),
    )

  def run(self, n, **kwargs):
    for _ in range(n):
      self.update(**kwargs)

  def drive_to_pre_lane_change(self):
    """ATC request live: 1 frame type-change ignore, then off -> pre."""
    self.update()
    self.update()
    assert self.helper.lane_change_state == PRE

  def drive_to_starting(self):
    """Pure ATC auto start (right fork): pre -> Starting in ~1 frame."""
    self.drive_to_pre_lane_change()
    self.update()
    assert self.helper.lane_change_state == STARTING
    assert self.helper._atc_attempt_active

  def test_timeout_counts_once(self):
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"
    assert self.helper.atc_cooldown_timer > 0.0
    # No double count on the following frames.
    self.run(5)
    assert self.helper.atc_retry_count == 1

  def test_one_frame_flicker_does_not_count(self):
    self.drive_to_pre_lane_change()
    # A type change flickers the desire off for 1 frame: FSM off, then
    # back in preLaneChange. No (b) candidate (atc_only is False on a
    # type-change frame) and no count. A speed drop is NOT used: it logs
    # ATC_PRE_EXIT slow and closes the wait (see test_log_pre_exit_slow).
    self.carrot_man.atcType = "atc right"
    self.update()
    assert self.helper.lane_change_state == OFF
    # Back in preLaneChange: the wait is preserved (first entry kept).
    self.helper.lane_change_state = PRE
    self.run(25)
    assert self.helper.atc_retry_count == 0

  def test_normal_ending_does_not_count(self):
    self.drive_to_pre_lane_change()
    # Guidance ends (atc_type -> none): reset, no failure, no cooldown.
    self.carrot_man.atcType = "none"
    self.run(25)
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_failure_reason == ""
    assert self.helper.atc_cooldown_timer == 0.0

  def test_turn_transition_does_not_count(self):
    self.drive_to_pre_lane_change()
    # Window closes because we arrived at the turn (atc -> turn): reset.
    self.carrot_man.atcType = "turn right"
    self.run(25)
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_failure_reason == ""

  def test_cooldown_blocks_atc_start_but_not_driver_start(self):
    # ATC: cooldown running -> the ATC blinker goes off and the waiting
    # change is dropped (FSM off, no false intent to following cars).
    self.drive_to_pre_lane_change()
    self.helper.atc_cooldown_timer = 5.0
    self.run(10)
    assert self.helper.lane_change_state == OFF
    # Cooldown expired -> the blinker comes back, the FSM re-enters on the
    # rising edge and the same situation starts (auto-retry).
    self.run(100)
    assert self.helper.lane_change_state == STARTING

  def test_remote_lane_change_not_blocked_by_cooldown(self):
    # Bluetooth remote request with no nav request (atc_only False): the
    # else-branch auto start must not be gated by the ATC retry block.
    # The remote start needs start_gate, so the side needs geometry here.
    self.carrot_man.atcType = "none"
    self.helper.right.lane_change_available_geom = True
    self.helper.atc_cooldown_timer = 5.0
    self.helper.bluetooth_commands = SimpleNamespace(
        read=lambda allowed: 'laneRight' if allowed else None)
    self.run(3)
    assert self.helper.lane_change_state == STARTING
    assert not self.helper._atc_attempt_active

  def test_driver_change_not_blocked_by_cooldown(self):
    # Driver blinker on the same side as the ATC request (no blinker
    # conflict): the driver change starts even with the cooldown running.
    self.carrot_man.atcType = "fork left"
    self.helper.atc_cooldown_timer = 5.0
    self.update(make_car_state(left_blinker=True))
    self.update(make_car_state(left_blinker=True))
    assert self.helper.lane_change_state == STARTING

  def test_driver_cancel_sets_no_retry_flag_without_count(self):
    self.drive_to_pre_lane_change()
    # Opposite torque while the ATC blinker (right) is on.
    self.update(make_car_state(steering_pressed=True, steering_torque=5.0))
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0
    assert self.helper.atc_no_retry_guidance
    assert self.helper.atc_failure_reason == "driver_cancel"
    # No spurious re-entry: the cancel frame's desire stayed high, so
    # there is no rising edge and the FSM stays off.
    self.run(10)
    assert self.helper.lane_change_state == OFF
    # A phase advance within the same guidance does NOT re-enter: the
    # blinker stays off for this guidance, so there is no rising edge.
    self.carrot_man.atcType = "atc right"
    self.run(3)
    assert self.helper.lane_change_state == OFF
    self.run(10)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 0

  def test_success_resets_retry_count(self):
    self.drive_to_starting()
    self.helper.atc_retry_count = 1
    was_active = False
    for _ in range(80):
      self.update()
      if self.helper.lane_change_state in (STARTING, FINISHING):
        was_active = True
      if was_active and self.helper.lane_change_state == PRE:
        break
    assert was_active
    assert self.helper.lane_change_state == PRE
    assert not self.helper._atc_attempt_active
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_failure_reason == ""

  def _drive_to_finishing(self):
    """Starting -> Finishing (lane_change_prob 0.0: the model says the
    change is over, ll_prob decays). The settle timer is 0 on entry."""
    self.drive_to_starting()
    for _ in range(30):
      self.update()
      if self.helper.lane_change_state == FINISHING:
        break
    assert self.helper.lane_change_state == FINISHING
    assert self.helper._arrival_settle_timer == 0.0

  def _run_to_pre(self, max_frames=40):
    """Run until the change completes (PRE) or the frame budget ends."""
    for _ in range(max_frames):
      self.update()
      if self.helper.lane_change_state == PRE:
        break
    return self.helper.lane_change_state

  def test_arrival_short_signal_does_not_complete(self):
    # (2번) The arrival signal true for 0.5 s (< 1.0 s settle) must not
    # complete the change, even though the ll_prob ramp is halfway up.
    self._drive_to_finishing()
    self.run(10)  # 10 frames x 0.05 s = 0.5 s of steady arrival signal
    assert self.helper.lane_change_state == FINISHING
    assert self.helper._arrival_settle_timer == pytest.approx(0.5, abs=0.06)

  def test_arrival_continuous_signal_completes(self):
    # (2번) The arrival signal true continuously for the settle time
    # completes the change: ~20 frames (1.0 s) from Finishing entry.
    self._drive_to_finishing()
    assert self._run_to_pre() == PRE
    assert self.helper._arrival_settle_timer >= ATC_ARRIVAL_SETTLE_S
    assert not self.helper._atc_attempt_active
    assert self.helper.atc_retry_count == 0

  def test_arrival_flicker_restarts_settle(self):
    # (2번) 19 frames of steady signal (ll_prob ~0.95, settle ~0.95 s),
    # then one high frame: ll_prob still ramps to 1.0, but the settle
    # timer restarts, so the change must NOT complete on the next frame
    # (the old code completed on ll_prob alone). Half a settle later it
    # is still un-arrived; a full settle after the flicker completes it.
    self._drive_to_finishing()
    self.run(19)
    assert self.helper.lane_change_state == FINISHING
    self.update(lane_change_prob=0.5)
    assert self.helper.lane_change_state == FINISHING
    assert self.helper._arrival_settle_timer == 0.0
    assert self.helper.lane_change_ll_prob > 0.99
    self.run(10)  # 0.5 s after the flicker: still not settled
    assert self.helper.lane_change_state == FINISHING
    assert self._run_to_pre() == PRE

  def test_three_attempts_allowed_fourth_blocked(self):
    # Attempt 1: start -> timeout (count 1). The cooldown is cleared
    # right after each failure so only the cap is under test.
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.atc_retry_count == 1
    self.helper.atc_cooldown_timer = 0.0
    assert not self.helper._atc_retry_blocked()
    # Attempt 2 (first retry): phase advance re-enters, starts, times out.
    self.carrot_man.atcType = "atc right"
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.atc_retry_count == 2
    self.helper.atc_cooldown_timer = 0.0
    assert not self.helper._atc_retry_blocked()
    # Attempt 3 (second retry): still allowed — 2 failures is not > 2.
    self.carrot_man.atcType = "fork right"
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.atc_retry_count == 3
    self.helper.atc_cooldown_timer = 0.0
    assert self.helper._atc_retry_blocked()
    # Attempt 4: blocked — the blinker stays off (cap), so the FSM never
    # even re-enters preLaneChange, let alone starts.
    self.carrot_man.atcType = "atc right"
    self.run(10)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 3

  def test_guidance_reset_clears_count_but_not_cooldown(self):
    self.helper.atc_retry_count = 1
    self.helper.atc_no_retry_guidance = True
    self.helper.atc_failure_reason = "timeout"
    self.helper.atc_cooldown_timer = 3.0
    # New guidance: xDistToTurn jumps up.
    self.carrot_man.xDistToTurn = 400
    self.update()
    assert self.helper.atc_retry_count == 0
    assert not self.helper.atc_no_retry_guidance
    assert self.helper.atc_failure_reason == ""
    assert self.helper.atc_cooldown_timer > 0.0
    # Normal approach (distance shrinks): no reset.
    self.helper.atc_retry_count = 1
    self.carrot_man.xDistToTurn = 390
    self.update()
    assert self.helper.atc_retry_count == 1

  # ─ Give-up latch (포기 판정) ─────────────────────────────────────
  # v_ego is 20 m/s in this harness (72 kph), so xDistToTurn 100 m = 5 s
  # remaining (below the 8 s latch), 300 m = 15 s (above the 10 s release).

  def test_give_up_latches_only_on_retry(self):
    # Remaining time 5 s but no failure yet: the first attempt is never
    # blocked — it proceeds to Starting.
    self.carrot_man.xDistToTurn = 100
    self.run(5)
    assert not self.helper.atc_abandoned
    assert self.helper.atc_failure_reason == ""
    assert self.helper.lane_change_state == STARTING
    # One failure (count 1) with the same remaining time: latch on. The
    # reason is NOT overwritten by the latch — it stays "" (no failure was
    # registered here, the count was set directly); the give-up shows in
    # the AB flag of the log.
    self.helper.atc_retry_count = 1
    self.run(5)
    assert self.helper.atc_abandoned
    assert self.helper.atc_failure_reason == ""
    assert "AB=1" in self.helper.desireLog

  def test_give_up_blocks_retry_start(self):
    # One failure already, remaining time 5 s: the latch is on, so the
    # blinker stays off and no retry starts — the FSM never enters PRE.
    self.helper.atc_retry_count = 1
    self.carrot_man.xDistToTurn = 100
    self.run(5)
    assert self.helper.atc_abandoned
    assert self.helper.lane_change_state == OFF
    # A phase advance does not re-enter either (blinker stays off).
    self.carrot_man.atcType = "atc right"
    self.run(5)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 1

  def test_give_up_hysteresis_release(self):
    self.helper.atc_retry_count = 1
    self.carrot_man.xDistToTurn = 100
    self.run(3)
    assert self.helper.atc_abandoned
    # Same distance, car slowed to 11 m/s: remaining 9.1 s is inside the
    # 8-10 s band, so the latch stays on.
    self.run(3, car=make_car_state(v_ego_kph=39.6))
    assert self.helper.atc_abandoned
    # Slowed further to 8 m/s: remaining 12.5 s, past the 10 s release.
    # (xDist did not jump, so no guidance reset is involved.)
    self.run(3, car=make_car_state(v_ego_kph=28.8))
    assert not self.helper.atc_abandoned
    assert self.helper.atc_failure_reason == ""

  def test_give_up_does_not_abort_in_progress_change(self):
    # A retry already in progress when the remaining time drops below 8 s:
    # the latch sets, but the maneuver continues (blinker stays on). The
    # failure reason stays the prior cause ("timeout") — the latch does not
    # overwrite it; the give-up shows in the AB flag.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_starting()
    assert self.helper.lane_change_state == STARTING
    self.carrot_man.xDistToTurn = 100
    self.run(10)
    assert self.helper.atc_abandoned
    assert self.helper.atc_failure_reason == "timeout"
    assert "AB=1" in self.helper.desireLog
    # The maneuver continues (Starting -> Finishing); it is not aborted.
    assert self.helper.lane_change_state in (STARTING, FINISHING)

  def test_give_up_releases_on_guidance_change(self):
    self.helper.atc_retry_count = 1
    self.carrot_man.xDistToTurn = 100
    self.run(3)
    assert self.helper.atc_abandoned
    # Guidance ends: reset clears the latch (and the count).
    self.carrot_man.atcType = "none"
    self.run(3)
    assert not self.helper.atc_abandoned
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_failure_reason == ""

  def test_latch_frame_off_does_not_count(self):
    # The latch frame: remaining time drops below 8 s AND the FSM drops to
    # off in the same update (here via a speed drop). The blinker is
    # still on that frame (suppression lags one frame), so the off must
    # not count as a failure: no count right after the frame, and no
    # count after waiting. A lateral drop is NOT used: it logs PRE_EXIT
    # lateral, so it would not test the guard. xDist 40 m keeps the
    # remaining time below 8 s at the low speed (40 / 5.5 = 7.3 s), so
    # the latch stays set.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    assert self.helper.lane_change_state == PRE
    self.carrot_man.xDistToTurn = 40
    self.update(car=make_car_state(v_ego_kph=20.0))
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_abandoned
    # Restore speed and wait: still no count.
    self.run(25)
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"

  def test_torque_hold_then_release_does_not_count(self):
    # Second path the guard blocks: latch on, driver holding a confirming
    # torque so the blinker stays on (no suppression) while the FSM waits
    # in preLaneChange. A speed drop puts the FSM off with the blinker
    # still on; holding the torque must not count, and releasing the
    # torque (suppression fires, FSM stays off) must not count either.
    # A lateral drop is NOT used: it logs PRE_EXIT lateral, so it would
    # not test the guard.
    # xDist 40 m keeps the remaining time below 8 s at the low speed.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    self.carrot_man.xDistToTurn = 40
    # Confirming torque (right change: torque < 0): latch sets, blinker
    # stays on, FSM waits in PRE — the start gate is closed (no geometry
    # in this config), so the torque does not start the change.
    self.update(car=make_car_state(steering_pressed=True, steering_torque=-5.0))
    assert self.helper.atc_abandoned
    assert self.helper.lane_change_state == PRE
    # Speed drop while holding torque: FSM off, blinker still on.
    self.update(car=make_car_state(steering_pressed=True, steering_torque=-5.0, v_ego_kph=20.0))
    assert self.helper.lane_change_state == OFF
    # Keep holding: no count.
    self.run(25, car=make_car_state(steering_pressed=True, steering_torque=-5.0))
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"
    # Release the torque: suppression fires, FSM stays off. Still no count.
    self.run(25)
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"

  def test_suppressed_wait_does_not_count(self):
    # Count=1 after a timeout, waiting in preLaneChange; the remaining time
    # drops below 8 s -> the latch sets, the blinker is suppressed and the
    # FSM drops to off. That off must NOT count as a failure:
    # count stays 1, the failure reason stays "timeout" (the latch does not
    # overwrite it), and the give-up shows in the AB flag.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    assert self.helper.lane_change_state == PRE
    self.carrot_man.xDistToTurn = 100
    self.run(30)  # a count would show here
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"
    assert self.helper.atc_abandoned
    assert "AB=1" in self.helper.desireLog

  def test_cooldown_blinker_returns_and_retries(self):
    # After a timeout failure the ATC blinker goes off (FSM off); when the
    # cooldown expires the blinker comes back and the FSM re-enters on the
    # rising edge — the retry happens on its own.
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 1
    self.run(110)
    assert self.helper.lane_change_state == STARTING
    # The blinker came back to normal output, not stuck in the conflict
    # state (atc_active 2): the retry start itself proves it.
    assert self.helper.atc_active == 1

  def test_driver_torque_confirmation_starts_despite_latch(self):
    # The latch is on (retry + 5 s left), but the driver presses the wheel
    # toward the target lane (right change: torque < 0): a torque
    # confirmation is never gated by the retry block, so the change starts.
    # The torque path still needs a valid start gate (geometry), so the
    # side's geometry is opened here — without it, start_gate is closed
    # and even a torque confirmation cannot start (pre-existing design,
    # not the retry block).
    self.helper.atc_retry_count = 1
    self.helper.right.lane_change_available_geom = True
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    self.carrot_man.xDistToTurn = 100
    self.run(3, car=make_car_state(steering_pressed=True, steering_torque=-5.0))
    assert self.helper.atc_abandoned
    assert self.helper.lane_change_state == STARTING

  def test_opposite_torque_does_not_lift_suppression(self):
    # The latch is on (retry + 5 s left). Opposite torque (the cancel
    # direction for a right change: torque > 0) must NOT lift the
    # suppression: the blinker stays off and the FSM stays off, frame by
    # frame — no flicker loop of re-enter -> cancel -> off.
    self.helper.atc_retry_count = 1
    self.carrot_man.xDistToTurn = 100
    for _ in range(15):
      self.update(car=make_car_state(steering_pressed=True, steering_torque=5.0))
      assert self.helper.lane_change_state == OFF
    assert self.helper.atc_abandoned
    assert self.helper.atc_retry_count == 1

  # ─ Transition-event logging (로그 단계) ──────────────────────────
  # Events fire once, on the transition; the per-frame status line and the
  # overtake/return events keep their own desireLog slots, so no writer
  # overwrites another in the same frame.

  def test_log_start_event_once(self):
    self.drive_to_starting()
    # xDist 300 m at 20 m/s: 15 s left. v_ego 20 m/s, xDist 300 m.
    # REM_ENTRY is the remaining time at preLaneChange entry (15 s),
    # WAIT is the entry-to-start time.
    assert len(self.helper._evt_queue) == 1
    assert self.helper._evt_queue[0][1].startswith("ATC_START REM=15 V=20 XDIST=300")
    assert "REM_ENTRY=15" in self.helper._evt_queue[0][1]
    assert "WAIT=" in self.helper._evt_queue[0][1]
    assert "ATC_START REM=15 V=20 XDIST=300" in self.helper.desireLog
    # Still the same event 10 frames later (not rewritten per frame).
    self.run(10)
    assert len(self.helper._evt_queue) == 1
    assert self.helper._evt_queue[0][1].startswith("ATC_START REM=15 V=20 XDIST=300")

  def test_log_end_ok(self):
    self.drive_to_starting()
    was_active = False
    for _ in range(80):
      self.update()
      if self.helper.lane_change_state in (STARTING, FINISHING):
        was_active = True
      if was_active and self.helper.lane_change_state == PRE:
        break
    assert was_active
    assert self.helper.lane_change_state == PRE
    assert "ATC_END OK T=" in self.helper.desireLog

  def test_log_end_timeout(self):
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_END TIMEOUT T=10.5" in self.helper.desireLog

  def test_log_pre_exit_latch(self):
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    self.carrot_man.xDistToTurn = 100
    self.run(30)
    assert "ATC_PRE_EXIT latch" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    assert "WAIT=" in self.helper.desireLog

  def test_log_pre_exit_driver_cancel(self):
    self.drive_to_pre_lane_change()
    self.update(make_car_state(steering_pressed=True, steering_torque=5.0))
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT driver_cancel" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog

  def test_log_reset_new_guidance(self):
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.helper.atc_cooldown_timer = 3.0
    self.carrot_man.xDistToTurn = 400
    self.update()
    assert "ATC_RESET new_guidance" in self.helper.desireLog

  def test_log_slots_do_not_overwrite(self):
    # ATC status line and a trailer event in the same frame: both appear.
    self.drive_to_pre_lane_change()
    self.update(car=make_car_state(trailer_connected=True))
    assert "ATC:" in self.helper.desireLog
    assert "TRAILER:MANEUVER_BLOCKED" in self.helper.desireLog

  # ─ Log diff 2차 검토 반영 ────────────────────────────────────────

  def test_log_pre_exit_request_ended(self):
    # Fix 1: the wait ends because the type changed to a turn. The reset
    # block runs first and used to clear _atc_pre_active before the
    # bookkeeping could log the PRE_EXIT (dead code). Now the reset block
    # logs it before clearing, with the entry remaining time and the wait.
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left
    self.carrot_man.atcType = "turn right"
    self.update()
    # Both events fire in the same frame and both survive (queue, #2).
    assert "ATC_PRE_EXIT request_ended" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    assert "ATC_RESET request_ended" in self.helper.desireLog
    msgs = [msg for _, msg, _ in self.helper._evt_queue]
    assert any("ATC_PRE_EXIT request_ended" in m for m in msgs)
    assert any("ATC_RESET request_ended" in m for m in msgs)
    seqs = [seq for seq, _, _ in self.helper._evt_queue]
    assert len(set(seqs)) == len(seqs)  # distinct sequence numbers

  def test_log_event_expiry(self):
    # Fix 2: an event expires after 5 s instead of lingering until the
    # next event (which could be minutes later).
    self.drive_to_starting()
    assert "ATC_START" in self.helper.desireLog
    self.helper._evt_clock_s += 6.0  # simulate 6 s passing
    self.update()
    assert "ATC_START" not in self.helper.desireLog
    assert len(self.helper._evt_queue) == 0

  def test_log_end_abort_lateral(self):
    # Rec 1: an attempt aborted by disengage gets a log-only END (no
    # count, no cooldown) so its elapsed time is not missing.
    self.drive_to_starting()
    self.update(lateral_active=False)
    assert self.helper.lane_change_state == OFF
    assert "ATC_END ABORT lateral" in self.helper.desireLog
    assert self.helper.atc_retry_count == 0
    assert not self.helper._atc_attempt_active

  def test_log_end_abort_reset(self):
    # Rec 1: an attempt cut short by the guidance ending gets a log-only
    # END ABORT (with the reset kind) plus the ATC_RESET event.
    self.drive_to_starting()
    self.carrot_man.atcType = "turn right"
    self.update()
    assert "ATC_END ABORT request_ended" in self.helper.desireLog
    assert "ATC_RESET request_ended" in self.helper.desireLog
    assert self.helper.atc_retry_count == 0

  def test_flicker_reentry_keeps_first_entry(self):
    # Rec 2: a type change flickers the FSM off for 1 frame and back into
    # preLaneChange. The first entry's REM_ENTRY/WAIT must survive the
    # flicker (they describe the same wait), not be overwritten.
    self.drive_to_pre_lane_change()  # xDist 300: entry REM 15
    assert self.helper._atc_pre_entry_rem == 15
    # Same direction, still a request type: no reset, just a 1-frame drop.
    self.carrot_man.atcType = "atc right"
    self.carrot_man.xDistToTurn = 200  # remaining would be 10 if reset
    self.update()  # flicker: FSM off for 1 frame
    assert self.helper.lane_change_state == OFF
    self.update()  # re-enter preLaneChange
    assert self.helper.lane_change_state == PRE
    assert self.helper._atc_pre_entry_rem == 15
    assert self.helper._atc_pre_wait_s > 0.0

  def test_trailer_event_once(self):
    # Fix 1 (v3): the trailer event is edge-triggered (once per block),
    # not once per frame — a 20 Hz flood would fill the 5-event queue
    # and push ATC events out.
    self.drive_to_pre_lane_change()
    self.update(car=make_car_state(trailer_connected=True))
    seq_after_first = self.helper._evt_seq
    assert any("TRAILER:MANEUVER_BLOCKED" in m for _, m, _ in self.helper._evt_queue)
    # Still blocked next frame: no new event.
    self.update(car=make_car_state(trailer_connected=True))
    assert self.helper._evt_seq == seq_after_first
    # 48 more blocked frames: the sequence only grows by the (b) settle
    # (window_closed, at most 1), never by 48 trailer events.
    self.run(48, car=make_car_state(trailer_connected=True))
    assert self.helper._evt_seq <= seq_after_first + 2
    assert any("TRAILER:MANEUVER_BLOCKED" in m for _, m, _ in self.helper._evt_queue)

  def test_log_pre_exit_other(self):
    # Fix 3 (v3): the wait is left dangling (the FSM is off with the wait
    # active and no definitive reason). It must close with ATC_PRE_EXIT
    # other and stop accumulating wait time. The close needs off to
    # persist for ATC_OFF_OTHER_S (0.5 s): a 1-frame type-change flicker
    # re-enters preLaneChange before that. The off is made by alternating
    # the ATC type every frame: each type change drops the desire for
    # 1 frame, so the FSM stays off while the wait stays active (the
    # PRE_EXIT reason is None on a type-change frame, so it does not
    # clear the wait). A speed drop is NOT used: it logs ATC_PRE_EXIT
    # slow and closes the wait (see test_log_pre_exit_slow).
    self.drive_to_pre_lane_change()
    for i in range(12):  # 0.6 s off, past the 0.5 s threshold
      self.carrot_man.atcType = "atc right" if i % 2 == 0 else "fork right"
      self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT other" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    # The wait is closed: keep the FSM off (keep alternating the type) and
    # the wait time must not accumulate. The alternation continues from
    # the type the first loop ended on ("fork right"), so the first frame
    # changes it to "atc right" and the desire stays off.
    assert not self.helper._atc_pre_active
    wait = self.helper._atc_pre_wait_s
    for i in range(10):
      self.carrot_man.atcType = "atc right" if i % 2 == 0 else "fork right"
      self.update()
    assert self.helper._atc_pre_wait_s == wait

  def test_log_pre_exit_other_ignores_short_flicker(self):
    # The "other" close needs 0.5 s continuously off: a short multi-frame
    # flicker (type alternating for 3 frames = 0.15 s) must NOT close the
    # wait — the FSM re-enters preLaneChange and the first entry is kept.
    self.drive_to_pre_lane_change()
    for i in range(3):
      self.carrot_man.atcType = "atc right" if i % 2 == 0 else "fork right"
      self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT other" not in self.helper.desireLog
    assert self.helper._atc_pre_active
    # Back in preLaneChange: the wait is preserved, first entry kept.
    self.update()
    assert self.helper.lane_change_state == PRE
    assert self.helper._atc_pre_entry_rem == 15

  def test_log_end_ok_after_reset(self):
    # Improvement (v3): the guidance resets mid-attempt but the change
    # still completes (Finishing is committed). The completion is logged
    # as OK_AFTER_RESET so the ABORT T= (the reset time) is not misread
    # as the change duration.
    self.drive_to_starting()
    for _ in range(40):
      self.update()
      if self.helper.lane_change_state == FINISHING:
        break
    assert self.helper.lane_change_state == FINISHING
    self.carrot_man.atcType = "turn right"
    self.update()
    assert "ATC_END ABORT request_ended" in self.helper.desireLog
    for _ in range(80):
      self.update()
      if self.helper.lane_change_state == PRE:
        break
    assert "ATC_END OK_AFTER_RESET T=" in self.helper.desireLog

  def test_reset_flag_cleared_before_driver_change(self):
    # Fix 1 (v4): after a reset mid-attempt, the flag must not leak into
    # a later driver change. Reset -> driver cancel -> driver change
    # completes: no fake ATC_END OK_AFTER_RESET.
    self.drive_to_starting()
    self.carrot_man.atcType = "turn right"
    self.update()
    assert "ATC_END ABORT request_ended" in self.helper.desireLog
    assert self.helper._atc_reset_during_attempt
    # Driver cancels the change (steering press): FSM off, flag cleared
    # at the end of the frame.
    self.update(make_car_state(steering_pressed=True, steering_torque=5.0))
    assert self.helper.lane_change_state == OFF
    assert not self.helper._atc_reset_during_attempt
    # Later driver lane change (right blinker + torque) to completion.
    # The side needs geometry available for a driver start (the ATC
    # harness configures it False; ATC starts via the geometry release).
    self.carrot_man.atcType = ""
    self.helper.right.lane_change_available_geom = True
    was_active = False
    for _ in range(100):
      self.update(car=make_car_state(right_blinker=True, steering_pressed=True,
                                     steering_torque=-5.0), lane_change_prob=0.5)
      if self.helper.lane_change_state in (STARTING, FINISHING):
        was_active = True
      if was_active and self.helper.lane_change_state == PRE:
        break
    assert was_active
    assert "OK_AFTER_RESET" not in self.helper.desireLog

  def test_log_pre_exit_lateral(self):
    # Decision 2 (v4): a lateral drop (disengage) while waiting in
    # preLaneChange is NOT a failure. It logs ATC_PRE_EXIT lateral and
    # takes no count or cooldown (the (a) timeout path excludes
    # disengages the same way).
    self.drive_to_pre_lane_change()
    self.update(lateral_active=False)
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT lateral" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    assert not self.helper._atc_pre_active
    self.run(25)
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0

  def test_log_pre_exit_trailer(self):
    # Decision 1 (v5): a trailer block while waiting in preLaneChange is
    # NOT a failure (the (a) timeout path excludes it the same way:
    # ABORT trailer, no count). It logs ATC_PRE_EXIT trailer and takes
    # no count or cooldown.
    self.drive_to_pre_lane_change()
    self.update(car=make_car_state(trailer_connected=True))
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT trailer" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    assert not self.helper._atc_pre_active
    self.run(25, car=make_car_state(trailer_connected=True))
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0

  def test_wait_restarts_after_reset_while_in_pre_lane_change(self):
    # Minor 2 (v5): the guidance changes (xDist jumps -> new_guidance)
    # but the FSM stays in preLaneChange. The reset clears the wait, and
    # with no off -> PRE re-entry the new guidance's wait was never
    # tracked — the next ATC_START logged REM_ENTRY=-1 WAIT=0.0. After
    # the reset the wait restarts while still in PRE, so the START logs
    # the new entry values.
    self.drive_to_pre_lane_change()  # xDist 300: entry REM 15
    assert self.helper._atc_pre_entry_rem == 15
    # New guidance (xDist jumps +100 m). The reset clears the wait; the
    # FSM may stay in PRE (wait restarts there) or go to Starting on the
    # same frame (the START then uses the current remaining time). Either
    # way the START must carry the new entry values, not REM_ENTRY=-1.
    self.carrot_man.xDistToTurn = 400  # +100 m: new_guidance
    self.update()
    self.helper.right.lane_change_available_geom = True
    self.run(5)
    assert "ATC_START" in self.helper.desireLog
    assert "REM_ENTRY=20" in self.helper.desireLog
    assert "REM_ENTRY=-1" not in self.helper.desireLog

  def test_log_pre_exit_slow(self):
    # v6: a speed drop below the lane-change minimum while waiting in
    # preLaneChange is the FSM's minimum-speed guard, not the nav window
    # closing. It logs ATC_PRE_EXIT slow and takes no count or cooldown
    # — so traffic-jam speed drops do not pollute the trigger-tuning
    # REM_ENTRY/WAIT distribution.
    self.drive_to_pre_lane_change()
    self.update(car=make_car_state(v_ego_kph=20.0))
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT slow" in self.helper.desireLog
    assert "REM_ENTRY=15" in self.helper.desireLog
    assert not self.helper._atc_pre_active
    self.run(25, car=make_car_state(v_ego_kph=20.0))
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0

  def test_kill_switch_timeout_retries_immediately(self):
    # Kill switch (AtcRetryDisabled): with the retry control off, a
    # timeout is only logged — no count, no cooldown, no cap, no
    # give-up latch, no blinker suppression, no driver-cancel retry ban.
    # The behaviour is the pre-retry-control one: a retry starts
    # immediately after a timeout. The switch is set directly (the real
    # Params read is stubbed out in this harness).
    self.helper._atc_retry_disabled = True
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.lane_change_state == OFF
    # Logged, but not counted.
    assert "ATC_END TIMEOUT" in self.helper.desireLog
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0
    assert self.helper.atc_failure_reason == ""
    assert self.helper.atc_lane_change_allowed
    # Cycle the request (off -> on) and a new attempt starts at once —
    # no 5 s cooldown to wait out.
    self.carrot_man.atcType = "none"
    self.update()
    self.carrot_man.atcType = "fork right"
    self.run(5)
    assert self.helper.lane_change_state == STARTING
    assert self.helper.atc_retry_count == 0

  def test_kill_switch_driver_cancel_does_not_ban_retry(self):
    # Kill switch: a driver cancel is only logged, it does not ban the
    # retry for this guidance (the ban is new with the retry control).
    self.helper._atc_retry_disabled = True
    self.drive_to_pre_lane_change()
    self.update(make_car_state(steering_pressed=True, steering_torque=5.0))
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT driver_cancel" in self.helper.desireLog
    assert not self.helper.atc_no_retry_guidance
    assert self.helper.atc_lane_change_allowed

  def test_kill_switch_timeout_clears_attempt_flag(self):
    # Fix 2: _register_atc_failure's early return must still clear the
    # attempt flag. Without it the flag stays True after a timeout, and
    # a later driver change logs a fake ATC_END OK when it completes.
    self.helper._atc_retry_disabled = True
    self.drive_to_starting()
    self.helper.lane_change_timer = 10.5
    self.update()
    assert self.helper.lane_change_state == OFF
    assert not self.helper._atc_attempt_active
    assert self.helper.atc_retry_count == 0
    # The driver does a lane change themselves (right blinker + a
    # confirming torque to open the driver start gate). It completes
    # without logging ATC_END OK: no ATC attempt is in progress.
    self.update(car=make_car_state(right_blinker=True, steering_pressed=True, steering_torque=-5.0))
    was_active = False
    for _ in range(80):
      self.update(car=make_car_state(right_blinker=True, steering_pressed=True, steering_torque=-5.0))
      if self.helper.lane_change_state in (STARTING, FINISHING):
        was_active = True
      if was_active and self.helper.lane_change_state in (PRE, OFF):
        break
    assert was_active
    assert "ATC_END OK " not in self.helper.desireLog
    assert "ATC_END OK_AFTER_RESET" not in self.helper.desireLog

  def test_kill_switch_unregistered_key_stays_on(self):
    # Safety path 1: the key is not in the compiled params table (Python
    # updated, no rebuild): get_bool raises. The switch must stay ON
    # (disabled False) and update() must not die.
    self.helper.params = _StubParams(raise_on_disabled=True)
    del self.helper._update_params_periodic  # use the real one
    self.run(20)  # frame reaches 20: the read runs
    assert self.helper._atc_retry_disabled is False
    self.run(20)  # another read: still False, still alive
    assert self.helper._atc_retry_disabled is False

  def test_kill_switch_reenable_resets_only_on_transition(self):
    # Safety path 2: turning the switch back ON (Disabled True -> False)
    # resets the retry state — but only on that transition frame. Staying
    # ON (False -> False) must NOT reset a stale state.
    params = _StubParams(disabled=True)
    self.helper.params = params
    del self.helper._update_params_periodic  # use the real one
    # Start with the switch OFF and a stale retry state.
    self.helper._atc_retry_disabled = True
    self.helper.atc_retry_count = 2
    self.helper.atc_cooldown_timer = 5.0
    self.helper.atc_no_retry_guidance = True
    self.helper.atc_abandoned = True
    self.helper.atc_failure_reason = "timeout"
    # Turn it back ON: the read frame (frame 20) resets the retry state.
    params.disabled = False
    self.helper.frame = 19
    self.update()
    assert self.helper._atc_retry_disabled is False
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0
    assert self.helper.atc_no_retry_guidance is False
    assert self.helper.atc_abandoned is False
    assert self.helper.atc_failure_reason == ""
    # Staying ON does NOT reset: set a stale state again and run another
    # read frame (frame 40) — the count and cooldown must survive.
    self.helper.atc_retry_count = 1
    self.helper.atc_cooldown_timer = 3.0
    self.helper.frame = 39
    self.update()
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_cooldown_timer > 0.0

  def test_kill_switch_read_only_every_20_frames(self):
    # Safety path 3: the Params read runs only every 20 frames (1 s),
    # not every frame.
    params = _StubParams(disabled=True)
    self.helper.params = params
    del self.helper._update_params_periodic  # use the real one
    for f in range(1, 20):
      self.helper.frame = f
      self.helper._update_params_periodic()
    assert params.disabled_reads == 0
    self.helper.frame = 20
    self.helper._update_params_periodic()
    assert params.disabled_reads == 1
    for f in range(21, 40):
      self.helper.frame = f
      self.helper._update_params_periodic()
    assert params.disabled_reads == 1
    self.helper.frame = 40
    self.helper._update_params_periodic()
    assert params.disabled_reads == 2

  def test_log_pre_exit_other_two_spaced_flickers_do_not_close(self):
    # The "other" close needs 0.5 s continuously off: two short flickers
    # (0.3 s each) spaced apart must NOT add up to 0.6 s and close the
    # wait. The off-duration counter resets when the FSM re-enters
    # preLaneChange.
    self.drive_to_pre_lane_change()
    # First flicker: 6 frames off (0.3 s), then back to preLaneChange.
    for i in range(6):
      self.carrot_man.atcType = "atc right" if i % 2 == 0 else "fork right"
      self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT other" not in self.helper.desireLog
    # Back to preLaneChange: the off duration resets.
    self.update()
    assert self.helper.lane_change_state == PRE
    assert self.helper._atc_pre_active
    assert self.helper._atc_off_duration == 0.0
    # Second flicker: another 6 frames off (0.3 s). Together they are
    # 0.6 s of off time, but split — so "other" must still not fire.
    for i in range(6):
      self.carrot_man.atcType = "atc right" if i % 2 == 0 else "fork right"
      self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_PRE_EXIT other" not in self.helper.desireLog
    assert self.helper._atc_pre_active


class _StubParams:
  """Controllable Params for the kill-switch read path. The harness stubs
  _update_params_periodic out; these tests restore the real one and swap
  in this stub so the read interval, the exception path and the
  re-enable reset can be driven directly."""

  def __init__(self, disabled=False, raise_on_disabled=False):
    self.disabled = disabled
    self.raise_on_disabled = raise_on_disabled
    self.disabled_reads = 0

  def get_bool(self, key):
    if key == "AtcRetryDisabled":
      self.disabled_reads += 1
      if self.raise_on_disabled:
        raise KeyError("AtcRetryDisabled")
      return self.disabled
    return False

  def get_int(self, key):
    return 0

  def get_float(self, key):
    return 0.0


class TestAtcSafety:
  """ATC safety interlocks (4번): curvature, lead distance, low speed,
  mid-change abort. v_ego is 72 km/h (20 m/s) unless stated: the curve
  threshold (3.0 m/s^2) is a max curvature of 0.0075 1/m, i.e. a model
  yaw rate of 0.15 rad/s at a 20 m/s model speed. The lead floor is
  10 m and the TTC threshold is 3.0 s."""

  def setup_method(self):
    self.helper = DesireHelper()
    self.helper._update_params_periodic = lambda: None
    self.helper._process_sides = lambda car, model, radar, **kwargs: None
    self.helper._check_desire_state = lambda model, car, maneuver: None
    self.helper.laneChangeNeedTorque = 0
    self.helper.laneChangeBsd = 0
    self.helper.laneLineCheck = 0
    self.helper._atc_prev_x_dist_to_turn = 300
    configure_side(self.helper.right)
    configure_side(self.helper.left)
    self.carrot_man = SimpleNamespace(
      atcType="fork right",
      xDistToTurn=300,
      carrotCmdIndex=0,
      carrotCmd="",
      carrotArg="",
    )
    self.model = make_model()
    self.radar = make_radar()

  def update(self, car=None, lateral_active=True, lane_change_prob=0.0,
             model=None, radar=None):
    self.helper.update(
      car or make_car_state(),
      model if model is not None else self.model,
      lateral_active,
      lane_change_prob,
      self.carrot_man,
      radar if radar is not None else self.radar,
    )

  def run(self, n, **kwargs):
    for _ in range(n):
      self.update(**kwargs)

  def drive_to_pre_lane_change(self):
    self.update()
    self.update()
    assert self.helper.lane_change_state == PRE

  def drive_to_starting(self):
    self.drive_to_pre_lane_change()
    self.update()
    assert self.helper.lane_change_state == STARTING
    assert self.helper._atc_attempt_active

  def test_sharp_curve_blocks_start_and_recovers(self):
    # (4번 a) A sharp curve (yaw 0.3 rad/s -> 6.0 m/s^2) blocks the ATC
    # start: the blinker is suppressed, so the FSM never enters
    # preLaneChange. Once the road straightens, the blinker returns and
    # the same situation starts.
    self.model = make_model(yaw_rate=0.3)
    self.run(5)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 0
    self.model = make_model(yaw_rate=0.0)
    self.run(5)
    assert self.helper.lane_change_state == STARTING
    assert self.helper._atc_attempt_active

  def test_curve_just_below_threshold_starts(self):
    # (4번 a) yaw 0.14 rad/s -> 2.8 m/s^2, under the 3.0 threshold.
    self.model = make_model(yaw_rate=0.14)
    self.drive_to_starting()

  def test_curve_just_above_threshold_blocks(self):
    # (4번 a) yaw 0.16 rad/s -> 3.2 m/s^2, over the 3.0 threshold.
    self.model = make_model(yaw_rate=0.16)
    self.run(5)
    assert self.helper.lane_change_state == OFF

  def test_close_lead_blocks_start_and_recovers(self):
    # (4번 c) A lead 8 m ahead (under the 10 m floor) blocks the start;
    # at 12 m with the same speed it starts.
    self.radar = make_radar(lead_dist=8.0, lead_kph=72.0)
    self.run(5)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_retry_count == 0
    self.radar = make_radar(lead_dist=12.0, lead_kph=72.0)
    self.run(5)
    assert self.helper.lane_change_state == STARTING

  def test_closing_lead_blocks_start(self):
    # (4번 c) A lead 25 m ahead closing at 10 m/s (TTC 2.5 s < 3.0 s)
    # blocks the start; at 40 m (TTC 4.0 s) it starts.
    self.radar = make_radar(lead_dist=25.0, lead_kph=36.0)
    self.run(5)
    assert self.helper.lane_change_state == OFF
    self.radar = make_radar(lead_dist=40.0, lead_kph=36.0)
    self.run(5)
    assert self.helper.lane_change_state == STARTING

  def test_lead_pulling_away_does_not_block(self):
    # (4번 c) A lead 12 m ahead but faster than ego (pulling away):
    # the floor is satisfied and the TTC is negative, so it starts.
    self.radar = make_radar(lead_dist=12.0, lead_kph=90.0)
    self.drive_to_starting()

  def test_low_speed_does_not_start(self):
    # (4번 b) The 30 km/h lane-change minimum is already enforced by
    # the FSM: at 20 km/h an ATC request never enters preLaneChange.
    self.run(5, car=make_car_state(v_ego_kph=20.0))
    assert self.helper.lane_change_state == OFF

  def test_abort_before_crossing_on_curve(self):
    # (4번 d) A sharp curve appearing mid-change aborts it before the
    # centre crossed the line: log-only ABORT safety, no count, no
    # cooldown, and the attempt flag is cleared.
    self.drive_to_starting()
    self.model = make_model(yaw_rate=0.3)
    self.update()
    assert self.helper.lane_change_state == OFF
    assert "ATC_END ABORT safety" in self.helper.desireLog
    assert self.helper.atc_retry_count == 0
    assert self.helper.atc_cooldown_timer == 0.0
    assert not self.helper._atc_attempt_active
    # It waits (blinker suppressed) instead of restarting into the curve.
    self.run(5)
    assert self.helper.lane_change_state == OFF

  def test_no_abort_after_crossing(self):
    # (4번 d) Once the centre crossed the line, a sharp curve must NOT
    # abort the change: completing is safer than returning. The
    # crossing is simulated by the right line closing in (1.8 -> 0.5 m)
    # and then jumping out (2.2 m).
    self.drive_to_starting()
    self.model = make_model(right_line_y=1.8)
    self.update()
    self.model = make_model(right_line_y=0.5)
    self.update()
    self.model = make_model(right_line_y=2.2)
    self.update()
    assert self.helper.crossing.since >= 0.0
    self.model = make_model(yaw_rate=0.3, right_line_y=2.2)
    self.run(5)
    assert self.helper.lane_change_state in (STARTING, FINISHING)
    assert self.helper._atc_attempt_active

  def test_driver_change_not_blocked_by_safety(self):
    # (4번) The safety gate is ATC-only: a driver blinker starts the
    # change on a sharp curve (the driver is explicitly confirming).
    self.model = make_model(yaw_rate=0.3)
    self.update(make_car_state(right_blinker=True))
    self.update(make_car_state(right_blinker=True))
    assert self.helper.lane_change_state == STARTING
    assert not self.helper._atc_attempt_active

  def test_remote_change_not_blocked_by_safety(self):
    # (4번) Same for a Bluetooth remote request: the count branch is
    # not an ATC auto start, so a sharp curve does not block it.
    self.model = make_model(yaw_rate=0.3)
    self.carrot_man.atcType = "none"
    self.helper.right.lane_change_available_geom = True
    self.helper.bluetooth_commands = SimpleNamespace(
        read=lambda allowed: 'laneRight' if allowed else None)
    self.run(3)
    assert self.helper.lane_change_state == STARTING
    assert not self.helper._atc_attempt_active

  def test_kill_switch_does_not_disable_safety(self):
    # (4번) The retry kill switch only disables the retry control:
    # with it on, a sharp curve still blocks the ATC start, and a
    # straight road still starts.
    self.helper._atc_retry_disabled = True
    self.model = make_model(yaw_rate=0.3)
    self.run(5)
    assert self.helper.lane_change_state == OFF
    self.model = make_model(yaw_rate=0.0)
    self.run(5)
    assert self.helper.lane_change_state == STARTING

  def test_safety_wait_logs_pre_exit_safety(self):
    # (4번) A wait ended by the safety gate logs PRE_EXIT safety (not
    # "other"), so safety-ended waits stay out of the trigger-tuning
    # REM_ENTRY/WAIT distribution.
    self.drive_to_pre_lane_change()
    self.model = make_model(yaw_rate=0.3)
    self.update()
    assert "ATC_PRE_EXIT safety" in self.helper.desireLog
    assert self.helper.atc_retry_count == 0
