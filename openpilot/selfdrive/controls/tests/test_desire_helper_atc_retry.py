"""ATC auto lane-change retry control (3번: 실패/재시도).

Cooldown 5 s (failure only), at most 2 retries per guidance, no auto retry
after a driver cancel. DT_MDL is 0.05 s, so 1 s settle = 20 frames and
5 s cooldown = 100 frames.
"""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

OFF = log.LaneChangeState.off
PRE = log.LaneChangeState.preLaneChange
STARTING = log.LaneChangeState.laneChangeStarting
FINISHING = log.LaneChangeState.laneChangeFinishing


def make_car_state(right_blinker=False, left_blinker=False, v_ego_kph=72.0,
                   steering_pressed=False, steering_torque=0.0):
  return SimpleNamespace(
    canValid=True,
    leftBlinker=left_blinker,
    rightBlinker=right_blinker,
    vEgo=v_ego_kph / 3.6,
    aEgo=0.0,
    trailerConnected=False,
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

  def force_window_closed_failure(self):
    """(b): preLaneChange -> off with the request still live (here via a
    1-frame lateral drop), then 1 s settle with the request live."""
    self.update(lateral_active=False)
    assert self.helper.lane_change_state == OFF
    self.run(25)
    assert self.helper.atc_retry_count >= 1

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

  def test_window_closed_counts_after_settle(self):
    self.drive_to_pre_lane_change()
    self.force_window_closed_failure()
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "window_closed"
    assert self.helper.atc_cooldown_timer > 0.0

  def test_one_frame_flicker_does_not_count(self):
    self.drive_to_pre_lane_change()
    self.update(lateral_active=False)
    assert self.helper.lane_change_state == OFF
    # Back in preLaneChange before the 1 s settle: pending is dropped.
    self.helper.lane_change_state = PRE
    self.run(25)
    assert self.helper.atc_retry_count == 0
    assert not self.helper._atc_off_pending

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

  def test_latch_frame_off_does_not_create_window_closed_candidate(self):
    # The latch frame: remaining time drops below 8 s AND the FSM drops to
    # off in the same update (here via a lateral drop). The blinker is
    # still on that frame (suppression lags one frame), so without the
    # allowed guard a (b) candidate would be created here. The guard must
    # exclude it: no candidate right after the frame, and no count after
    # the 1 s settle.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    assert self.helper.lane_change_state == PRE
    self.carrot_man.xDistToTurn = 100
    self.update(lateral_active=False)
    assert self.helper.lane_change_state == OFF
    assert self.helper.atc_abandoned
    assert not self.helper._atc_off_pending
    # Restore lateral and run past the 1 s settle: still no count.
    self.run(25)
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"

  def test_torque_hold_then_release_does_not_count_window_closed(self):
    # Second path the guard blocks: latch on, driver holding a confirming
    # torque so the blinker stays on (no suppression) while the FSM waits
    # in preLaneChange. A lateral drop puts the FSM off with the blinker
    # still on; holding the torque past the 1 s settle must not count, and
    # releasing the torque (suppression fires, FSM stays off) must not
    # count either.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    self.carrot_man.xDistToTurn = 100
    # Confirming torque (right change: torque < 0): latch sets, blinker
    # stays on, FSM waits in PRE — the start gate is closed (no geometry
    # in this config), so the torque does not start the change.
    self.update(car=make_car_state(steering_pressed=True, steering_torque=-5.0))
    assert self.helper.atc_abandoned
    assert self.helper.lane_change_state == PRE
    # Lateral drop while holding torque: FSM off, blinker still on.
    self.update(car=make_car_state(steering_pressed=True, steering_torque=-5.0), lateral_active=False)
    assert self.helper.lane_change_state == OFF
    # Keep holding past the 1 s settle: no (b) count.
    self.run(25, car=make_car_state(steering_pressed=True, steering_torque=-5.0))
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"
    # Release the torque: suppression fires, FSM stays off. Still no count.
    self.run(25)
    assert self.helper.atc_retry_count == 1
    assert self.helper.atc_failure_reason == "timeout"

  def test_suppressed_wait_does_not_count_window_closed(self):
    # Count=1 after a timeout, waiting in preLaneChange; the remaining time
    # drops below 8 s -> the latch sets, the blinker is suppressed and the
    # FSM drops to off. That off must NOT count as a window_closed failure:
    # count stays 1, the failure reason stays "timeout" (the latch does not
    # overwrite it), and the give-up shows in the AB flag.
    self.helper.atc_retry_count = 1
    self.helper.atc_failure_reason = "timeout"
    self.drive_to_pre_lane_change()  # xDist 300: 15 s left, no latch
    assert self.helper.lane_change_state == PRE
    self.carrot_man.xDistToTurn = 100
    self.run(30)  # past the 1 s settle: a (b) count would show here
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
