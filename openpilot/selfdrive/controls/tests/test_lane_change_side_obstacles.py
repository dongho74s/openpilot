from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.desire_lib.side_state import SIDE_LEAD_CLOSE_DREL, SIDE_OBJECT_MAX_DPATH, SideState


def lead(d_rel: float, v_rel: float, v_ego: float, d_path: float = 2.0, track_id: int = 1):
  return SimpleNamespace(
    status=True,
    dRel=d_rel,
    vRel=v_rel,
    vLead=v_ego + v_rel,
    dPath=d_path,
    radarTrackId=track_id,
  )


def settle_clear(side: SideState, frames: int = 10):
  for _ in range(frames):
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False)


class TestLaneChangeSideObstacles:
  def test_blocks_closing_side_lead_by_ttc(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(20.0, -10.0, 25.0), False, False)

    assert side.side_object_detected

  def test_allows_side_lead_pulling_away_with_gap(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(20.0, 5.0, 25.0), False, False)

    assert not side.side_object_detected

  def test_blocks_close_side_lead_even_when_pulling_away(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(5.0, 5.0, 25.0), False, False)

    assert side.side_object_detected

  def test_blocks_same_speed_side_lead_within_ten_meters(self):
    # 9 m at 90 km/h is past the old 5 m close zone and the 7.5 m same-speed gap.
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(9.0, 2.0, 25.0), False, False)

    assert side.side_object_detected

  def test_allows_side_lead_pulling_away_beyond_ten_meters(self):
    side = SideState("left")
    settle_clear(side)

    side.update_obstacles(25.0, lead(SIDE_LEAD_CLOSE_DREL + 1.0, 2.0, 25.0), False, False)

    assert not side.side_object_detected

  def test_blocks_side_list_car_radard_did_not_pick(self):
    # radard's leadLeft only takes cars beyond 5 m with |dPath| < 3.5 m; both of these are left out of it.
    no_lead = SimpleNamespace(status=False)
    for d_rel, d_path in ((3.0, 2.6), (7.0, 4.2)):
      side = SideState("left")
      settle_clear(side)

      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(lead(d_rel, 1.0, 25.0, d_path=d_path, track_id=12),))

      assert side.side_object_detected, (d_rel, d_path)

  def test_side_list_car_closing_fast_blocks_by_ttc(self):
    side = SideState("right")
    settle_clear(side)

    closing = lead(20.0, -8.0, 25.0, d_path=-3.8, track_id=37)
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(closing,))

    assert side.side_object_detected

  def test_ignores_side_list_object_two_lanes_over(self):
    side = SideState("left")
    settle_clear(side)

    far_lane = lead(6.0, 0.0, 25.0, d_path=SIDE_OBJECT_MAX_DPATH + 0.5, track_id=12)
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(far_lane,))

    assert not side.side_object_detected

  def test_ignores_side_list_object_without_status(self):
    side = SideState("left")
    settle_clear(side)

    stale = lead(6.0, 0.0, 25.0, d_path=3.0, track_id=12)
    stale.status = False
    side.update_obstacles(25.0, SimpleNamespace(status=False), False, False, radar_objects=(stale,))

    assert not side.side_object_detected

  def test_side_list_block_clears_shortly_after_car_leaves(self):
    side = SideState("left")
    settle_clear(side)
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, False, False, radar_objects=(lead(6.0, 0.0, 25.0, d_path=3.6, track_id=12),))
    assert side.side_object_detected

    # Four more model frames (0.2 s) still blocked, clear on the fifth.
    for _ in range(4):
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=())
      assert side.side_object_detected
    side.update_obstacles(25.0, no_lead, False, False, radar_objects=())
    assert not side.side_object_detected

  def test_receding_close_track_releases_bsd_hold_early(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    released_at = None
    for frame in range(20):
      d_rel = 4.0 + frame * 0.45
      receding = lead(d_rel, 9.0, 25.0, track_id=1661)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding,))
      if side.bsd_hold_counter == 0 and released_at is None:
        released_at = d_rel
        assert not side.side_object_detected

    # Released as soon as the car is past the 10 m close zone, well before the 2 s hold would run out.
    assert released_at is not None
    assert SIDE_LEAD_CLOSE_DREL < released_at < SIDE_LEAD_CLOSE_DREL + 0.5

  def test_receding_release_keeps_decay_of_car_that_just_left(self):
    # A different car seen until the frame before the BSD release keeps its usual decay (Codex review 2026-12-03).
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    released_frame = None
    for frame in range(19):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, d_path=4.2, track_id=1661)
      closing = lead(16.0 - (frame - 9) * 0.25, -5.0, 25.0, d_path=1.9, track_id=12) if 9 <= frame <= 13 else no_lead
      side.update_obstacles(25.0, closing, False, False, radar_objects=(receding,))
      if side.bsd_hold_counter == 0 and released_frame is None:
        released_frame = frame
      if 9 <= frame <= 17:
        assert side.side_object_detected, frame

    assert released_frame == 14
    assert not side.side_object_detected

  def test_receding_release_keeps_other_side_list_car_blocking(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(20):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=1661)
      beside = lead(6.0, 0.0, 25.0, d_path=4.2, track_id=12)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding, beside))

    assert side.side_object_detected

  def test_far_receding_track_does_not_release_bsd_hold(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      far_track = lead(40.0 + frame * 0.5, 5.0, 25.0, track_id=1662)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(far_track,))

    assert side.bsd_hold_counter > 0

  def test_changing_track_ids_do_not_release_bsd_hold(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      transient = lead(4.0 + frame * 0.1, 9.0, 25.0, track_id=1700 + frame)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(transient,))

    assert side.bsd_hold_counter > 0

  def test_other_unsafe_track_prevents_early_release(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      receding = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=1661)
      closing = lead(8.0, -5.0, 25.0, track_id=1777)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(receding, closing))

    assert side.bsd_hold_counter > 0

  def test_front_track_does_not_release_bsd_hold_early(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    for frame in range(10):
      front_track = lead(4.0 + frame * 0.45, 9.0, 25.0, track_id=46)
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(front_track,))

    assert side.bsd_hold_counter > 0

  def test_unsafe_corner_track_blocks_after_bsd_hold_expires(self):
    side = SideState("left")
    no_lead = SimpleNamespace(status=False)
    side.update_obstacles(25.0, no_lead, True, False)

    corner_track = lead(4.0, 0.0, 25.0, track_id=1661)
    for _ in range(45):
      side.update_obstacles(25.0, no_lead, False, False, radar_objects=(corner_track,))

    assert side.bsd_hold_counter == 0
    assert side.side_object_detected


class TestLaneChangeAvailabilityRelease:
  def test_legal_lane_color_releases_available_side(self):
    side = SideState("left")
    side.lane_available = True
    side.compute_lane_change_available(False, False)
    side.commit_last()

    side.compute_lane_change_available(True, False)

    assert side.lane_change_available
    assert side.lane_change_available_released

  def test_appearing_side_lane_releases_availability(self):
    side = SideState("left")
    side.compute_lane_change_available(True, False)
    side.commit_last()

    side.lane_available = True
    side.compute_lane_change_available(True, False)

    assert side.lane_change_available
    assert side.lane_change_available_released
