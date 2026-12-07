"""Section hold for the phone navigation JSON (network source).

00000055--211573c949--7 (Bolt EUV, 2026-12-07): 22 s into a 2.1 km section the car entered a
tunnel, the phone lost its position, and 8 s later TMAP stopped sending the section block
(nSdiBlockType 2) while it kept counting the end camera down as a plain fixed camera
(nSdiType 1, 1768 m). The 49 km/h section cap vanished and the car accelerated to its 70 km/h
set speed until the driver lowered it.
"""
import time

import pytest

from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.carrot_serv import NAVI_SOURCE_NAVDY, NAVI_SOURCE_NETWORK
from openpilot.selfdrive.carrot.tests.test_deceleration_candidates import make_serv, publish


def tmap(distance, block=2, limit=50, sdi_type=1):
  """One legacy TMAP JSON packet: a section (block 2/3) or the bare end camera (block -1)."""
  in_section = block in (2, 3)
  return {
    "nRoadLimitSpeed": 50, "nSdiType": sdi_type, "nSdiSpeedLimit": limit, "nSdiSection": 0,
    "nSdiDist": distance, "nSdiBlockType": block, "nSdiBlockSpeed": limit if in_section else 0,
    "nSdiBlockDist": distance if in_section else 0, "nSdiPlusType": -1, "roadcate": 6,
  }


def setup(monkeypatch, **settings):
  serv, sm, pm, sent = make_serv(monkeypatch, **settings)
  serv.navi_source = NAVI_SOURCE_NETWORK
  serv.external_navigation_active = True
  clock = [100.0]
  serv.section_clock = lambda: clock[0]
  return serv, sm, pm, sent, clock


def step(serv, sm, pm, sent, clock, t, travelled, packet=None, position='none'):
  """position: the GPSSources entry with a fresh fix this frame ('none': no fix at all)."""
  clock[0] = t
  if packet is not None:
    serv.update(packet)
  sources = serv._gps_sources()  # after the packet: a packet without vpPosPointLat drops external_navi
  for name in ('phone', 'device', 'vehicle', 'external_navi'):
    sources.remove(name)
  if position != 'none':
    sources.put(position, 37.5, 127.0, None, 10.0, time.monotonic())
  sm['selfdriveState'].distanceTraveled = travelled
  return publish(serv, sm, pm, sent)


def start_section(monkeypatch, distance=2098, limit=50, **settings):
  serv, sm, pm, sent, clock = setup(monkeypatch, **settings)
  result = step(serv, sm, pm, sent, clock, 100.0, 0.0, tmap(distance, limit=limit), position='phone')
  factor = settings.get('AutoNaviSpeedSafetyFactor', 100) / 100
  assert (result.desiredSource, result.desiredSpeed, result.xSpdType) == ('section', int(limit * factor), 4)
  return serv, sm, pm, sent, clock


def test_tunnel_dropout_keeps_section_cap_until_the_end_camera(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  # Position lost, section still reported (the 8 s before TMAP dropped the block). Each packet
  # carries the distance at the previous frame; the frame's own motion is subtracted on top.
  for i in range(1, 9):
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, tmap(2098 - (i - 1) * 13))
    assert (result.desiredSource, result.desiredSpeed) == ('section', 50)
  assert serv.network_section_hold is None
  # TMAP drops the block and reports the same end camera as a fixed camera.
  for i in range(9, 160):
    travelled = i * 13.0
    result = step(serv, sm, pm, sent, clock, 100 + i, travelled, tmap(int(2098 - travelled + 13), block=-1))
    assert (result.desiredSource, result.desiredSpeed, result.xSpdType) == ('section', 50, 4)
    assert result.xSpdDist == int(2098 - travelled)
    assert any(c.source == 'section' for c in result.decelerationCandidates)
  # Ego motion consumes the remaining distance; the hold then ends by itself.
  result = step(serv, sm, pm, sent, clock, 270, 2098 + 1, tmap(0, block=-1))
  assert serv.network_section_hold is None and result.desiredSource != 'section'


def test_hold_survives_silent_packets_and_is_not_lifted_by_the_accelerator(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13.0, tmap(2085, block=-1))
  sm['carState'].gasPressed = True
  for i in range(2, 30):  # no new packet: the last one keeps its decremented distance
    result = step(serv, sm, pm, sent, clock, 101 + i * .1, 13.0 + i)
    assert (result.desiredSource, result.desiredSpeed) == ('section', 50)


def test_location_backed_absence_releases_after_confirmation(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  assert serv.network_section_hold is not None
  sources = []
  for i in range(12):  # a fix is back and TMAP still sends no section
    t = 102 + i * .5
    sources.append(step(serv, sm, pm, sent, clock, t, 26 + i * 6, tmap(int(2072 - i * 6), block=-1),
                        position='phone').desiredSource)
  held = [s for s in sources if s == 'section']
  assert sources[:len(held)] == held and 6 <= len(held) <= 8 and sources[-1] != 'section'
  assert serv.network_section_hold is None


def test_a_fix_lost_again_restarts_the_confirmation(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  for i in range(40):  # the fix flickers every 2 s: never 3 s in a row
    position = 'phone' if (i // 4) % 2 == 0 else 'none'
    result = step(serv, sm, pm, sent, clock, 102 + i * .5, 13 + i * 6, tmap(int(2085 - i * 6), block=-1), position)
    assert result.desiredSource == 'section'


def test_no_position_keeps_hold_for_a_long_tunnel(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, distance=5000)
  for i in range(1, 300):
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 15.0, tmap(int(5000 - i * 15), block=-1))
    assert (result.desiredSource, result.desiredSpeed) == ('section', 50)


def test_fresh_section_takes_over_an_active_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  result = step(serv, sm, pm, sent, clock, 102, 13, tmap(900, limit=70))
  assert (result.desiredSource, result.desiredSpeed, result.xSpdDist) == ('section', 70, 900)
  assert serv.network_section_hold is None


@pytest.mark.parametrize('distance', [20, 50])
def test_section_lost_near_its_end_is_not_held(monkeypatch, distance):
  serv, sm, pm, sent, clock = start_section(monkeypatch, distance=distance)
  result = step(serv, sm, pm, sent, clock, 101, 0, tmap(0, block=-1, sdi_type=-1, limit=0))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_hold_time_bound(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, distance=1000)
  assert step(serv, sm, pm, sent, clock, 101, 0, tmap(1000, block=-1)).desiredSource == 'section'
  bound = serv.network_section_hold[2]
  assert bound == pytest.approx(101 + 1000 / (30 / 3.6) * 1.5 + 60)
  assert step(serv, sm, pm, sent, clock, bound - .1, 0, tmap(1000, block=-1)).desiredSource == 'section'
  assert step(serv, sm, pm, sent, clock, bound + .1, 0, tmap(1000, block=-1)).desiredSource != 'section'


def test_navigation_data_gone_releases_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  sources = [step(serv, sm, pm, sent, clock, 101 + i * .05, 13 + i * .5).desiredSource for i in range(1, 120)]
  assert sources[0] == 'section' and sources[-1] != 'section'
  assert serv.network_section_hold is None


def test_external_navigation_off_releases_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  serv.external_navigation_active = False
  assert step(serv, sm, pm, sent, clock, 102, 26).desiredSource != 'section'
  assert serv.network_section_hold is None


def test_speed_control_off_holds_nothing(monkeypatch):
  serv, sm, pm, sent, clock = setup(monkeypatch, AutoNaviSpeedCtrlMode=0)
  step(serv, sm, pm, sent, clock, 100, 0, tmap(2098), position='phone')
  result = step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_navdy_source_does_not_use_the_network_hold(monkeypatch):
  serv, sm, pm, sent, clock = setup(monkeypatch)
  serv.navi_source = NAVI_SOURCE_NAVDY
  serv.network_section_report = (1, (1, 50, 2000))
  assert serv._network_section_speed(0, True, True) == 250
  assert serv._network_section_speed(10, False, True) == 250
  assert serv.network_section_hold is None


def test_safety_factor_is_applied_once(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, limit=40, AutoNaviSpeedSafetyFactor=110)
  result = step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, limit=40, block=-1))
  assert (result.desiredSource, result.desiredSpeed) == ('section', 44)


def test_constants_shared_with_the_navdy_hold():
  assert carrot_serv.SECTION_HOLD_MIN_DISTANCE_M == 50.0 and carrot_serv.SECTION_HOLD_RELEASE_S == 3.0


@pytest.mark.parametrize('position', ['vehicle', 'external_navi'])
def test_dead_reckoned_positions_do_not_release_the_hold(monkeypatch, position):
  # The Hyundai head-unit position and TMAP's matched position keep moving inside a tunnel.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  for i in range(40):
    result = step(serv, sm, pm, sent, clock, 102 + i * .5, 13 + i * 6, tmap(int(2085 - i * 6), block=-1), position)
    assert (result.desiredSource, result.desiredSpeed) == ('section', 50)


def test_comma_gps_fix_releases_like_the_phone_fix(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  sources = [step(serv, sm, pm, sent, clock, 102 + i * .5, 26 + i * 6, tmap(int(2072 - i * 6), block=-1),
                  'device').desiredSource for i in range(12)]
  assert sources[0] == 'section' and sources[-1] != 'section' and serv.network_section_hold is None


def test_section_end_reported_at_zero_is_not_held(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, distance=120)
  result = step(serv, sm, pm, sent, clock, 101, 1, tmap(0, block=3))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_section_end_reported_at_zero_releases_an_active_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  result = step(serv, sm, pm, sent, clock, 102, 26, tmap(0, block=3))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_off_route_and_a_new_navigation_session_release_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  serv.carrot_navi_off_route = True
  assert step(serv, sm, pm, sent, clock, 102, 26).desiredSource != 'section'
  assert serv.network_section_hold is None

  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  serv._reset_carrot_navi_sequences('session-b')
  assert serv.network_section_hold is None
  assert step(serv, sm, pm, sent, clock, 102, 26).desiredSource != 'section'


def test_waze_alone_does_not_keep_the_tmap_hold_alive(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  sources = []
  for i in range(1, 120):  # TMAP silent, Waze still sends its road name
    serv.update_kisa({'kisawazeroadname': 'tunnel'})
    sources.append(step(serv, sm, pm, sent, clock, 101 + i * .05, 13 + i * .5).desiredSource)
  assert sources[0] == 'section' and sources[-1] != 'section'
  assert serv.network_section_hold is None


def test_a_section_packet_landing_mid_frame_waits_for_the_next_frame(monkeypatch):
  # The receiver thread can apply a packet after sdi_speed was computed for the frame.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  navdy_section_speed = serv._navdy_section_speed

  def receiver_lands(delta_dist):
    serv._navdy_section_speed = navdy_section_speed
    serv.update(tmap(900, limit=70))
    return navdy_section_speed(delta_dist)

  serv._navdy_section_speed = receiver_lands
  result = step(serv, sm, pm, sent, clock, 102, 26)
  assert (result.desiredSource, result.desiredSpeed) == ('section', 70)  # never uncapped
  result = step(serv, sm, pm, sent, clock, 103, 26)
  assert (result.desiredSource, result.desiredSpeed, result.xSpdDist) == ('section', 70, 900)
  assert serv.network_section_hold is None  # the live section owns the cap again


def test_a_section_packet_missing_its_distance_is_not_an_end(monkeypatch):
  # A block 2 packet whose nSdiBlockDist is missing parses to 0 m; only the end block (3) ends it.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  packet = tmap(2085)
  del packet['nSdiBlockDist']
  result = step(serv, sm, pm, sent, clock, 101, 13, packet)
  assert (result.desiredSource, result.desiredSpeed) == ('section', 50)
  assert serv.network_section_hold is not None


def test_7714_navigation_keeps_its_previous_behaviour(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.carrot_navi_active = True
  result = step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_a_camera_packet_landing_mid_frame_keeps_the_new_section_cap(monkeypatch):
  # The frame read a fresh 70 km/h section; a camera packet lands while sdi_speed is computed.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  serv.update(tmap(900, limit=70))
  calculate_current_speed = serv.calculate_current_speed

  def receiver_lands(*args):
    serv.calculate_current_speed = calculate_current_speed
    serv.update(tmap(400, block=-1, limit=90))
    return calculate_current_speed(*args)

  serv.calculate_current_speed = receiver_lands
  result = step(serv, sm, pm, sent, clock, 102, 26)
  assert result.desiredSpeed == 70


def test_an_end_block_without_its_distance_is_not_an_end(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  packet = tmap(1800, block=3)
  del packet['nSdiBlockDist']
  result = step(serv, sm, pm, sent, clock, 101, 13, packet)
  assert (result.desiredSource, result.desiredSpeed) == ('section', 50)


def test_an_end_block_at_zero_without_a_speed_limit_still_ends_the_hold(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  result = step(serv, sm, pm, sent, clock, 102, 26, tmap(0, block=3, limit=0))
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_a_control_frame_inside_the_end_packet_does_not_lose_the_end(monkeypatch):
  # The receiver thread is between parsing the end packet and applying its SDI when a frame runs.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  update_tbt = serv._update_tbt
  mid = []

  def frame_runs(*args):
    serv._update_tbt = update_tbt
    clock[0] = 101.5
    mid.append(publish(serv, sm, pm, sent))
    return update_tbt(*args)

  serv._update_tbt = frame_runs
  serv.update(tmap(0, block=3))
  assert mid  # that frame ran inside the packet
  result = step(serv, sm, pm, sent, clock, 102, 26)
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_an_end_packet_landing_mid_frame_ends_the_hold_next_frame(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  hook = serv._vehicle_speed_camera_enabled

  def receiver_lands(*args):
    serv._vehicle_speed_camera_enabled = hook
    serv.update(tmap(0, block=3))
    return hook(*args)

  serv._vehicle_speed_camera_enabled = receiver_lands
  step(serv, sm, pm, sent, clock, 102, 26)
  assert serv._vehicle_speed_camera_enabled == hook  # the packet landed inside that frame
  result = step(serv, sm, pm, sent, clock, 103, 39)
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_an_end_packet_landing_after_the_live_section_was_read_is_not_lost(monkeypatch):
  # The frame already read the live section when the end packet lands; the next frame must end it.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  calculate_current_speed = serv.calculate_current_speed

  def receiver_lands(*args):
    serv.calculate_current_speed = calculate_current_speed
    serv.update(tmap(0, block=3))
    return calculate_current_speed(*args)

  serv.calculate_current_speed = receiver_lands
  assert step(serv, sm, pm, sent, clock, 101, 13).desiredSource == 'section'
  assert serv.calculate_current_speed == calculate_current_speed
  result = step(serv, sm, pm, sent, clock, 102, 26)
  assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_an_end_overwritten_by_the_distance_decrement_is_not_held_again(monkeypatch):
  # update_navi decrements xSpdDist in place; an end packet landing in between can be overwritten,
  # leaving the ended section with its old distance until the next packet.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.update(tmap(0, block=3))
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 4, 50, 2097  # the lost update
  for i in range(20):  # about 1 s of frames until TMAP's next packet replaces it
    step(serv, sm, pm, sent, clock, 100 + i * .05, i * .7)
  for i in range(2, 60):
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, tmap(int(2098 - i * 13), block=-1))
    assert result.desiredSource != 'section'
  assert serv.network_section_hold is None


def test_the_next_reported_section_is_held_again_after_an_end(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 0, tmap(0, block=3))
  assert step(serv, sm, pm, sent, clock, 102, 0, tmap(900, limit=70)).desiredSpeed == 70
  result = step(serv, sm, pm, sent, clock, 103, 13, tmap(900, block=-1))
  assert (result.desiredSource, result.desiredSpeed) == ('section', 70)


def test_a_packet_that_is_no_section_does_not_clear_the_end(monkeypatch):
  # A block 2 packet with a distance but no speed limit is not a section. A frame that runs while
  # it is parsed still sees the ended section's leftover state and must not keep it.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.update(tmap(0, block=3))
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 4, 50, 2097  # the lost update
  step(serv, sm, pm, sent, clock, 100.05, .7)
  update_tbt = serv._update_tbt

  def frame_runs(*args):
    serv._update_tbt = update_tbt
    clock[0] = 100.1
    publish(serv, sm, pm, sent)
    return update_tbt(*args)

  serv._update_tbt = frame_runs
  serv.update(tmap(500, limit=0))
  for i in range(2, 40):
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, tmap(int(2098 - i * 13), block=-1))
    assert result.desiredSource != 'section'
  assert serv.network_section_hold is None


def test_an_end_and_a_section_consumed_within_one_frame_do_not_revive_the_old_section(monkeypatch):
  # Between two frames TMAP ends the section and reports a new one 1 m long; the frame then moves 2 m.
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.update(tmap(0, block=3))
  serv.update(tmap(1))
  for i in range(1, 40):
    result = step(serv, sm, pm, sent, clock, 100 + i, 2 + (i - 1) * 13.0,
                  tmap(int(2098 - i * 13), block=-1) if i > 1 else None)
    assert result.desiredSource != 'section'
  assert serv.network_section_hold is None


def test_an_end_followed_by_another_packet_within_one_frame_still_ends(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.update(tmap(0, block=3))
  serv.update(tmap(2080, block=-1))
  for i in range(1, 40):
    result = step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, tmap(int(2098 - i * 13), block=-1))
    assert result.desiredSource != 'section'
  assert serv.network_section_hold is None


def test_a_live_section_clears_a_hold_so_a_later_dropout_starts_from_its_own_distance(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  assert serv.network_section_hold is not None
  for i in range(2, 12):  # the section is reported again for a while
    step(serv, sm, pm, sent, clock, 100 + i, i * 13.0, tmap(int(2098 - (i - 1) * 13)))
    assert serv.network_section_hold is None
  result = step(serv, sm, pm, sent, clock, 112, 12 * 13.0, tmap(int(2098 - 11 * 13), block=-1))
  assert (result.desiredSource, result.xSpdDist) == ('section', 2098 - 12 * 13)


def test_a_section_is_not_revived_after_the_navigation_data_expired(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  assert step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1)).desiredSource == 'section'
  for i in range(1, 120):  # TMAP silent until its data expires
    step(serv, sm, pm, sent, clock, 101 + i * .05, 13 + i * .5)
  assert serv.network_section_hold is None
  for i in range(1, 40):  # it comes back with destination packets only
    serv.update({'goalPosX': 127.0, 'goalPosY': 37.5, 'szGoalName': 'home'})
    result = step(serv, sm, pm, sent, clock, 110 + i * .05, 80 + i * .5)
    assert result.desiredSource != 'section'


def test_a_released_hold_is_not_started_again_from_the_same_report(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, distance=1000)
  assert step(serv, sm, pm, sent, clock, 101, 0, tmap(1000, block=-1)).desiredSource == 'section'
  bound = serv.network_section_hold[2]
  for i in range(10):
    result = step(serv, sm, pm, sent, clock, bound + .1 + i * .05, 0)
    assert result.desiredSource != 'section' and serv.network_section_hold is None


def test_end_then_a_new_section_then_a_plain_packet_within_one_frame_holds_the_new_one(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  serv.update(tmap(0, block=3))
  serv.update(tmap(900, limit=70))
  serv.update(tmap(880, block=-1))
  result = step(serv, sm, pm, sent, clock, 101, 13)
  assert (result.desiredSource, result.desiredSpeed, result.xSpdDist) == ('section', 70, 900 - 13)


def test_a_section_landing_mid_frame_can_still_be_held_when_it_drops_a_second_later(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch)
  step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, block=-1))
  navdy_section_speed = serv._navdy_section_speed

  def receiver_lands(delta_dist):
    serv._navdy_section_speed = navdy_section_speed
    serv.update(tmap(900, limit=70))
    return navdy_section_speed(delta_dist)

  serv._navdy_section_speed = receiver_lands
  assert step(serv, sm, pm, sent, clock, 102, 26).desiredSpeed == 70  # a hold of the new section
  assert step(serv, sm, pm, sent, clock, 102.05, 27).desiredSpeed == 70  # live: the hold steps aside
  assert serv.network_section_hold is None
  for i in range(1, 20):
    result = step(serv, sm, pm, sent, clock, 102.05 + i * .05, 27 + i, tmap(870, block=-1) if i == 19 else None)
  assert (result.desiredSource, result.desiredSpeed) == ('section', 70)
  assert result.xSpdDist == 900 - (46 - 13)  # counted from before the frame it landed in


def test_naver_style_packets_are_held_until_the_distance_is_used(monkeypatch):
  # The no-Navdy Naver export (legacy 7713) sends SDI 4 + block 2 while its section is active and no
  # SDI at all (-1) once it is not; it never sends the end block 3.
  serv, sm, pm, sent, clock = setup(monkeypatch)
  result = step(serv, sm, pm, sent, clock, 100, 0, tmap(600, sdi_type=4), position='phone')
  assert (result.desiredSource, result.desiredSpeed) == ('section', 50)
  for i in range(1, 60):
    travelled = i * 13.0
    result = step(serv, sm, pm, sent, clock, 100 + i, travelled, tmap(0, block=-1, sdi_type=-1, limit=0))
    if travelled < 600:
      assert (result.desiredSource, result.desiredSpeed) == ('section', 50)
  assert result.desiredSource != 'section' and serv.network_section_hold is None
