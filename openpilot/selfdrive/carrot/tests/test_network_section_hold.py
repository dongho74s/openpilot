"""Section hold for the phone navigation JSON (network source).

00000055--211573c949--7 (Bolt EUV, 2026-12-07): 22 s into a 2.1 km section the car entered a
tunnel, the phone lost its position, and 8 s later TMAP stopped sending the section block
(nSdiBlockType 2) while it kept counting the end camera down as a plain fixed camera
(nSdiType 1, 1768 m). The 49 km/h section cap vanished and the car accelerated to its 70 km/h
set speed until the driver lowered it.
"""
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
  serv.position_source = 'phone'
  clock = [100.0]
  serv.section_clock = lambda: clock[0]
  return serv, sm, pm, sent, clock


def step(serv, sm, pm, sent, clock, t, travelled, packet=None, position='none'):
  clock[0] = t
  serv.position_source = position
  if packet is not None:
    serv.update(packet)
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
  assert serv._network_section_speed(0, True, True) == 250
  serv.xSpdLimit, serv.xSpdDist = 50, 2000
  serv._network_section_last = (50, 2000)
  assert serv._network_section_speed(10, False, True) == 250
  assert serv.network_section_hold is None


def test_safety_factor_is_applied_once(monkeypatch):
  serv, sm, pm, sent, clock = start_section(monkeypatch, limit=40, AutoNaviSpeedSafetyFactor=110)
  result = step(serv, sm, pm, sent, clock, 101, 13, tmap(2085, limit=40, block=-1))
  assert (result.desiredSource, result.desiredSpeed) == ('section', 44)


def test_constants_shared_with_the_navdy_hold():
  assert carrot_serv.SECTION_HOLD_MIN_DISTANCE_M == 50.0 and carrot_serv.SECTION_HOLD_RELEASE_S == 3.0
