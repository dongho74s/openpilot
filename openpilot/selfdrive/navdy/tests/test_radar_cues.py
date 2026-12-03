import math
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.navdy import radar_cues as rc
from openpilot.selfdrive.navdy.tests.test_display import model


def lead(ident, distance, y=0.0, *, accel=0.0, d_path=0.0, radar=True, status=True):
  return NS(status=status, radar=radar, radarTrackId=ident, dRel=distance, yRel=y, vRel=0.0, aLeadK=accel, dPath=d_path)


def radar_state(lead_one=None, cut_in=(), center=()):
  return NS(leadOne=lead_one or NS(status=False), leadTwo=NS(status=False), leadsCutIn=list(cut_in), leadsCenter=list(center))


def entry(ident, distance, lateral=0.0, role=0, source='radar'):
  return {'trackId': ident, 'distanceM': distance, 'lateralM': lateral, 'colorRole': role, 'source': source}


def raw(tracks=(), cut_out=None, slot1=None, blocked=False):
  return {'tracks': list(tracks), 'cutOut1': cut_out, 'slot1': slot1, 'blocked': blocked}


def run(cues, vehicles, state, radar=None, *, now=100.0, v_ego=20.0):
  payload = {'navVehicles': vehicles}
  cues.apply(payload, state, radar, model(), now=now, v_ego=v_ego)
  return payload


def by_id(payload):
  return {v['trackId']: v for v in payload['navVehicles']}


def test_a_cutting_in_car_turns_yellow_but_leads_keep_their_colour():
  vehicles = [entry(7, 20.0, 1.5), entry(5, 35.0, 0.0, role=1), entry(8, 22.0, -3.4)]
  out = run(rc.RadarCues(), vehicles, radar_state(lead(5, 35.0), cut_in=[lead(7, 20.0, -1.5), lead(5, 35.0)]))
  assert by_id(out)[7]['colorRole'] == rc.CUT_IN_ROLE
  assert by_id(out)[5]['colorRole'] == 1 and by_id(out)[8]['colorRole'] == 0


def test_cut_in_matches_by_place_when_the_ids_differ():
  out = run(rc.RadarCues(), [entry(900003, 20.5, 1.2, source='vision')], radar_state(cut_in=[lead(7, 20.0, -1.5)]))
  assert out['navVehicles'][0]['colorRole'] == rc.CUT_IN_ROLE
  out = run(rc.RadarCues(), [entry(900003, 30.0, 1.2, source='vision')], radar_state(cut_in=[lead(7, 20.0, -1.5)]))
  assert out['navVehicles'][0]['colorRole'] == 0


@pytest.mark.parametrize("cut_out, slot1, role", [(0.2, 5, 0), (0.18, 5, 1), (0.6, 6, 1), (None, None, 1)])
def test_a_leaving_lead_turns_grey_only_when_the_radar_rates_slot_one_as_cutting_out(cut_out, slot1, role):
  out = run(rc.RadarCues(), [entry(5, 30.0, role=1)], radar_state(lead(5, 30.0)), raw(cut_out=cut_out, slot1=slot1))
  assert out['navVehicles'][0]['colorRole'] == role


def test_the_car_ahead_of_the_lead_shows_brake_lamps_while_it_brakes_hard_and_a_moment_after():
  cues = rc.RadarCues()
  state = radar_state(lead(5, 30.0), center=[lead(5, 30.0), lead(9, 45.0, accel=rc.BRAKE_MPS2 - 0.5)])
  out = run(cues, [entry(5, 30.0, role=1), entry(9, 45.0)], state)
  assert by_id(out)[9].get('brakeLight') is True and 'brakeLight' not in by_id(out)[5]
  calm = radar_state(lead(5, 30.0), center=[lead(5, 30.0), lead(9, 44.0, accel=0.0)])
  assert by_id(run(cues, [entry(9, 44.0)], calm, now=100.0 + rc.BRAKE_HOLD_S - 0.1))[9].get('brakeLight') is True
  assert 'brakeLight' not in by_id(run(cues, [entry(9, 44.0)], calm, now=100.0 + rc.BRAKE_HOLD_S + 0.1))[9]


@pytest.mark.parametrize("ahead", [
  lead(9, 45.0, accel=-4.0, d_path=2.5),     # another lane
  lead(9, 32.0, accel=-4.0),                 # not clear of the lead
  lead(9, 45.0, accel=-4.0, radar=False),    # vision only
  lead(9, 45.0, accel=-1.0),                 # not hard
])
def test_no_brake_lamps_for_other_cars(ahead):
  out = run(rc.RadarCues(), [entry(9, ahead.dRel)], radar_state(lead(5, 30.0), center=[lead(5, 30.0), ahead]))
  assert 'brakeLight' not in out['navVehicles'][0]


def stopped(distance=110.0, lateral=0.3, dyn=2, ident=3):
  return {'id': ident, 'distance': distance, 'lateral': lateral, 'rangeRate': -20.0, 'dyn': dyn, 'slot': 7}


def test_a_stopped_car_beyond_the_road_is_drawn_at_its_end_with_brake_lamps_once_confirmed():
  cues = rc.RadarCues()
  assert run(cues, [], radar_state(), raw([stopped()]))['navVehicles'] == []
  out = run(cues, [entry(5, 30.0, role=1)], radar_state(), raw([stopped()]), now=100.35)
  far = by_id(out)[rc.STOPPED_TRACK_ID_BASE + 3]
  assert far['brakeLight'] and far['distanceM'] == 110.0 and far['kind'] == 'car' and far['colorRole'] == 0
  assert out['navVehicles'][0] is far   # drawn first (farthest)
  # radar loses it: still drawn for the hold, closing in at our speed (20 m/s), then gone
  held = by_id(run(cues, [], radar_state(), raw([]), now=100.85))[rc.STOPPED_TRACK_ID_BASE + 3]
  assert held['distanceM'] == pytest.approx(110.0 - 0.5 * 20.0)
  assert run(cues, [], radar_state(), raw([]), now=100.35 + rc.STOPPED_HOLD_S + 0.05)['navVehicles'] == []


def test_short_radar_gaps_do_not_restart_the_confirmation_but_long_ones_do():
  cues = rc.RadarCues()
  run(cues, [], radar_state(), raw([stopped()]), now=100.0)
  run(cues, [], radar_state(), raw([]), now=100.2)                       # one missed frame
  assert run(cues, [], radar_state(), raw([stopped()]), now=100.35)['navVehicles'] != []
  cues = rc.RadarCues()
  run(cues, [], radar_state(), raw([stopped()]), now=100.0)
  run(cues, [], radar_state(), raw([]), now=100.0 + rc.STOPPED_GAP_S + 0.1)  # unconfirmed and gone too long
  assert run(cues, [], radar_state(), raw([stopped()]), now=100.8)['navVehicles'] == []


def test_a_stopped_car_inside_the_drawn_road_is_drawn_where_it_is():
  cues = rc.RadarCues()
  run(cues, [], radar_state(), raw([stopped(distance=70.0)]))
  far = run(cues, [], radar_state(), raw([stopped(distance=70.0)]), now=100.4)['navVehicles'][0]
  view = rc.navdy_vehicle_view(model(), 70.0, 0.3)
  assert far['distanceM'] == 70.0 and (far['screenX'], far['screenY']) == (view['screenX'], view['screenY'])


def test_an_already_drawn_stopped_car_gets_the_lamps_instead_of_a_second_entry():
  cues = rc.RadarCues()
  run(cues, [entry(900004, 70.5, 0.2, source='vision')], radar_state(), raw([stopped(distance=70.0)]))
  out = run(cues, [entry(900004, 70.5, 0.2, source='vision')], radar_state(), raw([stopped(distance=70.0)]), now=100.4)
  assert len(out['navVehicles']) == 1 and out['navVehicles'][0]['brakeLight'] is True


def test_a_confirmed_stopped_car_is_kept_a_little_wider_than_it_is_started():
  cues = rc.RadarCues()
  run(cues, [], radar_state(), raw([stopped(lateral=1.5)]))
  assert run(cues, [], radar_state(), raw([stopped(lateral=1.5)]), now=100.4)['navVehicles'] != []
  assert run(cues, [], radar_state(), raw([stopped(lateral=2.3)]), now=100.6)['navVehicles'] != []
  fresh = rc.RadarCues()
  run(fresh, [], radar_state(), raw([stopped(lateral=2.3)]))
  assert run(fresh, [], radar_state(), raw([stopped(lateral=2.3)]), now=100.4)['navVehicles'] == []


@pytest.mark.parametrize("track, v_ego", [
  (stopped(lateral=3.0), 20.0), (stopped(dyn=3), 20.0), (stopped(dyn=1), 20.0), (stopped(distance=55.0), 20.0),
  (stopped(distance=160.0), 20.0), (stopped(), 10.0),
])
def test_no_far_stopped_car_outside_its_conditions(track, v_ego):
  cues = rc.RadarCues()
  run(cues, [], radar_state(), raw([track]), v_ego=v_ego)
  assert run(cues, [], radar_state(), raw([track]), now=101.0, v_ego=v_ego)['navVehicles'] == []


def test_radar_blocked_key_only_when_set():
  assert run(rc.RadarCues(), [], radar_state(), raw(blocked=True))['radarBlocked'] is True
  assert 'radarBlocked' not in run(rc.RadarCues(), [], radar_state(), raw())
  assert 'radarBlocked' not in run(rc.RadarCues(), [], radar_state(), None)


def test_nothing_changes_without_a_radar_state():
  payload = {'navVehicles': [entry(7, 20.0, 1.5)]}
  rc.RadarCues().apply(payload, None, raw(blocked=True), model(), now=100.0, v_ego=math.nan)
  assert payload['navVehicles'] == [entry(7, 20.0, 1.5)] and payload['radarBlocked'] is True
