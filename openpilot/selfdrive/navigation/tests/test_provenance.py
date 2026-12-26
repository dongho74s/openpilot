from dataclasses import replace
import json
import sys
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot.tests.test_navigation_source import services as services, packet
from openpilot.selfdrive.carrot.carrot_navi_control import parse_carrot_navi_control
from openpilot.selfdrive.navigation.helpers import navigation_input
from openpilot.selfdrive.navigation.provenance import PHONE_GONE_NS, ROUTE_WAIT_NS, RoutePublication, context_ready, passed_instruction
from openpilot.selfdrive.navigation.tests.test_map_client import setup as setup, assert_zero


@pytest.mark.parametrize('field,value', [('instructionMonoTime', 0), ('instructionMonoTime', 7000000000),
                                       ('instructionMonoTime', 11000000000), ('distanceMonoTime', 0),
                                       ('distanceMonoTime', 9600000000), ('carrotRouteId', 124),
                                       ('navigationSource', 'navdy'), ('navigationSource', '')])
def test_heartbeat_does_not_renew_observation_or_change_route(setup, field, value):
  _, context, _, model, reader = setup
  assert reader.update(model)['nav_map'].any()
  context.recv_time = dict.fromkeys(context.recv_time, 10.)
  setattr(context['navInstructionCarrot'], field, value)
  assert_zero(reader.update(model))


def test_ego_projection_does_not_double_subtract_original_guidance_age(setup):
  _, context, _, model, reader = setup
  context['navInstructionCarrot'].instructionMonoTime = 9000000000
  context['navInstructionCarrot'].distanceMonoTime = 10000000000
  assert reader.update(model, 10.)['navigation'][0, -1] == pytest.approx(1.2)


POINTS = [{'latitude': 37., 'longitude': 127.}, {'latitude': 37.01, 'longitude': 127.01}]


@pytest.mark.parametrize('source,count,accepted', [('navdy', 5627, True), ('navdy', 8192, True),
                                                  ('navdy', 8193, False), ('network-v2', 4097, False)])
def test_route_publication_preserves_all_points_with_source_bound(source, count, accepted):
  points = [{'latitude': 37. + i * .00001, 'longitude': 127.} for i in range(count)]
  routes = RoutePublication()
  routes.offer(source, points, session='full-path')
  selected = routes.choose(source)
  assert len(selected.points) == (count if accepted else 0)
  if accepted:
    assert selected.points == tuple((p['latitude'], p['longitude']) for p in points)


def test_geometry_and_session_generations_are_stable_on_heartbeat(monkeypatch):
  clock = [10_000_000_000]
  monkeypatch.setattr('time.monotonic_ns', lambda: clock[0])
  routes = RoutePublication()
  routes.offer('network-v2', POINTS, session='first', observed=9_000_000_000)
  original = routes.choose('network-v2')
  clock[0] += 1_000_000_000
  routes.offer('network-v2', POINTS, session='first', observed=clock[0])
  assert routes.choose('network-v2') == original
  routes.offer('network-v2', POINTS, session='restarted', observed=clock[0])
  assert routes.choose('network-v2').generation != original.generation
  routes.choose('navdy')
  assert not routes.choose('network-v2').generation


@pytest.fixture
def routes(monkeypatch):
  """A publication on its own clock: routes.wait(seconds)."""
  clock = [10_000_000_000]
  monkeypatch.setattr('time.monotonic_ns', lambda: clock[0])
  publication = RoutePublication()
  publication.wait = lambda seconds: clock.__setitem__(0, clock[0] + int(seconds * 1e9))
  return publication


def test_a_route_sent_ahead_of_the_guidance_waits_for_it(routes):
  routes.offer('network-v1', POINTS)
  for _ in range(20):                              # another source, or none, is chosen meanwhile
    assert routes.choose('').points == () and routes.holds(('network-v1',))
    routes.wait(1.)
  assert routes.choose('network-v1').points == ()  # the count alone says no more than that some phone is there
  routes.heard()
  assert len(routes.choose('network-v1').points) == 2


@pytest.mark.parametrize('chosen', [True, False])
def test_a_waiting_route_is_dropped_after_a_minute(routes, chosen):
  routes.offer('network-v1', POINTS)
  routes.wait(ROUTE_WAIT_NS / 1e9 - 1)
  routes.choose('')
  assert routes.holds(('network-v1',))
  routes.wait(1.)
  if chosen:
    routes.choose('')
  routes.heard()                                   # no cycle in between: it is too old all the same (Codex review R8)
  assert routes.choose('network-v1').points == () and not routes.holds(('network-v1',))


def test_a_used_route_goes_with_its_phone_but_a_newer_one_stays(routes):
  routes.offer('network-v1', POINTS)
  routes.heard()
  assert routes.choose('network-v1').points
  routes.wait(PHONE_GONE_NS / 1e9)
  routes.choose('')                                # the phone is gone: its old route never comes back
  routes.heard()
  assert routes.choose('network-v1').points == ()
  routes.offer('network-v1', POINTS)
  routes.heard()
  routes.wait(3.9)
  assert routes.choose('network-v1').points
  routes.offer('network-v1', POINTS[::-1])         # a new one in the very moment the phone counts as gone
  assert routes.choose('network-v1').points[0] == (37.01, 127.01)
  routes.choose('')
  routes.wait(3.9)
  routes.heard()
  assert routes.choose('network-v1').points[0] == (37.01, 127.01)
  routes.wait(PHONE_GONE_NS / 1e9)
  routes.offer('network-v1', POINTS)               # and one it sends after that waits for its guidance again
  routes.choose('')
  routes.wait(30.)
  routes.heard()
  assert routes.choose('network-v1').points[0] == (37., 127.)


def test_guidance_after_a_silence_does_not_bring_the_old_route_back(routes):
  routes.offer('network-v1', POINTS)
  routes.heard()
  assert routes.choose('network-v1').points
  routes.wait(PHONE_GONE_NS / 1e9)                 # no cycle saw the phone gone (Codex review R1)
  routes.heard()
  assert routes.choose('network-v1').points == ()


def test_the_guidance_of_another_phone_does_not_use_the_route(routes):
  # Codex review R2: phone A sends a route and leaves, phone B only guides
  routes.offer('network-v1', POINTS, session='10.0.0.2')
  for _ in range(3):
    routes.heard('10.0.0.3')
    assert routes.choose('network-v1').points == ()
    routes.wait(1.)
  routes.heard('10.0.0.2')
  assert routes.choose('network-v1').points
  for _ in range(4):
    routes.wait(1.)
    routes.heard('10.0.0.3')
  assert routes.choose('network-v1').points == () and not routes.holds(('network-v1',))


def test_the_route_of_a_guiding_7713_phone_waits_behind_a_7714_one(routes):
  routes.offer('network-v1', POINTS, session='10.0.0.2')
  for _ in range(90):
    routes.heard('10.0.0.2')
    routes.offer('network-v2', POINTS[::-1])
    assert routes.choose('network-v2').points[0] == (37.01, 127.01)
    routes.wait(1.)
  assert routes.choose('network-v1').points[0] == (37., 127.)
  assert not routes.holds(('network-v2',))


def test_the_same_route_sent_again_counts_as_new(routes):
  routes.offer('network-v1', POINTS)
  routes.heard()
  generation = routes.choose('network-v1').generation
  routes.wait(.1)
  routes.offer('network-v1', POINTS)               # the phone restarts guidance with an unchanged route
  routes.choose('')
  routes.heard()
  assert routes.choose('network-v1').generation == generation


@pytest.mark.parametrize('bad', [(37., float('inf')), (float('nan'), 127.), (37., 181.)])
def test_a_long_route_with_one_bad_point_is_no_route(routes, bad):
  # Codex review R4: the points beyond the model's limit were not looked at
  routes.offer('network-v1', POINTS, dense=[(37., 127.), bad, (37.01, 127.01)])
  routes.heard()
  selected = routes.choose('network-v1')
  assert (selected.generation, selected.points, selected.dense) == (0, (), ())


def test_every_point_of_a_long_route_is_kept_beside_the_model_s(routes):
  dense = [(37. + i * 1e-5, 127.) for i in range(5000)]
  routes.offer('network-v1', POINTS, dense=dense)
  routes.heard()
  assert routes.choose('network-v1').dense == tuple(dense) and len(routes.selected.points) == 2
  routes.offer('network-v1', [], dense=dense)      # cancelled
  assert routes.choose('network-v1').dense == ()


def test_a_route_does_not_outlive_the_phone_that_sent_it(publisher):
  clock, svc, sm, pm, events, _ = publisher
  svc.active_count = 80
  svc.model_routes.offer('network-v1', POINTS)
  svc.model_routes.heard()
  assert svc._publish_model_route(sm, pm).generation
  svc.active_count = 0
  assert svc._publish_model_route(sm, pm).points == ()
  assert not events['navRoute'].navRoute.carrotRouteId and events['navRoute'].navRoute.navigationSource == ''
  clock[0] += PHONE_GONE_NS / 1e9
  svc.active_count = 80
  assert not svc._publish_model_route(sm, pm).generation


@pytest.fixture
def publisher(monkeypatch, services):
  clock = [10.]
  monkeypatch.setattr('time.monotonic', lambda: clock[0])
  monkeypatch.setattr('time.monotonic_ns', lambda: int(clock[0] * 1e9))
  def new_message(which, valid=False):
    event = log.Event.new_message()
    event.init(which)
    event.valid = valid
    return event
  monkeypatch.setitem(sys.modules, 'openpilot.cereal.messaging', NS(new_message=new_message))
  import openpilot.cereal
  monkeypatch.setattr(openpilot.cereal, 'messaging', sys.modules['openpilot.cereal.messaging'], raising=False)
  cls, values = services
  values['CarrotNaviSource'] = 0
  svc = cls()
  events = {}
  pm = NS(send=lambda topic, event: events.__setitem__(topic, event))
  sm = NS()
  return clock, svc, sm, pm, events, new_message


def control(*, session='first', stamp=9_000_000_000):
  meta = {'present': True, 'sequence': 1, 'receivedMonoTimeNanos': stamp}
  return parse_carrot_navi_control({'schemaVersion': 1, 'connected': True, 'sessionId': session,
      'route': {'meta': meta, 'polyline': POINTS},
      'guidanceCurrent': {'meta': meta, 'turnType': 12, 'distanceM': 120}})


def test_actual_external_producer_pairs_route_and_original_instruction(publisher):
  clock, svc, sm, pm, events, new_message = publisher
  svc.carrot_navi_active = True
  svc.carrot_navi_control = control()
  svc._apply_carrot_navi_guidance(svc.carrot_navi_control, force=True)
  route = svc._publish_model_route(sm, pm)
  inst = new_message('navInstructionCarrot', valid=True)
  svc._stamp_model_instruction(inst, route)
  assert inst.navInstructionCarrot.carrotRouteId == events['navRoute'].navRoute.carrotRouteId > 0
  assert inst.navInstructionCarrot.navigationSource == 'network-v2'
  assert inst.navInstructionCarrot.instructionMonoTime == 9_000_000_000
  clock[0] = 10.5
  svc._apply_carrot_navi_guidance(svc.carrot_navi_control)
  svc._stamp_model_instruction(inst, svc._publish_model_route(sm, pm))
  assert inst.navInstructionCarrot.instructionMonoTime == 9_000_000_000
  assert inst.navInstructionCarrot.distanceMonoTime == 9_000_000_000
  assert inst.navInstructionCarrot.allManeuvers[0].distance == 120.


def test_new_route_does_not_take_previous_guidance_or_other_source(publisher):
  _, svc, sm, pm, _, new_message = publisher
  svc.carrot_navi_active = True
  svc._apply_carrot_navi_guidance(control(stamp=9_000_000_000), force=True)
  svc.carrot_navi_control = control(stamp=9_500_000_000)
  route = svc._publish_model_route(sm, pm)
  inst = new_message('navInstructionCarrot', valid=True)
  svc._stamp_model_instruction(inst, route)
  assert not inst.navInstructionCarrot.carrotRouteId
  svc.navi_source = 1
  svc.carrot_navi_control = None
  svc.carrot_navi_active = False
  assert not svc._publish_model_route(sm, pm).generation


def test_navdy_without_whole_route_does_not_substitute_network_route(publisher):
  _, svc, sm, pm, _, _ = publisher
  svc.model_routes.offer('network-v1', POINTS)
  svc.navi_source = 1
  navi = control()
  svc.carrot_navi_active = True
  svc.carrot_navi_control = replace(navi, route=replace(navi.route, polyline=()))
  selected = svc._publish_model_route(sm, pm)
  assert selected.source == 'navdy' and not selected.generation and not selected.points


def test_navdy_verified_geometry_and_native_maneuver_reach_model_inputs(publisher, monkeypatch):
  from openpilot.selfdrive.navdy.tests.test_model_navigation import tracker, packet
  clock, svc, sm, pm, events, new_message = publisher
  svc.navi_source = 1
  source = tracker()
  monkeypatch.setattr(svc.navdy_navigation, 'model_read', lambda: source.snapshot(clock[0]))
  route = svc._publish_model_route(sm, pm)
  inst = new_message('navInstructionCarrot', valid=False)
  svc._stamp_model_instruction(inst, route, 10.)
  assert inst.valid
  assert inst.navInstructionCarrot.carrotRouteId == events['navRoute'].navRoute.carrotRouteId > 0
  assert inst.navInstructionCarrot.navigationSource == 'navdy'
  assert inst.navInstructionCarrot.instructionMonoTime == 9_900_000_000
  assert navigation_input(inst.navInstructionCarrot.allManeuvers, 1.)[15] == 1.
  old_generation = route.generation
  clock[0] = 10.2
  source.accept(packet(sequence=2, route='rerouted'), 10.2, 10.2)
  route = svc._publish_model_route(sm, pm)
  assert route.generation != old_generation
  source.accept({**packet(sequence=3), 'active': False}, 10.3, 10.3)
  clock[0] = 10.3
  route = svc._publish_model_route(sm, pm)
  svc._stamp_model_instruction(inst, route)
  assert not route.generation and not inst.navInstructionCarrot.carrotRouteId


def test_navdy_native_observation_expires_without_renewal_by_route_publication(publisher, monkeypatch):
  from openpilot.selfdrive.navdy.tests.test_model_navigation import tracker
  clock, svc, sm, pm, _, new_message = publisher
  svc.navi_source = 1
  source = tracker()
  monkeypatch.setattr(svc.navdy_navigation, 'model_read', lambda: source.snapshot(clock[0]))
  route = svc._publish_model_route(sm, pm)
  clock[0] = 12.
  inst = new_message('navInstructionCarrot', valid=True)
  svc._stamp_model_instruction(inst, route)
  assert not inst.navInstructionCarrot.carrotRouteId
  assert not svc._publish_model_route(sm, pm).generation


@pytest.mark.parametrize('source', ['navdy', 'network'])
@pytest.mark.parametrize('speed,guided', [(0., True), (-9.65e-9, True), (-3.22e-4, True), (-.069, True), (-.2, False), (float('nan'), False)])
def test_a_standing_car_keeps_its_guidance(publisher, monkeypatch, source, speed, guided):
  """Its filtered speed swings around zero, which cut the guidance off every 0.3 s; rolling back still does."""
  if source == 'navdy':
    from openpilot.selfdrive.navdy.tests.test_model_navigation import tracker
    clock, svc, sm, pm, _, _ = publisher
    svc.navi_source = 1
    state = tracker()
    monkeypatch.setattr(svc.navdy_navigation, 'model_read', lambda: state.snapshot(clock[0]))
    route = svc._publish_model_route(sm, pm)
  else:
    route = start_external(publisher, control(stamp=9_500_000_000))
  instruction, _ = instruction_context(publisher, route, speed)
  assert bool(instruction.carrotRouteId) == guided
  if guided:
    assert instruction.carrotRouteId == route.generation and len(instruction.allManeuvers) == 1


def passed_by(publisher, route, speed):
  """The instruction for the other models, which have none there, and what Springbok NOO v8 has instead."""
  instruction, context = instruction_context(publisher, route, speed)
  assert not (instruction.carrotRouteId or instruction.instructionMonoTime or instruction.distanceMonoTime)
  assert not context_ready(context, publisher[0][0])
  return passed_instruction(context, publisher[0][0])


def test_a_turn_that_the_car_has_come_up_to_is_named_for_the_model_that_keeps_to_it(publisher, monkeypatch):
  clock, svc, sm, pm, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  route = start_external(publisher, navi)
  turn = passed_by(publisher, route, 300.)
  assert (turn.route, turn.source, turn.observed, turn.distance) == (route.generation, 'network-v2', 9_500_000_000, 120.)
  kind = navigation_input(turn.allManeuvers, 0.)
  assert kind[15] == 1.
  instruction, context = instruction_context(publisher, route, 0.)
  assert instruction.carrotRouteId and passed_instruction(context, clock[0]) is None  # it is ahead, for all

  for sequence, turn_type, distance, kind in ((2, 13, 0, 'turn'), (3, 201, 120, 'arrive')):
    current = replace(navi.current, sequence=sequence, turn_type=turn_type, distance_m=distance, received_mono_time_ns=9_900_000_000)
    now = replace(navi, current=current)
    svc.carrot_navi_control = now
    svc._apply_carrot_navi_guidance(now)
    turn = passed_by(publisher, svc._publish_model_route(sm, pm), 8.)
    assert (turn.type, turn.observed) == (kind, 9_900_000_000)  # what the phone says now, not the turn before
    assert kind != 'turn' or navigation_input(turn.allManeuvers, 0.)[10] == 1.
    assert passed_by(publisher, replace(route, session='restarted'), 8.) is None
  clock[0] = 11.91
  assert passed_by(publisher, svc._publish_model_route(sm, pm), 8.) is None


def test_a_turn_from_navdy_that_the_car_has_come_up_to(publisher, monkeypatch):
  from openpilot.selfdrive.navdy.tests.test_model_navigation import tracker
  clock, svc, sm, pm, _, _ = publisher
  svc.navi_source = 1
  state = tracker()
  monkeypatch.setattr(svc.navdy_navigation, 'model_read', lambda: state.snapshot(clock[0]))
  route = svc._publish_model_route(sm, pm)
  clock[0] = 10.5
  turn = passed_by(publisher, route, 1000.)
  assert (turn.route, turn.source, turn.observed) == (route.generation, 'navdy', 9_900_000_000)
  assert navigation_input(turn.allManeuvers, 0.)[15] == 1.
  assert passed_by(publisher, route, float('nan')) is None


def start_external(publisher, navi):
  _, svc, sm, pm, _, _ = publisher
  svc.carrot_navi_active = True
  svc.carrot_navi_control = navi
  svc._apply_carrot_navi_guidance(navi, force=True)
  return svc._publish_model_route(sm, pm)


def instruction_context(publisher, route, speed=0.):
  clock, svc, _, _, events, new_message = publisher
  inst = new_message('navInstructionCarrot', valid=True)
  inst.navInstructionCarrot.maneuverPrimaryText = 'display remains available'
  svc._stamp_model_instruction(inst, route, speed)
  class Context(dict):
    def update(self, _timeout):
      pass
  context = Context(navRoute=events['navRoute'].navRoute, navInstructionCarrot=inst.navInstructionCarrot)
  context.valid = dict.fromkeys(context, True)
  context.recv_time = dict.fromkeys(context, clock[0])
  return inst.navInstructionCarrot, context


def test_legacy_guidance_cannot_be_stamped_as_selected_v2(publisher):
  clock, svc, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  route = start_external(publisher, navi)
  svc.update(packet(nTBTTurnType=13, nTBTDist=40))
  svc._apply_carrot_navi_guidance(navi)  # The unchanged v2 heartbeat is not a new observation.
  instruction, context = instruction_context(publisher, route)
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])
  assert (svc.nTBTTurnType, svc.xDistToTurn) == (13, 40)
  assert instruction.maneuverPrimaryText == 'display remains available'


@pytest.mark.parametrize('source,session', [('network-v2', 'restarted'), ('network-v1', ''), ('navdy', 'first')])
def test_guidance_must_match_actual_source_and_session(publisher, source, session):
  clock, _, _, _, _, _ = publisher
  route = start_external(publisher, control())
  instruction, context = instruction_context(publisher, replace(route, source=source, session=session))
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])


@pytest.mark.parametrize('next_stamp', [0, 2_000_000_000, 8_000_000_000, 9_400_000_000, 11_000_000_000])
def test_next_guidance_cannot_borrow_current_freshness_or_new_route(publisher, next_stamp):
  clock, _, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  navi = replace(navi, current=replace(navi.current, distance_m=1),
                 next=replace(navi.current, turn_type=13, distance_m=100, received_mono_time_ns=next_stamp))
  route = start_external(publisher, navi)
  instruction, context = instruction_context(publisher, route, speed=10.)
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])


def test_fresh_current_remains_usable_when_next_is_stale(publisher):
  clock, _, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  navi = replace(navi, next=replace(navi.current, turn_type=13, distance_m=400, received_mono_time_ns=2_000_000_000))
  route = start_external(publisher, navi)
  instruction, context = instruction_context(publisher, route)
  assert context_ready(context, clock[0])
  assert len(instruction.allManeuvers) == 1
  assert navigation_input(instruction.allManeuvers, 0.)[15] == 1.


def test_next_keeps_its_own_observation_and_distance_clock(publisher):
  clock, svc, sm, pm, _, _ = publisher
  navi = control(stamp=9_000_000_000)
  navi = replace(navi, current=replace(navi.current, distance_m=1, received_mono_time_ns=9_800_000_000),
                 next=replace(navi.current, turn_type=13, distance_m=100, received_mono_time_ns=9_200_000_000))
  route = start_external(publisher, navi)
  for now in (10., 10.5):
    clock[0] = now
    svc._apply_carrot_navi_guidance(navi)
    instruction, context = instruction_context(publisher, svc._publish_model_route(sm, pm), speed=10.)
    assert context_ready(context, now)
    assert instruction.instructionMonoTime == instruction.distanceMonoTime == 9_200_000_000
    assert instruction.allManeuvers[0].distance == 100.
    output = navigation_input(instruction.allManeuvers, 10. * (now - instruction.distanceMonoTime / 1e9))
    assert output[10] == 1. and output[-1] == pytest.approx((100. - 10. * (now - 9.2)) / 100.)
  clock[0] = 11.2
  instruction, context = instruction_context(publisher, route, speed=10.)
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])


@pytest.mark.parametrize('distance, seen, then, turn', [(8, 9_900_000_000, 10.95, 'left'), (100, 9_200_000_000, 11.25, None)])
def test_a_turn_does_not_come_back_after_the_next_one(publisher, distance, seen, then, turn):
  """Codex 2026-12-27: the left turn had been sent; when it was reached too, or too old, NOO v8 got the right one before it again."""
  clock, svc, sm, pm, _, _ = publisher
  navi = control(stamp=9_100_000_000)
  navi = replace(navi, current=replace(navi.current, turn_type=13, distance_m=1, received_mono_time_ns=9_900_000_000),
                 next=replace(navi.current, turn_type=12, distance_m=distance, received_mono_time_ns=seen))
  start_external(publisher, navi)
  for now, expected in ((10., 'right'), (10.05, 'left'), (then - .1, 'left'), (then, turn)):
    clock[0] = now
    route = svc._publish_model_route(sm, pm)
    instruction, context = instruction_context(publisher, route, speed=8.)
    passed = passed_instruction(context, now)
    assert (passed or instruction).allManeuvers[0].modifier == expected if expected else passed is None and not instruction.carrotRouteId
  # The phone says it again, or has gone on: that is new
  clock[0] = 11.5
  svc.model_guidance_current = (*svc.model_guidance_current[:2], 11_400_000_000, *svc.model_guidance_current[3:4], 0.)
  svc.model_guidance_next = None
  instruction, context = instruction_context(publisher, svc._publish_model_route(sm, pm), speed=8.)
  assert passed_instruction(context, 11.5).modifier == 'right'


def test_the_turn_before_does_not_come_back_when_the_next_one_was_never_ahead(publisher):
  """Codex 2026-12-27: a left turn 5 m after the right one had been reached with it, was kept to for a second, and then too old."""
  clock, svc, sm, pm, _, _ = publisher
  navi = control(stamp=9_100_000_000)
  navi = replace(navi, current=replace(navi.current, turn_type=13, distance_m=1, received_mono_time_ns=9_900_000_000),
                 next=replace(navi.current, turn_type=12, distance_m=6, received_mono_time_ns=9_200_000_000))
  start_external(publisher, navi)
  for now, expected in ((10.05, 'left'), (11.15, 'left'), (11.25, None), (11.85, None)):
    clock[0] = now
    route = svc._publish_model_route(sm, pm)
    instruction, context = instruction_context(publisher, route, speed=8.)
    passed = passed_instruction(context, now)
    assert not instruction.carrotRouteId and (passed.modifier if passed else None) == expected


def test_the_next_turn_is_kept_to_though_the_phone_said_it_before_the_first(publisher):
  """Codex 2026-12-27: the two are observed apart, and the later turn was taken for the earlier one."""
  clock, svc, sm, pm, _, _ = publisher
  navi = control(stamp=9_100_000_000)
  navi = replace(navi, current=replace(navi.current, turn_type=12, distance_m=1, received_mono_time_ns=9_900_000_000),
                 next=replace(navi.current, turn_type=13, distance_m=8, received_mono_time_ns=9_800_000_000))
  start_external(publisher, navi)
  for now, ahead in ((10.05, True), (10.75, True), (10.85, False), (11.7, False)):
    clock[0] = now
    route = svc._publish_model_route(sm, pm)
    instruction, context = instruction_context(publisher, route, speed=8.)
    assert bool(instruction.carrotRouteId) == ahead
    assert (instruction if ahead else passed_instruction(context, now)).allManeuvers[0].modifier == 'right'


def guided(publisher, now, speed=8., *, route=None):
  """The way of the turn at `now`, and whether it is passed."""
  clock, svc, sm, pm, _, _ = publisher
  clock[0] = now
  instruction, context = instruction_context(publisher, route or svc._publish_model_route(sm, pm), speed)
  if instruction.carrotRouteId:
    return instruction.allManeuvers[0].modifier, False
  return (json.loads(instruction.navigationSource)[4], True) if instruction.navigationSource else None


def turns(current, following):
  """(turn type, m, when it was seen): 12 is to the left, 13 to the right"""
  first, second = (replace(control().current, turn_type=kind, distance_m=distance, received_mono_time_ns=int(seen * 1e9))
                   for kind, distance, seen in (current, following))
  return replace(control(stamp=8_900_000_000), current=first, next=second)


def test_a_route_that_was_off_for_a_moment_does_not_bring_a_turn_back(publisher):
  """Codex 2026-12-27: the same route has another number after it."""
  route = start_external(publisher, turns((13, 1, 9.9), (12, 60, 9.2)))
  assert guided(publisher, 10.05) == ('left', False)
  assert guided(publisher, 11.35, route=replace(route, generation=route.generation + 7)) is None


@pytest.mark.parametrize('apart', [False, True])
def test_the_next_turn_stays_when_the_phone_moves_it_up(publisher, apart):
  """Codex 2026-12-27: the new current turn and the end of the old next one come in two messages."""
  svc = publisher[1]
  start_external(publisher, turns((12, 1, 9.9), (13, 8, 9.8)))
  assert guided(publisher, 10.75) == ('right', False) and guided(publisher, 10.82) == ('right', True)
  svc.model_guidance_current = (*svc.model_guidance_next[:2], 10_840_000_000, 13, 0.)
  if apart:
    assert guided(publisher, 10.85) == ('right', True)
  svc.model_guidance_next = None
  assert guided(publisher, 10.95) == guided(publisher, 12.8) == ('right', True) and guided(publisher, 12.85) is None


def test_the_next_turn_stays_when_it_is_moved_up_a_little_before_the_car_is_there(publisher):
  svc = publisher[1]
  start_external(publisher, turns((12, 1, 9.9), (13, 9, 9.8)))
  assert guided(publisher, 10.75) == ('right', False)
  svc.model_guidance_current = (*svc.model_guidance_next[:2], 10_840_000_000, 13, 0.)
  assert guided(publisher, 10.85) == ('right', False)  # as the phone said it before: 0.6 m
  svc.model_guidance_next = None
  assert guided(publisher, 10.95) == guided(publisher, 12.8) == ('right', True)


@pytest.mark.parametrize('distance', [10, 30])
def test_the_turn_before_may_be_too_old_once_the_next_one_is_reached(publisher, distance):
  """Codex 2026-12-27: it ended the next one too. One that is still ahead is not given then, as before all this."""
  start_external(publisher, turns((12, 2, 9.), (13, distance, 9.5)))
  assert guided(publisher, 10.) == ('right', False)
  assert guided(publisher, 10.95) == guided(publisher, 10.99) == ('right', distance == 10)
  assert guided(publisher, 11.05) == guided(publisher, 11.45) == (('right', True) if distance == 10 else None)
  assert guided(publisher, 11.55) is None


def test_a_next_turn_that_was_not_followed_is_nothing_after_a_current_one_that_is_too_old(publisher):
  start_external(publisher, turns((12, 2, 9.), (13, 1, 9.5)))
  assert guided(publisher, 11.05) is None


def test_two_turns_the_same_way_are_not_one(publisher):
  """Codex 2026-12-27: the first one was at 0 m again when the second one got too old, or when the phone took it back."""
  svc = publisher[1]
  start_external(publisher, turns((13, 1, 9.9), (13, 180, 9.2)))
  assert guided(publisher, 10.) == ('right', False) and guided(publisher, 10.05) == guided(publisher, 11.15) == ('right', False)
  assert guided(publisher, 11.25) is None and guided(publisher, 11.8) is None
  svc.model_guidance_current = (*svc.model_guidance_current[:2], 12_000_000_000, 13, 1.)
  svc.model_guidance_next = (*svc.model_guidance_current[:2], 12_000_000_000, 13, 60.)
  assert guided(publisher, 12.2) == ('right', False)
  svc.model_guidance_next = None
  assert guided(publisher, 12.25) is None and guided(publisher, 13.) is None


def test_the_order_in_which_the_phone_says_both_again_does_not_matter(publisher):
  """Codex 2026-12-27: the next turn is nearer, and one frame later the current one is."""
  svc = publisher[1]
  start_external(publisher, turns((13, 5, 9.5), (12, 60, 9.501)))
  assert guided(publisher, 10.15) == ('left', False)
  svc.model_guidance_next = (*svc.model_guidance_next[:2], 10_190_000_000, 12, 55.)
  assert guided(publisher, 10.2) == ('left', False)
  svc.model_guidance_current = (*svc.model_guidance_current[:2], 10_210_000_000, 13, 1.)
  assert guided(publisher, 10.25) == ('right', False)
  assert {guided(publisher, 10.35 + .05 * n) for n in range(36)} == {('left', False)}
  assert guided(publisher, 12.2) is None


def test_another_next_turn_is_nothing_after_a_current_one_that_is_too_old(publisher):
  svc = publisher[1]
  start_external(publisher, turns((12, 2, 9.), (12, 90, 9.5)))
  assert guided(publisher, 10.) == ('left', False)
  svc.model_guidance_next = (*svc.model_guidance_next[:2], 11_140_000_000, 13, 5.)
  assert guided(publisher, 11.2) is None and guided(publisher, 11.9) is None


def test_two_turns_told_alike_are_kept_to(publisher):
  start_external(publisher, turns((13, 5, 9.5), (13, 5, 9.5)))
  assert guided(publisher, 10.1) == ('right', False) and guided(publisher, 10.15) == guided(publisher, 11.) == ('right', True)


@pytest.mark.parametrize('text', ['["network-v2", 1, 9500000000, "turn", "straight ahead", 1.0]',
                                  '["network-v2", 1, 9500000000, "turn", "right", "1.0"]', '["network-v2", 1, 9500000000, "turn", null, 1.0]',
                                  '[]', '[1, 2]', '["network-v2", 1, "x", "turn", "right", 1.0]', '[', '["network-v2", 1, null, "turn", "right", 1.0]'])
def test_an_instruction_of_another_version_is_none(publisher, text):
  route = start_external(publisher, control(stamp=9_500_000_000))
  instruction, context = instruction_context(publisher, route)
  generation = instruction.carrotRouteId
  instruction.carrotRouteId, instruction.navigationSource = 0, text.replace('"network-v2", 1,', f'"network-v2", {generation},')
  context['navInstructionCarrot'] = instruction
  assert passed_instruction(context, 10.) is None


def test_legacy_next_does_not_survive_a_v2_current_only_update(publisher):
  clock, svc, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  start_external(publisher, navi)
  svc.update(packet(nTBTTurnType=12, nTBTDist=1, nTBTTurnTypeNext=13, nTBTDistNext=100))
  clock[0] = 10.2
  navi = replace(navi, current=replace(navi.current, sequence=2, distance_m=1, received_mono_time_ns=10_100_000_000))
  svc._apply_carrot_navi_guidance(navi)
  _, _, sm, pm, _, _ = publisher
  svc.carrot_navi_control = navi
  route = svc._publish_model_route(sm, pm)
  instruction, context = instruction_context(publisher, route, speed=20.)
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])
  assert svc.nTBTTurnTypeNext == 13  # Existing display/control state is not rewritten.


@pytest.mark.parametrize('kind', [-1, 0, 999])
def test_unknown_current_never_becomes_phantom_straight_or_skips_to_next(publisher, kind):
  clock, _, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  navi = replace(navi, current=replace(navi.current, turn_type=kind),
                 next=replace(navi.current, turn_type=13, distance_m=400))
  route = start_external(publisher, navi)
  instruction, context = instruction_context(publisher, route)
  assert not instruction.carrotRouteId and not context_ready(context, clock[0])


def test_model_stamp_is_cleared_when_reusing_an_instruction_after_expiry(publisher):
  clock, svc, _, _, _, new_message = publisher
  route = start_external(publisher, control(stamp=9_000_000_000))
  inst = new_message('navInstructionCarrot', valid=True)
  svc._stamp_model_instruction(inst, route)
  assert inst.navInstructionCarrot.carrotRouteId
  clock[0] = 11.
  svc._stamp_model_instruction(inst, route)
  assert not inst.navInstructionCarrot.carrotRouteId
  assert not inst.navInstructionCarrot.instructionMonoTime


@pytest.mark.parametrize('failure', ['legacy', 'stale_next', 'none'])
def test_update_navi_preserves_display_and_controls_while_gating_model(publisher, monkeypatch, failure):
  _, svc, _, pm, events, new_message = publisher
  navi = control(stamp=9_500_000_000)
  if failure == 'stale_next':
    navi = replace(navi, current=replace(navi.current, turn_type=201),
                   next=replace(navi.current, turn_type=13, distance_m=400, received_mono_time_ns=2_000_000_000))
  start_external(publisher, navi)
  if failure == 'legacy':
    svc.update(packet(nTBTTurnType=13, nTBTDist=40, nSdiType=-1))
  svc.active_count = 80
  svc.active_sdi_count = 200
  monkeypatch.setattr(svc, '_update_carrot_navi', lambda _sm: True)
  monkeypatch.setattr(svc, '_update_gps', lambda *_args: 0.)
  monkeypatch.setattr(svc, 'update_auto_turn', lambda *_args: (250., 'none', 250., 0.))
  monkeypatch.setitem(svc.update_navi.__globals__, 'messaging', NS(new_message=new_message))
  sm = NS(alive={'carState': False, 'selfdriveState': False})
  display = (svc.nTBTTurnType, svc.nTBTDist, svc.xDistToTurn, svc.xTurnInfo)
  svc.update_navi('', sm, pm, 200., [], [], 200., 'gpsLocationExternal')
  instruction = events['navInstructionCarrot'].navInstructionCarrot
  assert (svc.nTBTTurnType, svc.nTBTDist, svc.xDistToTurn, svc.xTurnInfo) == display
  assert instruction.maneuverDistance == svc.nTBTDist
  assert events['carrotMan'].carrotMan.xTurnInfo == svc.xTurnInfo
  assert bool(instruction.carrotRouteId) == (failure == 'none')


@pytest.mark.parametrize('failure', ['legacy', 'stale_next'])
def test_rejected_producer_guidance_zeros_real_model_adapter(setup, publisher, monkeypatch, failure):
  from openpilot.selfdrive.navigation import map_client
  _, svc, _, _, _, _ = publisher
  navi = control(stamp=9_500_000_000)
  if failure == 'stale_next':
    navi = replace(navi, current=replace(navi.current, distance_m=1),
                   next=replace(navi.current, turn_type=13, distance_m=100, received_mono_time_ns=2_000_000_000))
  route = start_external(publisher, navi)
  if failure == 'legacy':
    svc.update(packet(nTBTTurnType=13, nTBTDist=40))
  _, context = instruction_context(publisher, route, speed=10.)
  monkeypatch.setattr(map_client, '_make_context', lambda: context)
  _, _, _, model, reader = setup
  assert_zero(reader.update(model, 10.))


def test_phone_gps_only_does_not_renew_navigation(services):
  cls, _ = services
  svc = cls()
  svc.update({'latitude': 37., 'longitude': 127., 'heading': 0., 'accuracy': 5.})
  assert not svc._external_navigation_connected()
  assert svc._gps_sources().select(__import__('time').monotonic())[0] == 'phone'


@pytest.mark.parametrize('bad', ['oversize', 'invalid'])
def test_cereal_does_not_send_truncated_or_repaired_route_geometry(bad):
  from openpilot.selfdrive.carrot.carrot_navi_cereal import build_carrot_navi_payload
  points = [{'lat': 37., 'lon': 127.}] * 4097 if bad == 'oversize' else [
    {'lat': 37., 'lon': 127.}, {'lat': float('nan'), 'lon': 127.}, {'lat': 37.01, 'lon': 127.01}]
  payload = build_carrot_navi_payload({'items': {'route': {'present': True, 'value': {'polyline': points}}}})
  assert payload['route']['polyline'] == []
