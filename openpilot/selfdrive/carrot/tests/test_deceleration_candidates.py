import ast
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.cereal import car, custom
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.deceleration_source import deceleration_candidates


@pytest.mark.parametrize('source', ['cam', 'section', 'bump', 'police', 'waze', 'atc', 'atc2', 'hda',
                                   'hda_bump', 'school', 'hda_section', 'road', 'route', 'vturn'])
def test_candidate_preserves_unrounded_cap_and_endpoint(source):
  values = [(110.75, source), (200, 'road'), (250, 'vturn')]
  targets = {source: 80.25}
  candidates = deceleration_candidates(values[:1], targets)
  assert candidates == [{'source': source, 'speedKph': 110.75, 'targetKph': 80.25, 'distanceM': -1.0}]
  assert values[0] == (110.75, source) and targets[source] == 80.25


def test_distant_valid_event_is_not_a_neutral_cap():
  assert deceleration_candidates([(250., 'cam'), (200., 'road'), (250., 'vturn')], {'cam': 80., 'vturn': 250.}) == [
    {'source': 'cam', 'speedKph': 250., 'targetKph': 80., 'distanceM': -1.0},
  ]
  assert deceleration_candidates([(250., 'cam')], {}) == []
  assert deceleration_candidates([(70., 'vturn')], {'vturn': 0.})[0]['targetKph'] == 0.


@pytest.mark.parametrize('speed,target', [(0, 80), (-10, 80), (300, 80), (float('nan'), 80), (90, float('nan'))])
def test_invalid_candidate_is_not_a_display_event(speed, target):
  assert deceleration_candidates([(speed, 'cam')], {'cam': target}) == []


def test_display_candidates_survive_real_schema_round_trip_and_old_messages_are_empty():
  payload = deceleration_candidates([(110.75, 'cam'), (70, 'vturn')], {'cam': 80.25, 'vturn': 0.})
  message = custom.CarrotMan.new_message(desiredSource='cam', desiredSpeed=110, decelerationCandidates=payload)
  with custom.CarrotMan.from_bytes(message.to_bytes()) as reader:
    assert reader.desiredSpeed == 110 and reader.desiredSource == 'cam'
    assert reader.to_dict()['decelerationCandidates'] == payload
  assert list(custom.CarrotMan.new_message().decelerationCandidates) == []


def make_serv(monkeypatch, cls=None, **settings):
  values = {'AutoCurveSpeedLowerLimit': 20, 'MapTurnSpeedFactor': 100, 'IsMetric': 1,
            'AutoNaviSpeedCtrlMode': 3, 'AutoNaviSpeedCtrlEnd': 2, 'AutoNaviSpeedDecelRate': 100,
            'AutoNaviSpeedSafetyFactor': 100, 'AutoNaviSpeedBumpSpeed': 20, 'AutoNaviSpeedBumpTime': 2,
            'AutoTurnControlSpeedTurn': 30, 'AutoTurnControlTurnEnd': 4,
            'VehicleNaviCanControl': 1, 'VehicleSpeedCameraControlMode': 1, 'VehicleNaviSchoolZoneControl': 1,
            'AutoRoadSpeedLimitOffset': -1, **settings}

  class Params:
    def __init__(self, *_args):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  cls = cls or carrot_serv.CarrotServ
  monkeypatch.setitem(cls.__init__.__globals__, 'Params', Params)
  serv = cls()
  for name, replacement in {
    '_update_carrot_navi': lambda _sm: False,
    '_publish_model_route': lambda *_a: NS(generation=0),
    '_update_gps': lambda *_a: 0.,
    'update_nav_instruction': lambda *_a: None,
    '_update_navigation_source': lambda: False,
    '_road_limit_speed_valid': lambda: True,
  }.items():
    monkeypatch.setattr(serv, name, replacement)

  class SubMaster(dict):
    alive = {'carState': True, 'selfdriveState': True, 'navInstruction': False}
    updated = {'navRouteNavd': False}

  cs = car.CarState.new_message(vEgo=30., vCruise=120.)
  sm = SubMaster(carState=cs, selfdriveState=NS(distanceTraveled=0.))
  sent = {}
  pm = NS(send=lambda name, message: sent.update({name: message}))
  return serv, sm, pm, sent


def publish(serv, sm, pm, sent, **kwargs):
  serv.update_navi('', sm, pm, 250., [], [], 300., 'gpsLocationExternal', **kwargs)
  return sent['carrotMan'].carrotMan


def external_event(serv, kind=1, speed=80., distance=500.):
  serv.external_navigation_active = True
  serv.active_count = serv.active_sdi_count = 100
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, speed, distance


@pytest.mark.parametrize('kind,source,final', [(1, 'cam', 80), (4, 'section', 80), (22, 'bump', 20),
                                            (100, 'police', 80), (101, 'waze', 80)])
def test_external_sources_publish_each_existing_endpoint(monkeypatch, kind, source, final):
  serv, sm, pm, sent = make_serv(monkeypatch)
  external_event(serv, kind, final)
  result = publish(serv, sm, pm, sent)
  candidate = result.decelerationCandidates[0]
  assert (candidate.source, candidate.targetKph) == (source, final)
  expected = final if kind == 4 else serv.calculate_current_speed(500, final, 2, 1)
  assert candidate.speedKph == pytest.approx(expected)
  assert result.desiredSpeed == min(200, int(expected))


def test_camera_disappears_and_new_camera_does_not_inherit_old_endpoint(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch)
  for speed, distance in [(80, 50), (60, 400), (60, 0)]:
    external_event(serv, speed=speed, distance=distance)
    result = publish(serv, sm, pm, sent)
    if distance:
      assert result.decelerationCandidates[0].targetKph == speed
    else:
      assert not list(result.decelerationCandidates)


@pytest.mark.parametrize('source,field,value,final', [
  ('hda', 'speedLimit', 80, 88), ('hda_bump', 'speedBumpDistance', 200, 20),
  ('school', 'schoolZoneActive', True, 30), ('hda_section', 'vehicleNaviSectionActive', True, 88),
])
def test_vehicle_sources_publish_safety_adjusted_or_configured_endpoint(monkeypatch, source, field, value, final):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoNaviSpeedSafetyFactor=110)
  cs = sm['carState']
  cs.vehicleNaviActive = True
  cs.vehicleNaviAvailable = True
  cs.vehicleNaviSpeed = 80
  if source == 'hda':
    cs.speedLimitDistance = 500
  setattr(cs, field, value)
  result = publish(serv, sm, pm, sent)
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  assert candidates[source].targetKph == pytest.approx(final)


@pytest.mark.parametrize('enabled', [False, True])
def test_turn_candidates_use_their_own_final_targets_and_setting_gate(monkeypatch, enabled):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoTurnControl=2 if enabled else 0)
  external_event(serv)
  serv.xSpdDist = 0
  serv.xTurnInfo, serv.xDistToTurn = 1, 300
  serv.xTurnInfoNext, serv.xDistToTurnNext = 7, 500
  result = publish(serv, sm, pm, sent)
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  if enabled:
    assert candidates['atc'].targetKph == serv.atcSpeed
    assert candidates['atc2'].targetKph != candidates['atc'].targetKph
  else:
    assert candidates == {}


def test_road_and_curve_sentinels_are_hidden_but_real_road_limit_is_published(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, AutoRoadSpeedLimitOffset=10, TurnSpeedControlMode=2)
  assert not list(publish(serv, sm, pm, sent).decelerationCandidates)
  external_event(serv)
  serv.xSpdDist = 0
  serv.nRoadLimitSpeed = 80
  result = publish(serv, sm, pm, sent)
  assert result.to_dict()['decelerationCandidates'] == [{'source': 'road', 'speedKph': 90., 'targetKph': 90., 'distanceM': -1.0}]


def test_curve_endpoints_are_scaled_with_their_caps_without_changing_winner(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, MapTurnSpeedFactor=80)
  serv.update_navi('', sm, pm, 100., [], [], 90., 'gpsLocationExternal', vturn_target=70., route_target=60.)
  result = sent['carrotMan'].carrotMan
  candidates = {candidate.source: candidate for candidate in result.decelerationCandidates}
  assert (result.desiredSource, result.desiredSpeed) == ('route', 72)
  assert (candidates['vturn'].speedKph, candidates['vturn'].targetKph) == (100., 70.)
  assert (candidates['route'].speedKph, candidates['route'].targetKph) == (72., 48.)


def man_method(name, namespace):
  # Exercise the production method without importing unrelated native servers.
  path = Path(carrot_serv.__file__).with_name('carrot_man.py')
  tree = ast.parse(path.read_text())
  klass = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'CarrotMan')
  method = next(node for node in klass.body if isinstance(node, ast.FunctionDef) and node.name == name)
  exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), namespace)
  return namespace[name]


@pytest.mark.parametrize('cap,raw_cap,final,expected', [(100, 100, 70, 70), (-100, 100, 70, 70),
                                                     (70, 100, 95, 0), (70, 70, 70, 70)])
def test_vision_endpoint_belongs_to_current_cap_not_held_other_geometry(cap, raw_cap, final, expected):
  method = man_method('vturn_speed', {'time': NS(monotonic=lambda: 1.),
                                    'curve_speed': lambda *_a, **_kw: NS(approach_kph=raw_cap, curve_kph=final)})
  man = NS(autoCurveSpeedFactor=1., carrot_serv=NS(autoCurveSpeedLowerLimit=20),
           vision_curve_speed=NS(update=lambda *_a, **_kw: cap), vturn_display_target=123.)
  class SM(dict):
    logMonoTime = {'modelV2': 1}
  cs = NS(vEgo=20, vCluRatio=1., aEgo=0.)
  assert method(man, cs, SM(modelV2=None)) == cap
  assert man.vturn_display_target == expected


def test_missing_model_clears_endpoint_without_changing_held_control_cap():
  method = man_method('carrot_curve_speed', {'time': NS(monotonic=lambda: 1.)})
  man = NS(carrot_curve_speed_params=lambda: None, vturn_display_target=80.,
           vision_curve_speed=NS(update=lambda *_a: 100.))
  sm = NS(alive={'carState': True, 'modelV2': False}, valid={'carState': True, 'modelV2': False})
  assert method(man, sm) == 100.
  assert man.vturn_display_target == 0.


@pytest.mark.parametrize('curvatures', [[0., 0., 1., 0.], [1., 0., 0., 0.], [0., 0., 0., 1.]])
def test_route_endpoint_tracks_selected_downstream_target_and_clears_offroad(curvatures):
  curves = iter(curvatures)
  line = NS(length=10 * (len(curvatures) + 7), interpolate=lambda d: NS(x=d, y=0))
  method = man_method('carrot_navi_route', {
    'np': np, 'SHAPELY_AVAILABLE': True, 'LineString': lambda _p: line,
    'get_path_after_distance': lambda *_a: ([(0, 0), (300, 0)], 0, (0, 0)),
    'gps_to_relative_xy': lambda *a: a[0], 'calculate_curvature': lambda *_a: next(curves),
    'V_CURVE_LOOKUP_BP': [0., 1.], 'V_CRUVE_LOOKUP_VALS': [100., 20.],
  })
  man = NS(params=NS(get_bool=lambda _k: True), navd_active=True, navi_points_active=True,
           navi_points=[], navi_points_start_index=0, active_carrot_last=2, sm={'carState': NS(vEgo=0.)},
           carrot_serv=NS(active_carrot=2, vpPosPointLon=0., vpPosPointLat=0., bearing=0.,
                          nRoadLimitSpeed=0, autoNaviSpeedDecelRate=1., autoNaviSpeedCtrlEnd=2.))
  _, _, cap = method(man)
  assert man.route_display_target == 20.
  assert cap >= man.route_display_target
  assert (cap == 20.) == (curvatures[0] == 1.)
  man.params.get_bool = lambda _k: False
  assert method(man) == ([], [], 300)
  assert man.route_display_target == 0.


def turn_serv(monkeypatch, desire='turnRight', *, alive=True, valid=True, v_kph=28., **settings):
  # 12/17 Bolt EUV 9044720b: blinker right turns below 30 km/h with ATC off and the default 30 km/h curve floor.
  from openpilot.cereal import log
  settings = {'TurnSpeedControlMode': 2, 'AutoCurveSpeedLowerLimit': 30, 'AutoTurnControl': 0,
              'AutoTurnControlSpeedTurn': 20, **settings}
  serv, sm, pm, sent = make_serv(monkeypatch, **settings)
  sm['carState'] = car.CarState.new_message(vEgo=v_kph / 3.6, vCruise=40.)
  model = log.ModelDataV2.new_message()
  model.meta.desire = desire
  model.meta.desireState = [1.] + [0.] * 7
  sm['modelV2'] = model
  sm.alive = dict(sm.alive, modelV2=alive)
  sm.valid = {'modelV2': valid}
  sm.logMonoTime = {'modelV2': 0}
  return serv, sm, pm, sent


def publish_turn(serv, sm, pm, sent, vturn=25., at=None, desire=None, state=None):
  model = sm.get('modelV2')
  if at is not None:
    sm.logMonoTime['modelV2'] = int(at * 1e9)
  if desire is not None:
    model.meta.desire = desire
  if state is not None:
    model.meta.desireState = state
  serv.update_navi('', sm, pm, vturn, [], [], 300., 'gpsLocationExternal', vturn_target=vturn)
  return sent['carrotMan'].carrotMan


def state(left=0., right=0.):
  return [1. - left - right, left, right, 0., 0., 0., 0., 0.]


@pytest.mark.parametrize('desire', ['turnRight', 'turnLeft'])
def test_turn_desire_caps_speed_below_the_curve_floor(monkeypatch, desire):
  serv, sm, pm, sent = turn_serv(monkeypatch, desire)
  result = publish_turn(serv, sm, pm, sent)
  assert (result.desiredSource, result.desiredSpeed) == ('turn', 20)
  candidates = {c.source: c for c in result.decelerationCandidates}
  assert (candidates['turn'].speedKph, candidates['turn'].targetKph) == (20., 20.)


@pytest.mark.parametrize('desire,alive,valid,speed_turn', [
  ('none', True, True, 20), ('laneChangeRight', True, True, 20), ('keepRight', True, True, 20),
  ('turnRight', False, True, 20), ('turnRight', True, False, 20), ('turnRight', True, True, 0),
])
def test_no_turn_cap_without_a_live_turn_desire_or_when_off(monkeypatch, desire, alive, valid, speed_turn):
  serv, sm, pm, sent = turn_serv(monkeypatch, desire, alive=alive, valid=valid, AutoTurnControlSpeedTurn=speed_turn)
  result = publish_turn(serv, sm, pm, sent)
  # Only the floored vision curve is left, as before.
  assert (result.desiredSource, result.desiredSpeed) == ('vturn', 30)
  assert 'turn' not in {c.source for c in result.decelerationCandidates}


def test_turn_cap_without_model_in_submaster_keeps_old_behavior(monkeypatch):
  serv, sm, pm, sent = make_serv(monkeypatch, TurnSpeedControlMode=2, AutoCurveSpeedLowerLimit=30, AutoTurnControlSpeedTurn=20)
  result = publish_turn(serv, sm, pm, sent)
  assert (result.desiredSource, result.desiredSpeed) == ('vturn', 30)


@pytest.mark.parametrize('setting,cap', [(5, 15), (10, 15), (15, 15), (25, 25)])
def test_turn_cap_never_below_steering_speed(monkeypatch, setting, cap):
  # GM steering drops out below 10-11 km/h: the turn cap keeps 15 km/h whatever the setting (0 still turns it off).
  serv, sm, pm, sent = turn_serv(monkeypatch, AutoTurnControlSpeedTurn=setting)
  assert publish_turn(serv, sm, pm, sent, vturn=40.).desiredSpeed == cap


def test_turn_cap_applies_with_atc_lane_change_only_mode(monkeypatch):
  # ATC mode 1 (lane change, no slowdown) still slows for the turn itself; 0 in AutoTurnControlSpeedTurn turns it off.
  serv, sm, pm, sent = turn_serv(monkeypatch, AutoTurnControl=1)
  assert publish_turn(serv, sm, pm, sent).desiredSpeed == 20


def test_turn_cap_holds_while_the_model_keeps_turning_after_the_desire_drops(monkeypatch):
  # 12/17 Bolt EUV turn 2: the desire lasted 0.34 s (dropped past 80 degrees of wheel), the turn about 3 s.
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=37.65, state=state(right=0.15)).desiredSource == 'turn'
  # Desire gone, model state not yet up: held by the grace.
  assert publish_turn(serv, sm, pm, sent, at=38.0, desire='none', state=state(right=0.3)).desiredSource == 'turn'
  # Past the grace the model's own turn state holds it.
  for t, p in ((38.8, 0.9), (40.2, 1.0), (41.0, 0.6)):
    assert publish_turn(serv, sm, pm, sent, at=t, desire='none', state=state(right=p)).desiredSource == 'turn'
  # The turn is ending.
  assert publish_turn(serv, sm, pm, sent, at=41.2, desire='none', state=state(right=0.45)).desiredSource == 'vturn'
  # Only a new turn desire starts it again.
  assert publish_turn(serv, sm, pm, sent, at=41.3, desire='none', state=state(right=0.9)).desiredSource == 'vturn'


def test_turn_cap_follows_the_turn_side_and_ends_on_its_own_state(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, 'turnLeft')
  assert publish_turn(serv, sm, pm, sent, at=0., state=state(left=0.2)).desiredSource == 'turn'
  # The other side's state does not hold a left turn.
  assert publish_turn(serv, sm, pm, sent, at=1.5, desire='none', state=state(right=0.9)).desiredSource == 'vturn'


def test_turn_cap_ends_after_the_longest_turn(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=14.9, desire='none', state=state(right=1.)).desiredSource == 'turn'
  assert publish_turn(serv, sm, pm, sent, at=15.1, desire='none', state=state(right=1.)).desiredSource == 'vturn'


def test_turn_cap_ends_when_the_model_goes_stale(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  sm.alive = dict(sm.alive, modelV2=False)
  assert publish_turn(serv, sm, pm, sent, at=0.1).desiredSource == 'vturn'
  sm.alive = dict(sm.alive, modelV2=True)
  assert publish_turn(serv, sm, pm, sent, at=0.2, desire='none', state=state(right=1.)).desiredSource == 'vturn'


def test_accelerator_during_turn_cap_holds_current_speed(monkeypatch):
  serv, sm, pm, sent = turn_serv(monkeypatch, v_kph=28.)
  assert publish_turn(serv, sm, pm, sent, at=0.).desiredSource == 'turn'
  sm['carState'] = car.CarState.new_message(vEgo=25. / 3.6, vCruise=40., gasPressed=True)
  result = publish_turn(serv, sm, pm, sent, at=0.1)
  assert (result.desiredSource, result.desiredSpeed) == ('gas', 25)
  # The floor stays while the turn lasts, and goes with it.
  sm['carState'] = car.CarState.new_message(vEgo=26. / 3.6, vCruise=40.)
  assert publish_turn(serv, sm, pm, sent, at=0.2).desiredSource == 'gas'
  assert publish_turn(serv, sm, pm, sent, at=2.0, desire='none', state=state()).desiredSource == 'vturn'
