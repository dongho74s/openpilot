from pathlib import Path
from types import SimpleNamespace as NS

from tools.signal_analysis.replay_signal_assist import planner_class, REPO
from openpilot.selfdrive.carrot.signal_assist import SignalAssist


def inputs(speed=0., distance=100., lead=False):
  return dict(carState=NS(vCluRatio=1., softHoldActive=0, vEgo=speed, aEgo=0., vEgoCluster=speed,
                         gasPressed=False, brakePressed=False, steeringAngleDeg=0., leftBlinker=False, rightBlinker=False),
              selfdriveState=NS(personality=1), radarState=NS(leadOne=NS(status=lead, dRel=10.), leadTwo=NS(status=False)),
              modelV2=NS(position=NS(x=[distance*i/32 for i in range(33)], y=[0.]*33),
                         velocity=NS(x=[speed]+[15.]*32), leadsV3=[]))


def run(p, sm, state, start=0., count=20):
  for i in range(count):
    t = start + i * .05
    obs = dict(timestamp=t, frame_id=round(t*20), session='same', tracks=[
      dict(id=1, box=[640, 250, 680, 270], state=state, age=0., observations=10, evidence={'raw': state})])
    p.update(sm, 80., 'acc', signal_observation=obs, signal_context=dict(now=t, enabled=True, valid=True, drive=True))


def planner_guarded():
  # Inject all three helpers so no file-backed runtime (and its Params
  # dependency) is constructed; this also runs on the VM without the
  # compiled params_pyx module.
  cls, _ = planner_class((REPO/'openpilot/selfdrive/carrot/carrot_functions.py').read_text(encoding='utf-8'))
  from openpilot.selfdrive.carrot.signal_start_guard import SignalStartGuard
  from openpilot.selfdrive.carrot.signal_stop_prepare import SignalStopPrepare
  return cls(SignalAssist(), SignalStartGuard(), SignalStopPrepare())


def start_observation(t, color='red'):
  # Same shape as the start-guard test helper; defined here so this file
  # does not import test_signal_start_guard (which imports this module).
  return dict(timestamp=t, frame_id=round(t*1000), session='camera',
              tracks=[dict(box=[640, 250, 680, 270], raw=color)])


def step_start(p, sm, t, color=None):
  if color is None:
    return p.update(sm, 80., 'acc')
  return p.update(sm, 80., 'acc',
                  start_observation=start_observation(t, color),
                  start_context=dict(now=t, enabled=True, valid=True, drive=True))


def test_model_green_flicker_cannot_release_rolling_stop():
  # Route 152 seg 45 (2026-12-09): the car decelerated correctly for a
  # yellow/red light, but at ~1.5 m/s, just before a full stop, the model
  # stop/start sign flickered to green and the plan flipped e2eStop ->
  # e2eCruise, so the car accelerated on its own. A model green alone must
  # never release a red-entered rolling stop; only a start-guard confirmed
  # green (or gas) may.
  p = planner_guarded()
  sm = inputs(speed=10., distance=40.)
  sm['modelV2'].velocity.x = [10.] + [0.] * 32
  t = 0.
  for _ in range(5):
    step_start(p, sm, t); t += .05
  assert p.xState.name == 'e2eStop'
  # Rolling at ~1.5 m/s; the model final speed rises again, so its
  # stop/start sign flickers to green with no confirmed green anywhere.
  sm['carState'].vEgo = 1.5
  sm['carState'].vEgoCluster = 1.5
  sm['modelV2'].velocity.x = [1.5] + [15.] * 32
  for _ in range(12):
    step_start(p, sm, t); t += .05
  assert p.trafficState.name == 'green'
  assert not p.signal_green_active
  assert p.xState.name == 'e2eStop'


def test_confirmed_green_releases_rolling_stop_after_model_flicker():
  # Same rolling stop, but this time the start guard has already confirmed
  # a green transition (same red-anchored housing, >=700 ms fresh). The
  # latch must open for that confirmed green -- and only after it confirms,
  # not while the model alone says green.
  p = planner_guarded()
  sm = inputs(speed=0., distance=3.)
  sm['modelV2'].velocity.x = [0.] * 33
  t = 0.
  # Fully stopped at red; the start guard holds the stop.
  for _ in range(8):
    step_start(p, sm, t, 'red'); t += .05
  assert p.xState.name == 'e2eStopped'
  assert p.start_decision.hold
  # Green confirms, the stop releases, and the car rolls slowly away.
  sm['carState'].vEgo = 1.0
  sm['carState'].vEgoCluster = 1.0
  sm['modelV2'].velocity.x = [1.0] + [15.] * 32
  for _ in range(30):
    step_start(p, sm, t, 'green'); t += .05
  assert p.xState.name == 'e2eCruise'
  assert p.signal_green_active
  # The camera loses the green (unknown) and the model flickers back to
  # red, so the car re-enters the rolling stop. The old confirmation has
  # lapsed, so it must stay stopped.
  sm['modelV2'].velocity.x = [1.0] + [0.] * 32
  for _ in range(15):
    step_start(p, sm, t, 'unknown'); t += .05
  assert p.xState.name == 'e2eStop'
  assert not p.signal_green_active
  # Green returns. The model alone says green first, but the latch holds
  # until the guard re-confirms it (~700 ms).
  sm['modelV2'].velocity.x = [1.0] + [15.] * 32
  for _ in range(10):
    step_start(p, sm, t, 'green'); t += .05
  assert p.trafficState.name == 'green'
  assert not p.signal_green_active
  assert p.xState.name == 'e2eStop'
  for _ in range(10):
    step_start(p, sm, t, 'green'); t += .05
  assert p.signal_green_active
  assert p.xState.name == 'e2eCruise'


def test_red_hold_wins_over_model_go_and_lead_handover():
  p = planner(); sm = inputs(lead=True)
  run(p, sm, 'red')
  assert p.xState.name == 'e2eStopped' and p.stop_dist == 0 and p.v_cruise == 0
  run(p, sm, 'unknown', 1.)
  assert p.xState.name == 'e2eStopped'


def test_moving_red_enters_existing_stop_and_speed_cap():
  p = planner(); sm = inputs(speed=10., distance=40.)
  run(p, sm, 'red')
  assert p.xState.name == 'e2eStop'
  assert 0 < p.stop_dist < 40. and p.v_cruise < 80/3.6
  assert 0 < p.comfort_brake <= 2.4


def test_green_does_not_force_departure_against_original_model():
  p = planner(); sm = inputs(distance=3.)
  sm['modelV2'].velocity.x = [0.] * 33
  run(p, sm, 'red')
  run(p, sm, 'green', 1.)
  assert not p.signal_decision.hold
  assert p.xState.name == 'e2eStopped' and p.v_cruise == 0


def test_driver_gas_releases_hold_through_original_override():
  p = planner(); sm = inputs()
  run(p, sm, 'red')
  sm['carState'].gasPressed = True
  run(p, sm, 'red', 1., 1)
  assert not p.signal_decision.hold and p.xState.name == 'e2eCruise'
