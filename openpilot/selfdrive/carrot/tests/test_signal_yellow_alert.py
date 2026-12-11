"""Yellow-light pre-deceleration alert: one voice announcement + cluster HUD.

Voice: when a yellow preparation enters, the planner adds
EventName.audioSignalYellow (voice "노란불, 감속합니다") instead of the
generic trafficSignChanged beep. Red entry gets the red-stop voice
(EventName.audioSignalStop, "신호 정지") the same way, and a yellow->red
handover announces it too. The prepare module's entry latch fires once
per event, and a latch in carrot_functions.py keeps the red-stop voice
to once per stop sequence, so the voice never repeats for one stop
sequence. Highway (roadCategory 0/1) and Mode 0/1 never enter
preparation, so no voice fires there either.

Display: longitudinalPlan.signalPrepareKind (0 none, 1 yellow, 2 red)
reaches the cluster through the route parser, which lights the yellow
lamp in the top-centre traffic-light HUD even with no nav data.
"""
import ast
import wave
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car, log
from openpilot.selfdrive.carrot.signal_stop_prepare import SignalStopPrepare
from openpilot.selfdrive.carrot.tests.test_signal_road_policy import (
  SM,
  cruising,
  make_planner,
  update,
  update_yellow,
)
from openpilot.selfdrive.carrot.tests.test_signal_stop_prepare import observation
from tools.signal_analysis.replay_signal_assist import REPO

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert


def collect_sounds(p, sm, drive):
  """Drive the planner and collect the event names it raised, per frame."""
  sounds = []
  for t, fn in drive:
    fn(p, sm, t)
    sounds += list(p.events.events)
  return sounds


def test_yellow_entry_announces_once(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  sounds = collect_sounds(p, sm, [(100. + i * .05, update_yellow) for i in range(20)])
  assert p.prepare_decision.prepare_kind == 'yellow'
  assert p.xState.name == 'e2eStopPrepare'
  assert sounds.count('audioSignalYellow') == 1
  assert sounds.count('trafficSignChanged') == 0


def test_red_entry_announces_stop_voice(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  sounds = collect_sounds(p, sm, [(100. + i * .05, lambda p, sm, t: update(p, sm, t, red=True)) for i in range(20)])
  assert p.prepare_decision.prepare_kind == 'red'
  assert p.xState.name == 'e2eStopPrepare'
  assert sounds.count('audioSignalStop') == 1
  assert sounds.count('trafficSignChanged') == 0
  assert sounds.count('audioSignalYellow') == 0


def test_yellow_to_red_handover_does_not_repeat_voice(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  sounds = collect_sounds(p, sm, [(100. + i * .05, update_yellow) for i in range(20)])
  assert sounds.count('audioSignalYellow') == 1
  sounds += collect_sounds(p, sm, [(101. + i * .05, lambda p, sm, t: update(p, sm, t, red=True)) for i in range(20)])
  assert p.prepare_decision.prepare_kind == 'red'
  assert p.xState.name == 'e2eStopPrepare'
  assert sounds.count('audioSignalYellow') == 1
  assert sounds.count('trafficSignChanged') == 0
  # The handover is when the red stop is confirmed, so the red-stop
  # voice fires here too — exactly once for the whole stop sequence.
  assert sounds.count('audioSignalStop') == 1


def test_red_stop_voice_never_repeats_while_waiting(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  sounds = collect_sounds(p, sm, [(100. + i * .05, lambda p, sm, t: update(p, sm, t, red=True)) for i in range(40)])
  assert p.prepare_decision.prepare_kind == 'red'
  assert sounds.count('audioSignalStop') == 1
  assert sounds.count('trafficSignChanged') == 0


def test_red_stop_voice_announces_next_stop_again(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  # First red stop.
  sounds = collect_sounds(p, sm, [(100. + i * .05, lambda p, sm, t: update(p, sm, t, red=True)) for i in range(20)])
  assert sounds.count('audioSignalStop') == 1
  # Clear: no signal for 11 s, past the prepare module's 10 s cooldown,
  # so the preparation ends and the latch resets.
  sounds += collect_sounds(p, sm, [(101. + i * .05, lambda p, sm, t: update(p, sm, t, red=False)) for i in range(220)])
  assert sounds.count('audioSignalStop') == 1
  assert not p.prepare_decision.active
  # Next red stop announces again.
  sounds += collect_sounds(p, sm, [(112. + i * .05, lambda p, sm, t: update(p, sm, t, red=True)) for i in range(20)])
  assert p.prepare_decision.prepare_kind == 'red'
  assert sounds.count('audioSignalStop') == 2


def test_no_voice_when_prepare_disabled(monkeypatch):
  # Mode 0/1 (or a suspended road) never enters preparation: the prepare
  # update returns ineligible, so entered is False and no alert fires.
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(8))
  sounds = []
  for i in range(20):
    t = 100. + i * .05
    ctx = dict(now=t, enabled=False, valid=True, drive=True)
    p.update(sm, 85., 'acc', signal_context=ctx, start_context=ctx,
             signal_observation=None, start_observation=None,
             prepare_observation=observation(t, 'yellow'),
             prepare_context=dict(ctx, turning=False, geometry=lambda box: (30., 70.), actuate=False))
    sounds += list(p.events.events)
  assert not p.prepare_decision.active
  assert sounds == []


def test_no_voice_on_highway(monkeypatch):
  p, _ = make_planner(monkeypatch)
  sm = cruising(SM(0))
  sounds = collect_sounds(p, sm, [(100. + i * .05, update_yellow) for i in range(20)])
  assert p.signal_detection_suspended
  assert not p.prepare_decision.active
  assert sounds == []


def test_yellow_event_maps_to_yellow_voice():
  # events.py imports compiled messaging in this VM, so verify the mapping
  # structurally: audioSignalYellow must be an EngagementAlert (voice-only,
  # no on-screen text) around AudibleAlert.yellowSignal.
  source = (REPO / 'openpilot/selfdrive/selfdrived/events.py').read_text(encoding='utf-8')
  tree = ast.parse(source)
  events = None
  for node in tree.body:
    if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == 'EVENTS':
      events = node.value
    elif isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'EVENTS' for t in node.targets):
      events = node.value
  assert events is not None
  entry = None
  for key, value in zip(events.keys, events.values):
    if isinstance(key, ast.Attribute) and key.attr == 'audioSignalYellow':
      entry = value
  assert entry is not None, 'audioSignalYellow missing from EVENTS'
  warning = entry.keys[0]
  assert isinstance(warning, ast.Attribute) and warning.attr == 'WARNING'
  call = entry.values[0]
  assert isinstance(call, ast.Call) and call.func.id == 'EngagementAlert'
  alert = call.args[0]
  assert isinstance(alert, ast.Attribute) and alert.attr == 'yellowSignal'
  assert isinstance(alert.value, ast.Name) and alert.value.id == 'AudibleAlert'


def test_soundd_maps_yellow_voice_to_wav():
  source = (REPO / 'openpilot/selfdrive/ui/soundd.py').read_text(encoding='utf-8')
  tree = ast.parse(source)
  sound_list = None
  for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'sound_list' for t in node.targets):
      sound_list = node.value
    elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == 'sound_list':
      sound_list = node.value
  assert sound_list is not None
  entries = {}
  for key, value in zip(sound_list.keys, sound_list.values):
    entries[f'{key.value.id}.{key.attr}'] = value.elts[0].value
  assert entries['AudibleAlert.yellowSignal'] == 'audio_yellow_signal.wav'
  for sounds_dir in ('sounds', 'sounds_eng'):
    path = REPO / 'openpilot/selfdrive/assets' / sounds_dir / 'audio_yellow_signal.wav'
    assert path.exists(), path
    with wave.open(str(path), 'rb') as wav:
      assert wav.getsampwidth() == 2
      assert wav.getnchannels() == 1
      assert wav.getframerate() == 48000
      duration = wav.getnframes() / wav.getframerate()
      assert 1.0 <= duration <= 3.0, duration


def test_signal_stop_event_maps_to_traffic_error_voice():
  # Same structural check as the yellow voice: audioSignalStop must be
  # an EngagementAlert (voice-only, no on-screen text) around
  # AudibleAlert.trafficError.
  source = (REPO / 'openpilot/selfdrive/selfdrived/events.py').read_text(encoding='utf-8')
  tree = ast.parse(source)
  events = None
  for node in tree.body:
    if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == 'EVENTS':
      events = node.value
    elif isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'EVENTS' for t in node.targets):
      events = node.value
  assert events is not None
  entry = None
  for key, value in zip(events.keys, events.values):
    if isinstance(key, ast.Attribute) and key.attr == 'audioSignalStop':
      entry = value
  assert entry is not None, 'audioSignalStop missing from EVENTS'
  warning = entry.keys[0]
  assert isinstance(warning, ast.Attribute) and warning.attr == 'WARNING'
  call = entry.values[0]
  assert isinstance(call, ast.Call) and call.func.id == 'EngagementAlert'
  alert = call.args[0]
  assert isinstance(alert, ast.Attribute) and alert.attr == 'trafficError'
  assert isinstance(alert.value, ast.Name) and alert.value.id == 'AudibleAlert'


def test_soundd_maps_signal_stop_voice_to_wav():
  source = (REPO / 'openpilot/selfdrive/ui/soundd.py').read_text(encoding='utf-8')
  tree = ast.parse(source)
  sound_list = None
  for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'sound_list' for t in node.targets):
      sound_list = node.value
    elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == 'sound_list':
      sound_list = node.value
  assert sound_list is not None
  entries = {}
  for key, value in zip(sound_list.keys, sound_list.values):
    entries[f'{key.value.id}.{key.attr}'] = value.elts[0].value
  assert entries['AudibleAlert.trafficError'] == 'audio_signal_stop.wav'
  for sounds_dir in ('sounds', 'sounds_eng', 'sounds_chs'):
    path = REPO / 'openpilot/selfdrive/assets' / sounds_dir / 'audio_signal_stop.wav'
    assert path.exists(), path
    with wave.open(str(path), 'rb') as wav:
      assert wav.getsampwidth() == 2
      assert wav.getnchannels() == 1
      assert wav.getframerate() == 48000
      duration = wav.getnframes() / wav.getframerate()
      assert 1.0 <= duration <= 3.0, duration


def test_signal_prepare_kind_schema_values():
  # New capnp fields: the enum values and the planner->cluster channel.
  assert EventName.audioSignalYellow is not None
  assert AudibleAlert.yellowSignal is not None
  lp = log.LongitudinalPlan.new_message()
  for kind in (0, 1, 2):
    lp.signalPrepareKind = kind
    assert lp.signalPrepareKind == kind


def test_signal_prepare_kind_reaches_cluster_state():
  import sys
  sys.path.insert(0, str(REPO / 'openpilot/selfdrive/carrot/cluster'))
  from cluster_route_replay import RouteLogParser, frame_to_state
  parser = RouteLogParser()
  frame = parser._frame_from_car_state(NS(), 0.0)
  assert frame.signal_prepare_kind == 0
  assert frame_to_state(frame).signal_yellow_prepare is False

  parser._update_longitudinal_plan(NS(signalPrepareKind=1))
  frame = parser._frame_from_car_state(NS(), 1.0)
  assert frame.signal_prepare_kind == 1
  assert frame_to_state(frame).signal_yellow_prepare is True

  parser._update_longitudinal_plan(NS(signalPrepareKind=2))
  frame = parser._frame_from_car_state(NS(), 2.0)
  assert frame.signal_prepare_kind == 2
  assert frame_to_state(frame).signal_yellow_prepare is False

  # Old logs carry no such field: the last known kind is held, like
  # traffic_state, instead of inventing a new one.
  parser._update_longitudinal_plan(NS())
  frame = parser._frame_from_car_state(NS(), 3.0)
  assert frame.signal_prepare_kind == 2
  assert frame_to_state(frame).signal_yellow_prepare is False
