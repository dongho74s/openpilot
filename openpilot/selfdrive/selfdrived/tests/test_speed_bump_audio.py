"""Speed-bump voice announcement.

SelfdriveD._update_speed_bump_voice watches carrotMan.xSpdDist/xSpdLimit
(the same SDI data the bump slowdown uses). When a speed bump (type 22)
comes within 150 m it rings the "방지턱 조심" voice
(EventName.audioSpeedBump -> AudibleAlert.stopping -> audio_speed_bump.wav)
exactly once per bump; the latch resets when the target clears, so the
next bump announces again. Cameras (type 1) and section-control zones
(type 4) are not bumps and never ring here.

The 150 m distance: the bump slowdown (AutoNaviSpeedBumpTime, default 1 s
to reach the 35 km/h bump speed) starts roughly 50-120 m out at city and
main-road speeds (60-80 km/h), so 150 m announces a few seconds before
the car starts slowing, with the ~1.5 s voice finished well before the
bump. At 30 km/h it is ~18 s ahead — early, but the announcement is
informational and the latch keeps it to once per bump.

The method is exercised by AST-extracting it from selfdrived.py, the same
way test_speed_camera_audio.py tests _update_speed_camera_voice without
device drivers.
"""
import ast
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import car, log

ROOT = Path(__file__).resolve().parents[1]
REPO = Path(__file__).resolve().parents[4]
EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
SPEED_BUMP_VOICE_M = 150


def load_method():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_update_speed_bump_voice')
  wrapper = ast.parse('def check(self): pass')
  wrapper.body[0].body = method.body
  ns = {'EventName': EventName, 'SPEED_BUMP_VOICE_M': SPEED_BUMP_VOICE_M}
  exec(compile(ast.fix_missing_locations(wrapper), '<speed bump audio>', 'exec'), ns)
  return ns['check']


_METHOD = load_method()


class FakeSM(dict):
  def __init__(self):
    super().__init__(
      carrotMan=SimpleNamespace(xSpdLimit=0, xSpdDist=0, xSpdType=-1),
    )
    self.alive = {'carrotMan': True}


def drive():
  return SimpleNamespace(sm=FakeSM(), events=set(), _speed_bump_announced=False)


def step(state, *, limit=0, dist=0, spd_type=-1, alive=True):
  """Feed one frame; returns True if the voice event rang."""
  state.sm['carrotMan'].xSpdLimit = limit
  state.sm['carrotMan'].xSpdDist = dist
  state.sm['carrotMan'].xSpdType = spd_type
  state.sm.alive['carrotMan'] = alive
  state.events.clear()
  _METHOD(state)
  return EventName.audioSpeedBump in state.events


def test_no_bump_no_announcement():
  state = drive()
  assert not step(state)
  assert not step(state, limit=0, dist=100, spd_type=22)


def test_announces_once_in_range():
  state = drive()
  assert not step(state, limit=30, dist=200, spd_type=22)
  assert step(state, limit=30, dist=150, spd_type=22)
  assert not step(state, limit=30, dist=100, spd_type=22)
  assert not step(state, limit=30, dist=50, spd_type=22)


def test_next_bump_announces_again():
  state = drive()
  assert step(state, limit=30, dist=150, spd_type=22)
  assert not step(state, limit=30, dist=50, spd_type=22)
  # Passed: target clears, latch resets.
  assert not step(state, limit=0, dist=0, spd_type=-1)
  assert step(state, limit=30, dist=140, spd_type=22)


def test_only_type_22_announces():
  state = drive()
  assert not step(state, limit=50, dist=100, spd_type=1)
  assert not step(state, limit=80, dist=100, spd_type=4)
  # A real bump right after still announces.
  assert step(state, limit=30, dist=100, spd_type=22)


def test_carrot_man_not_alive():
  state = drive()
  assert not step(state, limit=30, dist=100, spd_type=22, alive=False)
  assert step(state, limit=30, dist=100, spd_type=22, alive=True)


def test_bump_event_maps_to_stopping_voice():
  # events.py imports compiled messaging in this VM, so verify the mapping
  # structurally: audioSpeedBump must be an EngagementAlert (voice-only,
  # no on-screen text) around AudibleAlert.stopping.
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
    if isinstance(key, ast.Attribute) and key.attr == 'audioSpeedBump':
      entry = value
  assert entry is not None, 'audioSpeedBump missing from EVENTS'
  warning = entry.keys[0]
  assert isinstance(warning, ast.Attribute) and warning.attr == 'WARNING'
  call = entry.values[0]
  assert isinstance(call, ast.Call) and call.func.id == 'EngagementAlert'
  alert = call.args[0]
  assert isinstance(alert, ast.Attribute) and alert.attr == 'stopping'
  assert isinstance(alert.value, ast.Name) and alert.value.id == 'AudibleAlert'


def test_soundd_maps_bump_voice_to_wav():
  import wave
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
  assert entries['AudibleAlert.stopping'] == 'audio_speed_bump.wav'
  for sounds_dir in ('sounds', 'sounds_eng', 'sounds_chs'):
    path = REPO / 'openpilot/selfdrive/assets' / sounds_dir / 'audio_speed_bump.wav'
    assert path.exists(), path
    with wave.open(str(path), 'rb') as wav:
      assert wav.getsampwidth() == 2
      assert wav.getnchannels() == 1
      assert wav.getframerate() == 48000
      duration = wav.getnframes() / wav.getframerate()
      assert 1.0 <= duration <= 3.0, duration
