"""Cut-in voice announcement.

The cut-in path already existed: EventName.radarCutin
(events.py:1225) -> AudibleAlert.radarCutin, fired once per newly
detected cut-in vehicle by CutinAlertTracker (see
test_cutin_alert.py: the tracker only fires on a new candidate, never
repeats while the same vehicle stays alongside, and fires again for a
different vehicle). soundd used to play the Wayon `prompt` tone for it;
it now plays the "앞에 차 조심" voice (audio_radar_cutin.wav, count 1).

The wording is the final one the user chose ("앞에 차 조심",
2026-12-11); the provisional "끼어드는 차 조심하세요" was re-recorded.
No new event or capnp field was needed — only the sound file changed.
"""
import ast
import wave
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]


def _dict_from_source(path, name):
  tree = ast.parse((REPO / path).read_text(encoding='utf-8'))
  for node in tree.body:
    if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
      return node.value
    if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == name:
      return node.value
  raise AssertionError(f'{name} not found in {path}')


def test_radar_cutin_event_still_maps_to_radar_cutin_alert():
  # radarCutin is a full Alert (on-screen text "끼어드는 차량 감지",
  # 2 s) with AudibleAlert.radarCutin — not an EngagementAlert.
  events = _dict_from_source('openpilot/selfdrive/selfdrived/events.py', 'EVENTS')
  entry = None
  for key, value in zip(events.keys, events.values):
    if isinstance(key, ast.Attribute) and key.attr == 'radarCutin':
      entry = value
  assert entry is not None, 'radarCutin missing from EVENTS'
  call = entry.values[0]
  assert isinstance(call, ast.Call) and call.func.id == 'Alert'
  alert = [a for a in call.args if isinstance(a, ast.Attribute) and a.attr == 'radarCutin']
  assert len(alert) == 1
  assert isinstance(alert[0].value, ast.Name) and alert[0].value.id == 'AudibleAlert'


def test_soundd_maps_radar_cutin_to_voice():
  sound_list = _dict_from_source('openpilot/selfdrive/ui/soundd.py', 'sound_list')
  entries = {}
  for key, value in zip(sound_list.keys, sound_list.values):
    entries[f'{key.value.id}.{key.attr}'] = (value.elts[0].value, value.elts[1].value)
  assert entries['AudibleAlert.radarCutin'] == ('audio_radar_cutin.wav', 1)
  for sounds_dir in ('sounds', 'sounds_eng', 'sounds_chs'):
    path = REPO / 'openpilot/selfdrive/assets' / sounds_dir / 'audio_radar_cutin.wav'
    assert path.exists(), path
    with wave.open(str(path), 'rb') as wav:
      assert wav.getsampwidth() == 2
      assert wav.getnchannels() == 1
      assert wav.getframerate() == 48000
      duration = wav.getnframes() / wav.getframerate()
      assert 1.0 <= duration <= 3.0, duration
