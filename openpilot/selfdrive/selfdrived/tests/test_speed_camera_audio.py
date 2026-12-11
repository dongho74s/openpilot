"""Speed-camera voice announcement.

SelfdriveD._update_speed_camera_voice watches carrotMan.xSpdDist/xSpdLimit
(the same SDI data the camera slowdown uses). When a camera comes within
500 m it rings the "앞에 카메라 있어요" voice (EventName.audioSpeedCamera
-> AudibleAlert.speedDown -> audio_speed_down.wav) exactly once per camera;
the latch resets when the target clears, so the next camera announces
again. Section-control zones (type 4) and speed bumps (type 22) are not
cameras and never ring.

The method is exercised by AST-extracting it from selfdrived.py, the same
way test_auto_overtake_audio.py tests update_auto_overtake_events without
device drivers.
"""
import ast
from pathlib import Path
from types import SimpleNamespace

from openpilot.cereal import log

ROOT = Path(__file__).resolve().parents[1]
EventName = log.OnroadEvent.EventName
SPEED_CAMERA_VOICE_M = 500


def load_method():
  tree = ast.parse((ROOT / 'selfdrived.py').read_text(encoding='utf8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'SelfdriveD')
  method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_update_speed_camera_voice')
  wrapper = ast.parse('def check(self): pass')
  wrapper.body[0].body = method.body
  ns = {'EventName': EventName, 'SPEED_CAMERA_VOICE_M': SPEED_CAMERA_VOICE_M}
  exec(compile(ast.fix_missing_locations(wrapper), '<speed camera audio>', 'exec'), ns)
  return ns['check']


_METHOD = load_method()


class FakeSM(dict):
  def __init__(self):
    super().__init__(
      carrotMan=SimpleNamespace(xSpdLimit=0, xSpdDist=0, xSpdType=-1),
    )
    self.alive = {'carrotMan': True}


def drive():
  return SimpleNamespace(sm=FakeSM(), events=set(), _speed_camera_announced=False)


def step(state, *, limit=0, dist=0, spd_type=-1, alive=True):
  """Feed one frame; returns True if the voice event rang."""
  state.sm['carrotMan'].xSpdLimit = limit
  state.sm['carrotMan'].xSpdDist = dist
  state.sm['carrotMan'].xSpdType = spd_type
  state.sm.alive['carrotMan'] = alive
  state.events.clear()
  _METHOD(state)
  return EventName.audioSpeedCamera in state.events


def test_no_camera_no_announcement():
  state = drive()
  assert not step(state)
  assert not step(state, limit=0, dist=400, spd_type=1)


def test_announces_once_in_range():
  state = drive()
  assert not step(state, limit=50, dist=600, spd_type=1)
  assert step(state, limit=50, dist=500, spd_type=1)
  assert not step(state, limit=50, dist=400, spd_type=1)
  assert not step(state, limit=50, dist=100, spd_type=1)


def test_next_camera_announces_again():
  state = drive()
  assert step(state, limit=50, dist=500, spd_type=1)
  assert not step(state, limit=50, dist=100, spd_type=1)
  # Passed: target clears, latch resets.
  assert not step(state, limit=0, dist=0, spd_type=-1)
  assert step(state, limit=80, dist=450, spd_type=1)


def test_section_and_bump_never_announce():
  state = drive()
  assert not step(state, limit=80, dist=400, spd_type=4)
  assert not step(state, limit=30, dist=400, spd_type=22)
  # A real camera right after still announces.
  assert step(state, limit=50, dist=400, spd_type=1)


def test_carrot_man_not_alive():
  state = drive()
  assert not step(state, limit=50, dist=400, spd_type=1, alive=False)
  assert step(state, limit=50, dist=400, spd_type=1, alive=True)
