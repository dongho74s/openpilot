"""Always Lateral for the current drive (CancelButtonMode 2 long cancel, user request 2026-12-06): card decides it
and sends it to controlsd in carState.alwaysLateral (selfdrive/car/cruise.py always_lateral_now)."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_controlsd_takes_always_lateral_from_card_in_car_state():
  # Codex review 2026-12-06 round 5: card's own decision goes over carState every frame; controlsd reads no setting
  capnp = (ROOT.parent / 'opendbc_repo' / 'opendbc' / 'car' / 'car.capnp').read_text(encoding='utf-8')
  assert re.search(r'^\s*alwaysLateral @\d+ :Bool;', capnp, re.M)
  controlsd = (ROOT / 'selfdrive' / 'controls' / 'controlsd.py').read_text(encoding='utf-8')
  assert 'lateral_enabled = driving_gear and CS.alwaysLateral and not model_switching' in controlsd
  assert 'AlwaysLateral"' not in controlsd
  card = (ROOT / 'selfdrive' / 'car' / 'card.py').read_text(encoding='utf-8')
  assert 'CS.alwaysLateral = self.v_cruise_helper.always_lateral_now()' in card


def test_this_drives_value_is_not_stored():
  # kept in card only, so nothing from an earlier drive can come back (Codex review 2026-12-06 rounds 1-6)
  keys = (ROOT / 'common' / 'params_keys.h').read_text(encoding='utf-8')
  assert '"AlwaysLateral"' in keys and '"AlwaysLateralDrive"' not in keys
  cruise = (ROOT / 'selfdrive' / 'car' / 'cruise.py').read_text(encoding='utf-8')
  assert 'self._always_lateral_saved = self.params.get_bool(ALWAYS_LATERAL_PARAM)' in cruise
  assert not re.search(r'put\w*\(ALWAYS_LATERAL_PARAM', cruise), 'the saved setting is never written'


def test_a_restarted_card_is_told_by_car_params_cleared_on_the_onroad_transition():
  # card.py reads CarParams before writing it: present means an earlier card of this drive reached its loop. That
  # holds only while manager clears it at manager start and on the onroad transition, before starting card
  keys = (ROOT / 'common' / 'params_keys.h').read_text(encoding='utf-8')
  m = re.search(r'\{"CarParams",\s*\{([^,}]+),\s*BYTES\s*\}\s*\}', keys)
  assert m and {f.strip() for f in m.group(1).split('|')} == {'CLEAR_ON_MANAGER_START', 'CLEAR_ON_ONROAD_TRANSITION'}
  manager = (ROOT / 'system' / 'manager' / 'manager.py').read_text(encoding='utf-8')
  loop = manager[manager.index('    if started and not started_prev:'):]
  assert loop.index('params.clear_all(ParamKeyFlag.CLEAR_ON_ONROAD_TRANSITION)') < loop.index('ensure_running(')
  writers = [p for p in (ROOT / 'selfdrive').rglob('*.py') if 'test' not in p.parts[-2] and
             re.search(r'\.put\w*\("CarParams",', p.read_text(encoding='utf-8', errors='ignore'))]
  assert {p.relative_to(ROOT).as_posix() for p in writers} <= {'selfdrive/car/card.py', 'selfdrive/debug/uiview.py',
                                                              'selfdrive/test/process_replay/process_replay.py'}
