import os

from openpilot.selfdrive.carrot import b1_pin as p


def test_set_change_and_remove(tmp_path, capsys):
  def say(*answers):
    left = list(answers)
    return p.main(['x'], lambda _: left.pop(0), tmp_path)
  assert p.read(tmp_path) is None
  for bad in ('12345', 'abcdef', '111111', '1234567890123', ''):
    assert say(bad) == 1 and p.read(tmp_path) is None
  assert say('246810', '246811') == 1 and p.read(tmp_path) is None
  assert say('246810', '246810') == 0 and p.read(tmp_path) == '246810'
  assert os.stat(p.path(tmp_path)).st_mode & 0o777 == 0o600 and '246810' not in capsys.readouterr().out
  assert p.main(['x', 'off'], None, tmp_path) == 0 and p.read(tmp_path) is None


def test_gate_closes_after_wrong_tries(tmp_path):
  now = [100.]
  gate = p.Gate(lambda: now[0])
  assert gate.check('246810', tmp_path) == 'pin_unset'
  p.save('246810', tmp_path)
  assert gate.check('246810', tmp_path) is None
  for wrong in (None, '', 246810, '246811', '２４６８１０'):
    assert gate.check(wrong, tmp_path) == 'pin'
  assert gate.check('246810', tmp_path) == 'pin_wait'      # 맞아도 10분은 닫혀 있다
  now[0] += p.CLOSED_S
  assert gate.check('246810', tmp_path) is None
