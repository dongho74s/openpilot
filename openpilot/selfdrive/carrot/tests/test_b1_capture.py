import json

from openpilot.selfdrive.carrot import b1_capture as cap


def test_shows_what_appeared_between_the_press_and_the_start():
  said = []
  cap.show([(1, 0x10242040, '00'), (2, 0x1022A040, 'aa'), (20, 0x10718040, '0002'), (20.1, 0x1028C080, 'dead'), (21, 0x10AAA0F1, '11'),
            (21.5, 0x1022A040, 'aa'), (26, 0x10242040, '02'), (40, 0x10000040, 'cc')], say=said.append)
  text = '\n'.join(said)
  new = text.split('== 그때')[1]
  assert '리모컨 20, 전원이나 원격시동 바뀜 26' in text
  assert '10718040 0002' in new and '10AAA0F1 11' in new and '(가림)' in new
  assert 'dead' not in text and '1022A040' not in new and '10000040' not in new


def test_nothing_heard():
  cap.show([], say=lambda s: None)


def test_reads_only_the_new_part(tmp_path):
  log = tmp_path / 'log'
  line = json.dumps({'wall': 105.5, 'id': 1, 'data': [1, 255]}) + '\n'
  log.write_text(line)
  size = log.stat().st_size
  log.write_text(line + 'broken\n' + line)
  assert cap.read(100, size, str(log)) == [(5.5, 1, '01ff')]


def test_waits_until_the_car_is_heard():
  ages, slept = [None, 200, 1], []
  assert cap.wait_for_signal(lambda: ages.pop(0), slept.append, lambda *a, **k: None) and len(slept) == 2
  assert not cap.wait_for_signal(lambda: 200, lambda s: None, lambda *a, **k: None)
