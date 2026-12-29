"""can_position_match: finds a planted lead position in CAN, finds none where there is none, reads a real log layout."""
import random
import sys
import types

import numpy as np
import pytest

from openpilot.selfdrive.carrot import can_position_match as M


def put(word, start, width, value):
  return word | (int(value) & ((1 << width) - 1)) << (64 - start - width)


def drive(seed, blocks=8, seconds=60):
  """(block, t, own speed m/s, distance, relative speed, side), 5 a second: a lead that brakes and pulls away."""
  rng = random.Random(seed)
  for block in range(blocks):
    v, d, rel, side = 12.0, 25.0, 0.0, 0.0
    for i in range(seconds * 5):
      rel += rng.gauss(0, 0.35) - 0.03 * rel - 0.004 * (d - 1.6 * v - 4)
      d = max(3.0, d + rel * 0.2)
      v = min(28.0, max(0.0, v + 0.02 * (d - 1.6 * v - 4) + rng.gauss(0, 0.05)))
      side = 0.98 * side + rng.gauss(0, 0.1)
      yield block, 1000 * block + i * 0.2, v, d, rel, side


def words(rng, t, v, d, rel, side, planted, state):
  state['walk'] = min(4095, max(0, state.get('walk', 2000) + rng.randint(-8, 8)))
  state['count'] = state.get('count', 0) + 1
  yield 'b0', 0x3E9, put(put(0, 1, 15, v * 230), 32, 16, v * 230)
  yield 'b0', 0x500, put(put(put(0, 4, 12, state['walk']), 20, 12, state['count'] // 20), 40, 16, rng.getrandbits(16))
  yield 'b2', 0x501, put(0, 8, 10, 3 * v + rng.gauss(0, 3))      # follows our speed as a lead's distance does
  if planted:
    yield 'low', 0x10300123, put(put(put(rng.getrandbits(3), 3, 11, (d + rng.gauss(0, 1)) / 0.1),
                                     18, 11, (rel + rng.gauss(0, 0.3)) / 0.05), 32, 10, (side + rng.gauss(0, 0.1)) / 0.02)


@pytest.mark.parametrize('planted', [True, False])
def test_match(planted):
  rng, state, samples, last = random.Random(3), {}, M.Samples(), None
  for block, t, v, d, rel, side in drive(1):
    if block != last:
      samples.new_block()
      last = block
    samples.now['v'] = v
    for bus, address, word in words(rng, t, v, d, rel, side, planted, state):
      samples.frame(t, (bus, address), word.to_bytes(8, 'big'))
    samples.sample(t, block, (d, rel, side))
  found = M.analyse(samples)
  for name in M.TARGETS:
    assert [r['key'] for r in found[name] if M.likely(r)] == ([('low', 0x10300123)] if planted else []), name
  if planted:
    best = found['distance'][0]
    assert best['error'] < 1.5 and best['scale'] == pytest.approx(0.1 * 2 ** (14 - best['start'] - best['width']), rel=0.1)


def test_reads_logs_and_prints_no_payload(tmp_path, monkeypatch, capsys):
  from openpilot.cereal import log
  from openpilot.selfdrive.carrot import b1_log
  from openpilot.selfdrive.carrot.b1_can import Frame
  from openpilot.selfdrive.carrot.tuning_advice import extract
  rng, state = random.Random(5), {}
  out = {}
  for block, t, v, d, rel, side in drive(2, blocks=4, seconds=50):
    q, r = out.setdefault(block, ([], []))
    ns = int((t + 1) * 1e9)
    cs = log.Event.new_message(logMonoTime=ns)
    cs.init('carState').vEgo = v
    rs = log.Event.new_message(logMonoTime=ns + 3)
    lead = rs.init('radarState').init('leadOne')
    lead.status, lead.dRel, lead.vRel, lead.yRel = True, d, rel, side
    frames = list(words(rng, t, v, d, rel, side, True, state))
    can = log.Event.new_message(logMonoTime=ns + 1)
    items = can.init('can', len(frames))
    for item, (bus, address, word) in zip(items, frames, strict=True):
      item.address, item.dat, item.src = address, word.to_bytes(8, 'big'), int(bus[1:]) if bus != 'low' else 130
    low = log.Event.new_message(logMonoTime=ns + 2)
    setattr(low, b1_log.SERVICE, b1_log.pack(
      [Frame(address, word.to_bytes(8, 'big'), True, False, 1, 1) for bus, address, word in frames if bus == 'low'], False))
    q += [cs.to_bytes(), rs.to_bytes()]
    r += [cs.to_bytes(), can.to_bytes(), low.to_bytes(), rs.to_bytes()]
  for block, (q, r) in out.items():
    folder = tmp_path / f'00000001--abc--{block}'
    folder.mkdir()
    (folder / 'qlog').write_bytes(b''.join(q))
    (folder / 'rlog').write_bytes(b''.join(r) + (r[0][:20] if block == 3 else b''))    # one cut off
  # a busier drive from before the low-speed CAN was logged must not push the others out
  old = tmp_path / '00000000--old--0'
  old.mkdir()
  (old / 'qlog').write_bytes(b''.join(out[0][0] * 3))
  (old / 'rlog').write_bytes(b''.join(m for i, m in enumerate(out[0][1]) if i % 4 != 2))
  recording = tmp_path / '00000001--abc--4'
  recording.mkdir()
  (recording / 'rlog.lock').write_text('')
  monkeypatch.setattr(extract, 'REALDATA', str(tmp_path))
  monkeypatch.setattr(M.os, 'nice', lambda _n: 0)
  on = [False]
  monkeypatch.setitem(sys.modules, 'openpilot.common.params', types.SimpleNamespace(
    Params=lambda: types.SimpleNamespace(get_bool=lambda _k: on[0])))
  M.main([])
  text, progress = capsys.readouterr()
  assert '저속 CAN이 들어 있는 구간 4개' in progress and 'low: 주소 1개, 표본 1000개' in text
  assert '* low 0x10300123' in text and '표본 1000개' in text
  assert 'b1' not in text and 'b130' not in text
  M.main(['known'])
  assert '0x102340xx: 이 차에 안 옴' in capsys.readouterr().out
  on[0] = True
  with pytest.raises(SystemExit):
    M.main([])


def test_still_values_do_not_match():
  assert M.corr(np.ones(5), np.arange(5.0)) == 0.0


def test_known_signals_sent_only_now_and_then():
  """The DBC's places, and frames 5 s apart: the last value holds."""
  import re
  from pathlib import Path
  dbc = (Path(M.__file__).parents[3] / 'opendbc_repo/opendbc/dbc/gm_global_a_lowspeed_1818125.dbc').read_text(errors='replace')
  for signal, message, head, byte, shift, mask in (
      ('VADIR_FlwDst', 'FCA_VisionBased_Info_LS', *M.KNOWN[0][1:5]), ('VADIR_FlwTme', 'FCA_VisionBased_Info_LS', *M.KNOWN[1][1:5]),
      ('FOAI_VehAhdIndRq', 'ACC_YawRate_Information_LS', *M.KNOWN[3][1:5]),
      ('LftLnChgThrt', 'Side_Blind_Zone_Alert_Status', *M.KNOWN[4][1:5]), ('RgtLnChgThrt', 'Lane_Change_Threat_LS', *M.KNOWN[5][1:5])):
    ident, body = re.search(rf'BO_ (\d+) {message}: (.*?)\n\n', dbc, re.S).groups()
    assert (int(ident) & 0xFFFFFF) >> 8 == head & 0xFFFF, signal
    start, size = map(int, re.search(rf' {signal} : (\d+)\|(\d+)@0', body).groups())
    assert (start // 8, start % 8 - size + 1, (1 << size) - 1) == (byte, shift, mask), signal
  known, distance = M.Known(), 30.0
  for i in range(3000):
    distance = 30 + 20 * np.sin(i / 300)
    lit = i // 200 % 2 == 1
    if i % 25 == 0:
      known.frame(i * 0.2, 0x10234058, bytes([0, 0, 0, 2, 15, round(distance)]), 0)
    if i % 200 == 0:
      known.frame(i * 0.2, 0x1072C0B9, bytes([16 if lit else 0, 0]), 0)
    known.sample(15.0, (distance, 0, 0), lit, False)
  text = known.report()
  assert '보통 5.0초마다' in text and re.search(r'왼쪽 사각지대.*\n.*맞는 정도 1.00', text)
  assert float(re.search(r'차이 가운데값 (\S+)', text)[1]) < 3


def test_known_distance_is_compared_when_it_was_sent():
  """A batch arrives up to a second late: each frame counts at the board's own time."""
  from openpilot.selfdrive.carrot.b1_can import Frame
  known = M.Known()
  known.new_block()
  for i in range(1200):       # closing at 5 m/s, then away
    t = i * 0.05
    known.model.append((t, 10.0, 50 - 5 * (t % 8)))
  for start in range(2, 58, 2):
    known.batch(start + 1.0, [Frame(0x10234058, bytes([0, 0, 0, 1, 20, round(50 - 5 * (start % 8))]), True, False, 1, start * 1000),
                              Frame(0x10220040, bytes(8), True, False, 2, start * 1000 + 1000)], 0)
  known.end_block()
  text = known.report()
  assert '28개, 맞는 정도 1.00, 차이 가운데값 0.0 m' in text and '묶음이 덮은 시간 47%' in text and '40/40/36/2' in text
