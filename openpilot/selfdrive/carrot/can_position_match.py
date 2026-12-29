"""주행 로그의 CAN에 앞차 위치(거리·상대속도·좌우)나 사각지대가 실려 있는지, 주행 모델이 본 앞차와 맞춰 찾는다 (차 주인 요청, 2026-12-29).

콤마에서 주차 중에: python -m openpilot.selfdrive.carrot.can_position_match [구간 수, 기본 20]
GM 정의표에 있는 저속 CAN 신호만 바로 풀어 보기: … can_position_match known

- 읽기만 한다. 차나 보드에 보내는 것이 없고, 주행이 시작되면 멈춘다.
- 화면에는 주소·비트 자리·맞는 정도만 나온다. rlog에는 와이파이 암호와 차대번호도 있어 CAN 내용은 찍지 않는다.
- 콤마가 듣는 고속 CAN(b0, b1, b2)과 B1 보드가 남긴 저속 CAN(low)을 모두 본다.

우연을 거르는 법: 앞차 거리는 내 속도를 따라가므로 속도로 설명되는 몫을 빼고, 짝수 분과 홀수 분에서 따로 맞아야 하며,
2초 동안의 변화도 함께 움직여야 한다. 계수기나 연료처럼 천천히 변하는 값은 마지막 조건에서 떨어진다.
"""
import os
import sys
from collections import Counter

import numpy as np

SAMPLE_S, CHANGE_S = 0.2, 2.0
FRESH_S = {'low': 3.0}            # 저속 CAN은 값이 바뀔 때나 1~2초마다 온다. 나머지는 1초
WIDTHS = range(6, 13)
MIN_ROWS = 300
LEVEL, CHANGE = 0.8, 0.4          # 이만큼은 맞아야 '유력'
TARGETS = ('distance', 'speed', 'side')
NAMES = {'distance': '앞차 거리(m)', 'speed': '앞차 상대속도(m/s)', 'side': '앞차 좌우(m)',
         'bsdL': '왼쪽 사각지대', 'bsdR': '오른쪽 사각지대', 'lead': '앞차 있음'}
CAMERA = set(range(0x420, 0x42D)) | set(range(0x440, 0x44D))
RADAR = set(range(0x460, 0x480))


class Samples:
  """SAMPLE_S마다 앞차와 그때까지 받은 CAN 값."""
  def __init__(self):
    self.t, self.block, self.ref = [], [], []
    self.rows, self.data = {}, {}     # 주소별: 몇 번째 표본인가, 8바이트씩
    self.latest = {}
    self.at, self.now = None, {'v': 0.0, 'bsdL': False, 'bsdR': False}

  def new_block(self):
    self.latest, self.at = {}, None

  def frame(self, t, key, data):
    if 0 < len(data) <= 8:
      self.latest[key] = (t, bytes(data).ljust(8, b'\0'))

  def sample(self, t, block, lead):
    """lead: (거리, 상대속도, 좌우) 또는 None."""
    if self.at is not None and t - self.at < SAMPLE_S - 0.01:
      return
    self.at = t
    n = len(self.t)
    self.t.append(t)
    self.block.append(block)
    self.ref.append((self.now['v'], *(lead or (np.nan,) * 3), lead is not None, self.now['bsdL'], self.now['bsdR']))
    for key, (seen, data) in self.latest.items():
      if t - seen < FRESH_S.get(key[0], 1.0):
        self.rows.setdefault(key, []).append(n)
        self.data.setdefault(key, bytearray()).extend(data)


def residual(basis, y):
  return y - basis @ np.linalg.lstsq(basis, y, rcond=None)[0]


def corr(a, b):
  a, b = a - a.mean(), b - b.mean()
  size = np.sqrt((a @ a) * (b @ b))
  return float(a @ b / size) if size > 1e-9 else 0.0


def speed_basis(v):
  return np.stack([np.ones_like(v), v, v * v, v < 0.5], 1).astype(float)


def agreement(x, y, v, t, block):
  """(값이 맞는 정도, 2초 변화가 맞는 정도): 짝수 분과 홀수 분 가운데 나쁜 쪽. 방향이 다르면 0."""
  levels, changes = [], []
  step = round(CHANGE_S / SAMPLE_S)
  for half in (0, 1):
    m = block % 2 == half
    if m.sum() < MIN_ROWS // 2:
      return 0.0, 0.0
    basis = speed_basis(v[m])
    levels.append(corr(residual(basis, x[m]), residual(basis, y[m])))
    xm, ym, tm = x[m], y[m], t[m]
    near = np.abs(tm[step:] - tm[:-step] - CHANGE_S) < 0.5
    changes.append(corr((xm[step:] - xm[:-step])[near], (ym[step:] - ym[:-step])[near]) if near.sum() > 50 else 0.0)
  if levels[0] * levels[1] <= 0:
    return 0.0, 0.0
  sign = np.sign(levels[0])
  return min(map(abs, levels)), max(0.0, min(sign * c for c in changes))


def fields(words, signed):
  """(첫 비트, 너비, 부호, 값). GM은 큰 자리가 앞(모토로라)."""
  moving = int(np.bitwise_or.reduce(words ^ words[0]))
  for width in WIDTHS:
    for start in range(65 - width):
      shift = 64 - start - width
      if not moving >> (shift + width - 1) & 1 and not signed:
        continue       # 맨 앞 비트가 안 변하면 더 좁은 자리와 같다
      if bin(moving >> shift & (1 << width) - 1).count('1') < 4:
        continue
      raw = (words >> np.uint64(shift) & np.uint64((1 << width) - 1)).astype(np.int64)
      yield start, width, False, raw
      if signed:
        yield start, width, True, raw - ((raw >> (width - 1)) << width)


def analyse(samples):
  """{이름: [결과]} 맞는 순서대로. 결과: dict(key, start, width, signed, level, change, scale, offset, error)."""
  t, block = np.array(samples.t), np.array(samples.block)
  ref = np.array(samples.ref, float).reshape(-1, 7)
  out = {name: [] for name in NAMES}
  for key, rows in samples.rows.items():
    rows = np.array(rows)
    words = np.frombuffer(bytes(samples.data[key]), '>u8').astype(np.uint64)
    if len(rows) < MIN_ROWS or (words == words[0]).all():
      continue
    v, lead = ref[rows, 0], ref[rows, 4] > 0
    for column, name in ((4, 'lead'), (5, 'bsdL'), (6, 'bsdR')):
      y = ref[rows, column]
      if 20 <= y.sum() <= len(y) - 20:
        best = max((abs(corr((words >> np.uint64(63 - b) & np.uint64(1)).astype(float), y)), b) for b in range(64))
        out[name].append({'key': key, 'start': best[1], 'width': 1, 'signed': False, 'level': best[0], 'change': best[0]})
    if lead.sum() < MIN_ROWS:
      continue
    words, rows, v = words[lead], rows[lead], v[lead]
    best = {}
    for start, width, signed, x in fields(words, True):
      top = (1 << width) - 1
      keep = np.ones(len(x), bool)
      for empty in ((0, top) if not signed else (-(top + 1) // 2, top // 2)):   # '없음'으로 흔히 쓰는 값
        m = x == empty
        if m.mean() > 0.02:
          keep &= ~m
      if keep.sum() < MIN_ROWS or np.ptp(x[keep]) < 8:
        continue
      xs, picked = x[keep].astype(float), rows[keep]
      # 표본의 1/5로 먼저 거른다
      few = slice(None, None, 5) if len(xs) > 5 * MIN_ROWS else slice(None)
      basis = speed_basis(v[keep][few])
      rx = residual(basis, xs[few])
      for i, name in enumerate(TARGETS):
        y = ref[picked, i + 1]
        if abs(corr(rx, y[few])) < 0.2:   # rx에는 속도 몫이 없어 y에서 뺄 필요가 없다
          continue
        level, change = agreement(xs, y, v[keep], t[picked], block[picked])
        score = min(level / LEVEL, change / CHANGE, 1.0) + 0.1 * (level + change) + 0.002 * width
        if score > best.get(name, (0,))[0]:
          scale, offset = np.polyfit(xs, y, 1)
          best[name] = (score, {'key': key, 'start': start, 'width': width, 'signed': signed, 'level': level, 'change': change,
                                'scale': scale, 'offset': offset, 'error': float(np.median(np.abs(xs * scale + offset - y)))})
    for name, (_, found) in best.items():
      out[name].append(found)
  for found in out.values():
    found.sort(key=lambda r: -min(r['level'] / LEVEL, r['change'] / CHANGE))
  return out


def likely(r):
  return r['level'] >= LEVEL and r['change'] >= (LEVEL if r['width'] == 1 else CHANGE)


def label(key):
  bus, address = key
  return f'{bus} 0x{address:X}'


def report(samples, found):
  ref = np.array(samples.ref, float).reshape(-1, 7)
  moving = int(((ref[:, 4] > 0) & (ref[:, 0] > 1.4)).sum())
  lines = [f"표본 {len(ref)}개, 앞차 있음 {int(ref[:, 4].sum())}, 그중 주행 중 {moving}, 사각지대 왼 {int(ref[:, 5].sum())} 오 {int(ref[:, 6].sum())}"]
  for bus, count in sorted(Counter(bus for bus, _ in samples.rows).items()):
    ids = {a for b, a in samples.rows if b == bus}
    stock = '' if bus == 'low' else f', 순정 카메라 물체 {len(ids & CAMERA)}개, 순정 레이더 물체 {len(ids & RADAR)}개'
    most = max(len(rows) for (b, _), rows in samples.rows.items() if b == bus)
    lines.append(f'{bus}: 주소 {count}개, 표본 {most}개{stock}')
  for name, title in NAMES.items():
    rows = found[name]
    count = sum(map(likely, rows))
    lines.append(f'[{title}] ' + (f'유력 {count}개' if count else '맞는 신호 없음'))
    for r in rows[:4]:
      place = f"{label(r['key'])} 비트 {r['start']}~{r['start'] + r['width'] - 1}{' 부호' if r['signed'] else ''}"
      fit = f", 1칸 {r['scale']:.4g} + {r['offset']:.4g}, 오차 {r['error']:.2f}" if 'scale' in r else ''
      lines.append(f"  {'*' if likely(r) else ' '} {place}: 값 {r['level']:.2f} 변화 {r['change']:.2f}{fit}")
  return '\n'.join(lines)


# ---- 정의를 아는 저속 CAN 신호 (opendbc gm_global_a_lowspeed_1818125.dbc). 끝 바이트는 보낸 장치라 보지 않는다 ----

KNOWN = (   # 이름, 주소 앞부분, 바이트, 오른쪽으로 밀 비트, 마스크, 1칸, 견줄 것
  ('앞차와의 거리 m (FlwDst)', 0x102340, 5, 0, 0xFF, 1.0, 'distance'),
  ('차간 시간 초 (FlwTme)', 0x102340, 4, 0, 0x7F, 0.1, 'headway'),
  ('앞차 표시 단계 (IndLvl)', 0x102340, 3, 0, 0x07, 1, 'distance'),
  ('앞차 표시 (VehAhdIndRq)', 0x102200, 7, 4, 0x0F, 1, 'lead'),
  ('왼쪽 사각지대', 0x1072C0, 0, 4, 1, 1, 'bsdL'),
  ('오른쪽 사각지대', 0x107320, 0, 0, 1, 1, 'bsdR'),
)


class Known:
  """띄엄띄엄 오는 신호라 다음 것이 올 때까지 마지막 값을 쓴다."""
  def __init__(self):
    self.frames, self.gaps, self.segments = Counter(), {}, {}
    self.latest, self.pairs = {}, {k[0]: [] for k in KNOWN}
    self.model, self.sent = [], []       # 이 구간: (초, 속도, 앞차 거리), (초, 순정이 잰 거리, 차간 시간)
    self.arrived = []                    # 온 순간끼리: (순정 거리, 모델 거리, 속도 km/h, 차간 시간)
    self.total, self.covered, self.seconds = 0, 0.0, 0.0

  def new_block(self):
    self.latest = {}

  def batch(self, t, frames, block):
    """한 번에 묶어 온 프레임들. 보드 시각으로 실제로 온 때를 되짚는다."""
    ages = [(frames[-1].board_ms - f.board_ms & 0xFFFFFFFF) / 1000 for f in frames]
    self.total += len(frames)
    self.covered += ages[0] if ages[0] < 10 else 0.0
    for f, age in zip(frames, ages, strict=True):
      if age < 10:
        self.frame(t - age, f.address, f.data, block)
        if f.address >> 8 == KNOWN[0][1] and len(f.data) > 5:
          self.sent.append((t - age, f.data[5], (f.data[4] & 0x7F) / 10))

  def end_block(self):
    if self.model:
      times = np.array([m[0] for m in self.model])
      self.seconds += times[-1] - times[0]
      for t, distance, headway in self.sent:
        i = int(np.abs(times - t).argmin())
        if abs(times[i] - t) < 0.3:
          self.arrived.append((distance, self.model[i][2], self.model[i][1] * 3.6, headway))
    self.model, self.sent = [], []

  def frame(self, t, address, data, block):
    head = address >> 8
    if any(k[1] == head for k in KNOWN):
      if head in self.latest:
        self.gaps.setdefault(head, []).append(t - self.latest[head][0])
      self.latest[head] = (t, bytes(data))
      self.frames[head] += 1
      self.segments.setdefault(head, set()).add(block)

  def sample(self, v, lead, bsd_l, bsd_r):
    truth = {'lead': lead is not None, 'bsdL': bsd_l, 'bsdR': bsd_r}
    if lead:
      truth['distance'] = lead[0]
      if v > 3:
        truth['headway'] = lead[0] / v
    for name, head, byte, shift, mask, scale, against in KNOWN:
      if against in truth and head in self.latest and len(self.latest[head][1]) > byte:
        self.pairs[name].append(((self.latest[head][1][byte] >> shift & mask) * scale, float(truth[against])))

  def report(self):
    lines = []
    for name, head, *_ in KNOWN:
      where = f'[{name}] 0x{head:X}xx'
      if not self.frames[head]:
        lines.append(f'{where}: 이 차에 안 옴')
        continue
      gap = float(np.median(self.gaps[head])) if self.gaps.get(head) else float('nan')
      lines.append(f'{where}: {self.frames[head]}번, {len(self.segments[head])}개 구간, 보통 {gap:.1f}초마다')
      pairs = np.array(self.pairs[name]).reshape(-1, 2)
      if not len(pairs):
        continue
      x, y = pairs.T
      common = ', '.join(f'{value:g}({n * 100 // len(x)}%)' for value, n in Counter(x.tolist()).most_common(4))
      lines.append(f'    표본 {len(x)}개, 값 {x.min():g}~{x.max():g}, 많은 값 {common}, 맞는 정도 {corr(x, y):.2f}')
      live = (x > 0) & (x < x.max())
      if name.endswith(('(FlwDst)', '(FlwTme)')) and live.sum() > 50:
        lines.append(f'    0과 최댓값 빼고 {int(live.sum())}개: 맞는 정도 {corr(x[live], y[live]):.2f}, '
                     + f'차이 가운데값 {np.median(np.abs(x[live] - y[live])):.1f}')
    if self.seconds:
      lines.append(f'[전송] 저속 CAN 초당 {self.total / self.seconds:.0f}개, 묶음이 덮은 시간 {self.covered * 100 / self.seconds:.0f}%')
    both = np.array([(d, m, v) for d, m, v, _ in self.arrived if d and m is not None], float).reshape(-1, 3)
    if len(both) > 5:
      gap = both[:, 0] - both[:, 1]
      lines.append(f'[온 순간끼리 비교] {len(both)}개, 맞는 정도 {corr(both[:, 0], both[:, 1]):.2f}, 차이 가운데값 {np.median(np.abs(gap)):.1f} m, '
                   + f'치우침 {np.median(gap):+.1f} m')
    lines.append('순정 거리/모델 거리/속도/차간 시간:')
    lines.append(' '.join(f"{d}/{'-' if m is None else f'{m:.0f}'}/{v:.0f}/{h:g}" for d, m, v, h in self.arrived))
    return '\n'.join(lines)


def feed_known(known, events, block):
  from openpilot.selfdrive.carrot import b1_log
  known.new_block()
  v, left, right, count = 0.0, False, False, 0
  for e in events:
    which = e.which()
    if which == b1_log.SERVICE:
      if got := b1_log.unpack(bytes(getattr(e, which))):     # 처음 한 번 오는 전체 값도 쓴다
        if got[0]:
          for f in got[1]:
            known.frame(e.logMonoTime * 1e-9, f.address, f.data, block)
        elif got[1]:
          known.batch(e.logMonoTime * 1e-9, got[1], block)
    elif which == 'carState':
      v, left, right = e.carState.vEgo, e.carState.leftBlindspot, e.carState.rightBlindspot
    elif which == 'radarState':
      count += 1
      lead = e.radarState.leadOne
      known.model.append((e.logMonoTime * 1e-9, v, lead.dRel if lead.status else None))
      if count % 4 == 0:
        known.sample(v, (lead.dRel, lead.vRel, lead.yRel) if lead.status else None, left, right)


# ---- 콤마의 로그 ----

def feed(samples, events, block):
  """rlog 한 구간. 저속 CAN은 묶여 늦게 오므로 다음 표본에 들어간다(최대 약 0.1초)."""
  from openpilot.selfdrive.carrot import b1_log
  samples.new_block()
  for e in events:
    which, t = e.which(), e.logMonoTime * 1e-9
    if which == 'can':
      for c in e.can:
        if c.src < 3:
          samples.frame(t, (f'b{c.src}', c.address), c.dat)
    elif which == b1_log.SERVICE:
      got = b1_log.unpack(bytes(getattr(e, which)))
      if got and not got[0]:
        for f in got[1]:
          samples.frame(t, ('low', f.address), f.data)
    elif which == 'carState':
      cs = e.carState
      samples.now.update(v=cs.vEgo, bsdL=cs.leftBlindspot, bsdR=cs.rightBlindspot)
    elif which == 'radarState':
      lead = e.radarState.leadOne
      samples.sample(t, block, (lead.dRel, lead.vRel, lead.yRel) if lead.status else None)


def busy_seconds(path, read_events):
  """이 구간에서 달리면서 앞차가 보인 정도(qlog로 가볍게)."""
  v = n = 0
  try:
    for e in read_events(path):
      if e.which() == 'carState':
        v = e.carState.vEgo
      elif e.which() == 'radarState':
        n += v > 1.4 and e.radarState.leadOne.status
  except Exception:
    pass
  return n


def has_low(path, read_events):
  """B1 보드의 저속 CAN이 이 구간 앞 20초에 있는가. 2026-12-29 전의 주행에는 남아 있지 않다."""
  from openpilot.selfdrive.carrot import b1_log
  first = None
  try:
    for e in read_events(path):
      if e.which() == b1_log.SERVICE and (got := b1_log.unpack(bytes(getattr(e, b1_log.SERVICE)))) and not got[0]:
        return True
      if e.which() == 'can':
        first = first or e.logMonoTime
        if e.logMonoTime - first > 20e9:
          break
  except Exception:
    pass
  return False


def main(argv):
  from openpilot.common.params import Params
  from openpilot.selfdrive.carrot.tuning_advice.extract import REALDATA, read_events
  only_known = argv[:1] == ['known']
  argv = argv[only_known:]
  count = int(argv[0]) if argv else 20
  params = Params()

  def parked():
    if params.get_bool('IsOnroad'):
      raise SystemExit('차가 켜져 있어 멈췄습니다. 주차하고 시동을 끈 뒤 다시 해 주세요.')
  parked()
  os.nice(19)
  segments = []
  for name in os.listdir(REALDATA):
    folder = os.path.join(REALDATA, name)
    if not os.path.isdir(folder) or any(f.endswith('.lock') for f in os.listdir(folder)):
      continue
    logs = [next((p for x in ('.zst', '') if os.path.exists(p := os.path.join(folder, kind + x))), None) for kind in ('qlog', 'rlog')]
    if all(logs):
      segments.append((os.path.getmtime(logs[1]), *logs))
  segments = sorted(segments)[-150:]
  print(f'구간 {len(segments)}개 가운데 앞차를 따라 달린 {count}개를 고르는 중…', file=sys.stderr, flush=True)
  ranked = []
  for _, qlog, rlog in segments:
    parked()
    ranked.append((busy_seconds(qlog, read_events), rlog))
  ranked = [r for r in sorted(ranked, reverse=True) if r[0] > 0]
  low = []
  for r in ranked:
    parked()
    if len(low) < count and has_low(r[1], read_events):
      low.append(r)
  print(f'저속 CAN이 들어 있는 구간 {len(low)}개' + ('' if low else ': 없어서 고속 CAN만 봅니다'), file=sys.stderr, flush=True)
  ranked = low or ranked[:count]
  samples, known = Samples(), Known()
  for i, (_, rlog) in enumerate(ranked):
    parked()
    print(f'읽는 중 {i + 1}/{len(ranked)}', file=sys.stderr, flush=True)
    try:
      if only_known:
        feed_known(known, read_events(rlog), i)
      else:
        feed(samples, read_events(rlog), i)
    except Exception as error:      # 전원이 끊겨 잘린 로그: 앞부분은 쓴다
      print(f'  끝이 잘린 구간({type(error).__name__})', file=sys.stderr)
    known.end_block()
  if only_known:
    print(known.report())
    return
  if len(samples.t) < MIN_ROWS:
    raise SystemExit('앞차를 따라 달린 로그가 모자랍니다.')
  print('맞춰 보는 중… 몇 분 걸릴 수 있습니다', file=sys.stderr, flush=True)
  parked()
  print(report(samples, analyse(samples)))


if __name__ == '__main__':
  main(sys.argv[1:])
