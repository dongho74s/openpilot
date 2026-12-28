"""The last step before a drawing goes out: nothing in it jumps. What is told anew is compared with what was told before, moved on
by the car's own way since; small differences pass, larger ones are spread over some looks. Nothing comes or goes at once."""
import numpy as np

from openpilot.selfdrive.carrot.road_marks.crossroads import ON
from openpilot.selfdrive.carrot.road_marks.edges import BESIDE
from openpilot.selfdrive.carrot.road_marks.ways import along as leading

KERBS = 'leftEdge', 'rightEdge'
LOOK = .1                             # s; all steps are for this long
MOVE = .1                             # m a thing may slip over the ground
SLIP = .3                             # and what begins or ends ahead
FAR = .005                            # and the way, more for each metre ahead
PART = .2                             # of a large difference at once
FADE = .2                             # of an alpha
END = 12.                             # m the end of the road comes closer, until it is there
NONE = 100.                           # it is as far as nothing is drawn any more
OTHER = 2                             # lanes to the side at once: that is another road
TOUCH = .5                            # m a corner may slip to stay at its kerb
SAME = 4.                             # m from a corner to the kerb: farther away it is the kerb of another road
ACROSS = 1.5                          # a way that goes more to the side than that is no longer the one ahead
OUTER = 2                             # points of a side road beyond its corner (Crossroads.place)


def part(steps):
  return 1 - (1 - PART) ** steps


def toward(was, new, step, steps):
  """from was to new, no more than the step or a part of the way"""
  gap = np.subtract(new, was)
  most = np.maximum(step * steps, part(steps) * np.abs(gap))
  return was + np.clip(gap, -most, most)


def pairs(flat):
  return np.array(flat, float).reshape(-1, 2) * (1, -1)          # y left positive, as the poses have it


def flat(points):
  return (points * (1, -1)).round(3).ravel().tolist()


def beside(line, wide, x):
  """m that it is to the right of the middle of the lane, at places ahead, and how much of it is there"""
  y, bends = np.full(len(x), (line['place'] - .5) * wide), line.get('bends') or ()
  if bends:
    y += np.interp(x, [v for k in range(0, len(bends), 4) for v in bends[k:k + 2]], [v for k in range(0, len(bends), 4) for v in bends[k + 2:k + 4]])
  begin, end = (line.get(name) or 0. for name in ('begin', 'end'))
  return y, np.where((x >= begin) & (x <= end) if begin or end else True, min(line['alpha'], 1.), 0.)


def least(lines, wide, x):
  """m from the middle of the lane to the kerb on the left and on the right, at least: beside the last line, as far as that is shown"""
  out = []
  for sign in (-1, 1):
    at = np.full(len(x), -wide / 2)               # that of the other side
    for line in sorted(lines, key=lambda line: sign * line['place']):
      y, share = beside(line, wide, x)
      at += share * np.maximum(sign * y - at, 0)
    out.append(at + BESIDE)
  return out


def reshaped(was, new, steps, gone):
  """a line that begins, ends or goes over to another place somewhere ahead: that comes nearer as the car goes, and may slip a little"""
  names = [k for k in ('begin', 'end') if was.get(k)]
  old = dict(was, **{k: was[k] - gone if abs(was[k]) < 900 else was[k] for k in names})
  if was.get('bends'):
    old['bends'] = [v - gone * (n % 4 < 2) for n, v in enumerate(was['bends'])]
  if new is None:
    return old
  new = dict(new)
  for k in names:
    if new.get(k) and abs(new[k]) < 900 and abs(old[k]) < 900:
      new[k] = round(float(toward(old[k], new[k], SLIP, steps)), 2)
  a, b = old.get('bends') or [], new.get('bends') or []
  if a and len(a) == len(b) and np.allclose(np.sign(a[2::4] + a[3::4]), np.sign(b[2::4] + b[3::4])):
    new['bends'] = toward(np.array(a), np.array(b), SLIP, steps).round(2).tolist()
  return new


def opened(a, b, share):
  return [(a + b) / 2 - (b - a) / 2 * share, (a + b) / 2 + (b - a) / 2 * share]


def pushed(mark, along, gap):
  """it, so much farther to the right as the lane is shown there"""
  p = pairs(mark['xy'])
  return dict(mark, xy=flat(np.column_stack([p[:, 0], p[:, 1] + np.interp(p[:, 0], along, gap)])))


class End:
  """a place ahead from which on there is nothing: it comes from afar and goes there again"""
  def __init__(self, at=None):
    self.at, self.there = NONE if at is None else at, at is not None

  def __call__(self, new, steps, gone):
    if self.at < NONE:
      self.at -= gone
    self.there = self.there and new is not None
    self.at = float(toward(self.at, NONE if new is None else new, MOVE if self.there else END, steps))
    self.there = self.there or self.at == new
    return self.at if self.at < NONE - 1 else None


class Calm:
  def __init__(self):
    self.reset()

  def reset(self):
    self.time = self.pose = self.way = None
    self.lines, self.things, self.gaps, self.end, self.last, self.off = {}, {}, [], End(), End(), {}

  def __call__(self, told, marks, along):
    """told: what Tidy.tell gives; marks: RoadMarks, for where the car is"""
    now, pose = marks.time or 0., marks.pose.copy()
    if self.time is None or not 0 <= now - self.time < .5 or np.hypot(*(pose - self.pose)[:2]) > 25 or self.another(told, marks, along):
      self.reset()
      self.time, self.pose = now, pose
      self.first(told, marks, along)
      return told
    steps, self.time = max((now - self.time) / LOOK, 0.), now
    gone = -float(marks.ahead(self.pose[:2])[0])  # m ahead; back, when it is less than nothing
    self.pose = pose
    told, was = dict(told), told['center']
    self.middle(told, marks, along, steps, gone)
    if told['center']:                            # hatched ground is one piece, and goes with the lines: not one corner of it after the other
      gap = pairs(told['center'])[:, 1] - pairs(was)[:, 1]
      told['marks'] = [pushed(o, along, gap) if o['kind'] == 'hatch' else o for o in told['marks']]
    told['marks'] = self.follow('marks', told['marks'], marks, steps, ('xy',))
    told['posts'] = [dict({k: v for k, v in p.items() if k != 'xy'}, x=p['xy'][0], y=p['xy'][1]) for p in self.follow(
      'posts', [dict(p, xy=[p['x'], p['y']]) for p in told['posts']], marks, steps, ('xy',))]
    still = {side['id'] for side in told['sides']}
    told['sides'] = self.touch(told, self.follow('sides', told['sides'], marks, steps, ('near', 'far', 'inner')), still, along, steps)
    told['open'] = self.holes(told['open'], steps, gone)
    if told['center']:
      end = self.end(told['roadEnd'] or None, steps, gone)
      told['roadEnd'] = 0. if end is None else round(end, 2) or .01
      told['leftOpen'], told['rightOpen'] = self.kerbs(told, end, along)
    else:                                         # a T-junction in a turn: that is only yes or no
      self.end, told['leftOpen'], told['rightOpen'] = End(), [], []
    return told

  def first(self, told, marks, along):
    """the state after a drawing that went out as it was"""
    self.keep(told, marks, along)
    for kind, names in (('marks', ('xy',)), ('sides', ('near', 'far', 'inner'))):
      self.things[kind] = {o['id']: (o, {k: marks.world(*pairs(o[k]).T) for k in names}) for o in told[kind]}
    self.things['posts'] = {p['id']: (dict(p, xy=[p['x'], p['y']]), {'xy': marks.world(*pairs([p['x'], p['y']]).T)}) for p in told['posts']}
    ranges = list(zip(told['open'][::2], told['open'][1::2], strict=True))
    self.gaps = [[a, b, 1.] for a, b in ranges if b < ON]
    self.off = {(side['id'], name): np.zeros(2) for side in told['sides'] for name in ('near', 'far')}
    self.last, self.end = End(next((a for a, b in ranges if b >= ON), None)), End(told['roadEnd'] or None)

  def keep(self, told, marks, along):
    self.lines = {line['place']: line for line in told['lines']}
    if told['center']:
      self.way = marks.world(*pairs(told['center']).T), {k + a: np.array(told[k + a]) for k in KERBS for a in ('', 'Alpha') if k + a in told}
    else:
      self.way = None

  # ---- the way, its lines and kerbs ----
  def before(self, told, marks, along):
    """(the way as it was shown, by what is now so far ahead; how many lanes that is to the side of what is told), or None"""
    if not told['center'] or self.way is None:
      return None
    p = leading(marks.ahead(self.way[0]))
    if len(p) < 4:
      return None
    end = p[-1] + (p[-1] - p[-2]) * 20
    was = np.interp(along, np.append(p[:, 0], end[0]), np.append(p[:, 1], end[1]))
    aside = float(np.interp(8., along, pairs(told['center'])[:, 1] - was))
    return was, round(aside / told['laneWidth']) if told['laneWidth'] else 0

  def another(self, told, marks, along):
    before = self.before(told, marks, along)
    return before is not None and abs(before[1]) > OTHER

  def middle(self, told, marks, along, steps, gone):
    before, kept = self.before(told, marks, along), None
    if told['center'] and self.way is not None:
      if before is not None:
        (was, n), edges = before, self.way[1]
        new, wide = pairs(told['center'])[:, 1], told['laneWidth']
        was = was + n * wide                      # counted from another lane now
        self.lines = {k + n: line for k, line in self.lines.items()}
        shown = toward(was, new, MOVE + FAR * np.maximum(along, 0), steps)
        if len(leading(np.column_stack([along, shown]))) < len(along):      # half way between the two it may go across all the same
          shown = new
        told['center'] = flat(np.column_stack([along, shown]))
        kept = {name: [np.interp(along + gone, along, edges[name + k]) for k in ('', 'Alpha')] for name in KERBS if name in edges and name in told}
        for name, sign in zip(KERBS, (-1, 1), strict=True):      # where they were on the ground
          if name in kept:
            kept[name][0] = kept[name][0] + sign * n * wide
      else:
        self.lines = {}
    if told['center']:
      lines = {line['place']: reshaped(self.lines.get(line['place'], {}), line, steps, gone) for line in told['lines']}
      self.lines = {k: reshaped(line, None, steps, gone) for k, line in self.lines.items()}
      for k in {*lines, *self.lines}:
        was, line = self.lines.get(k, {}).get('alpha', 0.), lines.get(k)
        alpha = float(np.clip((line['alpha'] if line else 0.) - was, -FADE * steps, FADE * steps)) + was
        if line or alpha > .01:
          lines[k] = dict(line or self.lines[k], place=k, alpha=round(alpha, 3))
      told['lines'] = [lines[k] for k in sorted(lines)]
    for name, beside in zip(KERBS, least(told['lines'], told['laneWidth'], along), strict=True) if kept else ():
      if name in kept:
        old, seen = kept[name]
        far, alpha = np.array(told[name]), np.array(told[name + 'Alpha'])
        hidden = seen < .05                       # nobody saw where it was
        told[name] = np.maximum(np.where(hidden, far, toward(old, far, 2 * MOVE, steps)), beside).round(3).tolist()
        told[name + 'Alpha'] = np.clip(seen + np.clip(alpha - seen, -FADE * steps, FADE * steps), 0, 1).round(3).tolist()
    self.keep(told, marks, along)

  # ---- what is on it ----
  def follow(self, kind, new, marks, steps, names):
    old, now, out = self.things.get(kind, {}), {}, []
    for o in new:
      was = old.get(o['id'])
      points = {k: pairs(o[k]) for k in names}
      if was is not None and o.get('kind') != 'hatch':
        for k in names:
          p = marks.ahead(was[1][k]) if len(was[1][k]) else was[1][k]
          if len(p) == len(points[k]) and len(p):
            gap = points[k] - p
            size = np.linalg.norm(gap, axis=1)[:, None]
            points[k] = p + gap * np.minimum(np.maximum(MOVE * steps, part(steps) * size) / np.maximum(size, 1e-9), 1)
      from_ = was[0]['alpha'] if was is not None else 0.
      now[o['id']] = o = dict(o, alpha=round(float(from_ + np.clip(o['alpha'] - from_, -FADE * steps, FADE * steps)), 3)), points
    for name, (o, places) in old.items():         # no longer told: it fades where it is
      if name not in now and o['alpha'] > FADE * steps + .01:
        points = {k: marks.ahead(v) if len(v) else v for k, v in places.items()}
        if max(p[:, 0].max() for p in points.values() if len(p)) > -15:
          now[name] = dict(o, alpha=round(float(o['alpha'] - FADE * steps), 3)), points
    self.things[kind] = {}
    for name, (o, points) in now.items():
      self.things[kind][name] = o, {k: marks.world(*p.T) if len(p) else p for k, p in points.items()}
      if o['alpha'] > 0:
        out.append(dict(o, **{k: flat(p) for k, p in points.items()}))
    return out

  def touch(self, told, sides, still, along, steps):
    """They begin at the kerb, as it is shown: with it, the more the nearer to it. still: those that are told now"""
    before, self.off, out = self.off, {}, []
    c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
    turned = np.array([[c, -s], [s, c]])              # how far each is moved is kept as it lies on the ground
    known = told['center'] and all(name in told for name in KERBS)
    y = pairs(told['center'])[:, 1] if known else None
    slope = np.gradient(y, along) if known else None
    for side in sides:
      sign, edge, moved = (1, 'leftEdge', {}) if side['id'] % 2 else (-1, 'rightEdge', {})
      for name in ('near', 'far'):
        p, key, off = pairs(side[name]), (side['id'], name), None
        if known and side['id'] in still:
          m = float(np.interp(p[0, 0], along, slope))
          x = p[0, 0] + m * (p[0, 1] - np.interp(p[0, 0], along, y)) / (1 + m * m)      # along the way, as Tidy.of has it
          m = float(np.interp(x, along, slope))
          if along[0] <= x <= along[-1] and abs(m) < ACROSS:
            square = np.array([-m, 1.]) / np.sqrt(1 + m * m)
            far = np.interp(x, along, told[edge]) - (p[0] - (x, np.interp(x, along, y))) @ square * sign
            off = square * sign * far if abs(far) < SAME else None
        was = before.get(key)
        was = was @ turned if was is not None else off if off is not None else np.zeros(2)
        if off is not None:                           # else it goes as it was
          gap = off - was
          size = float(np.hypot(*gap))
          was = was + gap * min(max(TOUCH * steps, part(steps) * size) / max(size, 1e-9), 1)
        self.off[key] = turned @ was
        less = np.clip(1 - np.arange(len(p)) / max(len(p) - OUTER, 1), 0, 1)
        moved[name] = flat(p + less[:, None] * was)
      out.append(dict(side, **moved))
    return out

  # ---- where no line is, and no kerb ----
  def holes(self, new, steps, gone):
    """They open from their middle and close there, as fast as all else comes and goes. One without an end begins afar: what is open
    already remains so until that is there, and what is left of it when it goes was open before."""
    last, old = next((a for a, b in zip(new[::2], new[1::2], strict=True) if b >= ON), None), [[a - gone, b - gone, share] for a, b, share in self.gaps]
    self.gaps, before = [], self.last.at - gone
    for a, b in zip(new[::2], new[1::2], strict=True):
      if b >= ON:
        continue
      was = next((v for v in old if min(b, v[1]) > max(a, v[0])), None)
      if was is None:
        self.gaps.append([a, b, 1. if a >= before else min(FADE * steps, 1.)])
      else:
        old.remove(was)
        self.gaps.append([float(toward(was[0], a, MOVE, steps)), float(toward(was[1], b, MOVE, steps)), min(was[2] + FADE * steps, 1.)])
    within, last = last, self.last(last, steps, gone)
    for a, b, share in old:
      if within is not None and b > within:
        if last is None or last > a:
          self.gaps.append([float(toward(a, max(a, within), MOVE, steps)), b, min(share + FADE * steps, 1.)])
      elif share > FADE * steps + .01 and b > -12:
        self.gaps.append([a, b, share - FADE * steps])
    return self.apart([opened(a, b, share) for a, b, share in self.gaps] + ([[last, ON]] if last is not None else []))

  def kerbs(self, told, end, along):
    """where the sides go off, as they are shown; and none is beyond the end of the road"""
    y = pairs(told['center'])[:, 1]
    slope, out = np.gradient(y, along), []
    for left in (1, 0):
      gaps = [[end, ON]] if end is not None else []
      for side in told['sides']:
        if side['id'] % 2 == left:
          p = pairs([*side['near'][:2], *side['far'][:2]])      # along the way, as Tidy.of has it
          m = np.interp(p[:, 0], along, slope)
          x = p[:, 0] + m * (p[:, 1] - np.interp(p[:, 0], along, y)) / (1 + m * m)
          gaps.append(opened(float(x.min()), float(x.max()), side['alpha']))
      out.append(self.apart(gaps))
    return out

  @staticmethod
  def apart(ranges):
    """in order, none within another, and no metre of a line between two"""
    out = []
    for a, b in sorted(ranges):
      if out and a <= out[-1] + 1:
        out[-1] = max(out[-1], b)
      else:
        out += [a, b]
    return [round(float(v), 2) for v in out]
