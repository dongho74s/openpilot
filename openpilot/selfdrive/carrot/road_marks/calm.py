"""The last step before a drawing goes out: nothing in it jumps. What is told anew is compared with what was told before, moved on
by the car's own way since; small differences pass, larger ones are spread over some looks. Nothing comes or goes at once."""
import numpy as np

LOOK = .1                             # s; all steps are for this long
MOVE = .1                             # m a thing may slip over the ground
FAR = .005                            # and the way, more for each metre ahead
PART = .2                             # of a large difference at once
FADE = .2                             # of an alpha
GROW = 1.2                            # m at each end of where no line is drawn
END = 12.                             # m the end of the road comes closer
NONE = 100.                           # it is as far as nothing is drawn any more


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


class Calm:
  def __init__(self):
    self.reset()

  def reset(self):
    self.time = self.pose = self.way = None
    self.lines, self.things, self.gaps, self.end = {}, {}, {}, NONE

  def __call__(self, told, marks, along):
    """told: what Tidy.tell gives; marks: RoadMarks, for where the car is"""
    now, pose = marks.time or 0., marks.pose.copy()
    if self.time is None or not 0 <= now - self.time < .6 or np.hypot(*(pose - self.pose)[:2]) > 25:
      self.reset()
      self.time, self.pose = now, pose
      self.first(told, marks, along)
      return told
    steps, self.time = max((now - self.time) / LOOK, 0.), now
    gone = float(np.hypot(*(pose - self.pose)[:2]))
    self.pose = pose
    told = dict(told)
    self.middle(told, marks, along, steps, gone)
    told['marks'] = self.follow('marks', told['marks'], marks, steps, ('xy',))
    told['posts'] = [dict({k: v for k, v in p.items() if k != 'xy'}, x=p['xy'][0], y=p['xy'][1]) for p in self.follow(
      'posts', [dict(p, xy=[p['x'], p['y']]) for p in told['posts']], marks, steps, ('xy',))]
    told['sides'] = self.follow('sides', told['sides'], marks, steps, ('near', 'far', 'inner'))
    for name in ('open', 'leftOpen', 'rightOpen'):
      told[name] = self.holes(name, told.get(name, []), steps, gone)
    self.end = float(toward(self.end - gone if self.end < NONE else NONE, told['roadEnd'] or NONE, END, steps)) if told['center'] or self.end < NONE else NONE
    if told['center']:
      told['roadEnd'] = round(self.end, 2) if self.end < NONE - 1 else 0.
    else:                                         # a T-junction in a turn: that is only yes or no
      self.end = NONE
    return told

  def first(self, told, marks, along):
    """the state after a drawing that went out as it was"""
    self.keep(told, marks, along)
    for kind, names in (('marks', ('xy',)), ('sides', ('near', 'far', 'inner'))):
      self.things[kind] = {o['id']: (o, {k: marks.world(*pairs(o[k]).T) for k in names}) for o in told[kind]}
    self.things['posts'] = {p['id']: (dict(p, xy=[p['x'], p['y']]), {'xy': marks.world(*pairs([p['x'], p['y']]).T)}) for p in told['posts']}
    self.gaps = {name: [[a, b] for a, b in zip(told.get(name, [])[::2], told.get(name, [])[1::2], strict=True)] for name in ('open', 'leftOpen', 'rightOpen')}
    self.end = told['roadEnd'] or NONE

  def keep(self, told, marks, along):
    self.lines = {line['place']: line for line in told['lines']}
    if told['center']:
      kerbs = 'leftEdge', 'leftEdgeAlpha', 'rightEdge', 'rightEdgeAlpha'
      self.way = marks.world(*pairs(told['center']).T), {k: np.array(told[k]) for k in kerbs if k in told}
    else:
      self.way = None

  # ---- the way, its lines and kerbs ----
  def middle(self, told, marks, along, steps, gone):
    if told['center'] and self.way is not None:
      p, edges = marks.ahead(self.way[0]), dict(self.way[1])
      if (np.diff(p[:, 0]) > .5).all():
        new, wide = pairs(told['center'])[:, 1], told['laneWidth']
        end = p[-1] + (p[-1] - p[-2]) * 20
        was = np.interp(along, np.append(p[:, 0], end[0]), np.append(p[:, 1], end[1]))
        n = round(float(np.interp(8., along, new - was)) / wide) if wide else 0       # counted from another lane now
        was = was + n * wide
        self.lines = {k + n: line for k, line in self.lines.items()}
        shown = toward(was, new, MOVE + FAR * np.maximum(along, 0), steps)
        told['center'] = flat(np.column_stack([along, shown]))
        for name, sign in (('leftEdge', -1), ('rightEdge', 1)):
          if name in edges and name in told:
            old, seen = (np.interp(along + gone, along, edges[name + k]) for k in ('', 'Alpha'))
            far, alpha = np.array(told[name]), np.array(told[name + 'Alpha'])
            hidden = seen < .05                   # nobody saw where it was
            told[name] = np.where(hidden, far, toward(old + sign * n * wide, far, 2 * MOVE, steps)).round(3).tolist()
            told[name + 'Alpha'] = np.clip(seen + np.clip(alpha - seen, -FADE * steps, FADE * steps), 0, 1).round(3).tolist()
      else:
        self.lines = {}
    if told['center']:
      lines = {line['place']: line for line in told['lines']}
      for k in {*lines, *self.lines}:
        was, line = self.lines.get(k, {}).get('alpha', 0.), lines.get(k)
        alpha = float(np.clip((line['alpha'] if line else 0.) - was, -FADE * steps, FADE * steps)) + was
        if line or alpha > .01:
          lines[k] = dict(line or self.lines[k], place=k, alpha=round(alpha, 3))
      told['lines'] = [lines[k] for k in sorted(lines)]
    self.keep(told, marks, along)

  # ---- what is on it ----
  def follow(self, kind, new, marks, steps, names):
    old, now, out = self.things.get(kind, {}), {}, []
    for o in new:
      was = old.get(o['id'])
      points = {k: pairs(o[k]) for k in names}
      if was is not None:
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

  # ---- where no line is ----
  def holes(self, name, new, steps, gone):
    """They open from their middle, and close there."""
    old = [[a - gone, b - gone] for a, b in self.gaps.get(name, ())]
    now, used = [], set()
    for a, b in zip(new[::2], new[1::2], strict=True):
      n = next((n for n, (c, d) in enumerate(old) if n not in used and min(b, d) > max(a, c)), None)
      if n is None:
        middle = (a + b) / 2
        c = d = middle
      else:
        used.add(n)
        c, d = old[n]
      now.append([float(toward(c, a, GROW, steps)), float(toward(d, b, GROW, steps))])
    for n, (c, d) in enumerate(old):
      if n not in used and d - c > 2 * GROW * steps and d > -12:
        now.append([c + GROW * steps, d - GROW * steps])
    now.sort()
    self.gaps[name] = now
    out = []
    for a, b in now:                              # in order, none within another
      if out and a <= out[-1]:
        out[-1] = max(out[-1], b)
      else:
        out += [a, b]
    return [round(v, 2) for v in out]
