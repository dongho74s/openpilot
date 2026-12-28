"""A way as it is told: how far it is to the side, by how far it is ahead."""
import numpy as np

ACROSS = 4.                           # m to a side for each one ahead: a way is y by x, and no screen takes one that goes across by more than 5


def along(p):
  """a way as far as it leads ahead, points of it on both sides of the car: beyond that it goes on straight"""
  step = np.diff(p, axis=0)
  bad = np.abs(step[:, 1]) > ACROSS * step[:, 0]
  here = int(np.argmin(np.abs(p[:, 0])))
  end = here + np.append(np.flatnonzero(bad[here:]), len(p))[0] + 1
  begin = np.append(-1, np.flatnonzero(bad[:here]))[-1] + 1
  return p[begin:end]
