"""How fast the car goes. The camera's odometry has the metre of the picture, but is half a m/s off now this way, now that; the wheels are
even, but have a metre of their own. So: as the wheels say it, by the metre of the camera, which is learned over many seconds."""
import math

SURE = 40                             # looks for which the wheels' metre counts as the camera's at first
LONG = 400                            # and how many it is learned over: 20 s
SLOW = 3.                             # m/s: below that they tell nothing about each other
FAR = .8, .12                         # m/s, and part of it, the two may differ: more is wheels that slip


class Pace:
  def __init__(self):
    self.metre, self.looks = 1., SURE

  def __call__(self, seen, wheels):
    """seen: m/s from the camera, back when negative; wheels: the same from them, or None"""
    if wheels is None or not math.isfinite(wheels):
      return seen
    if min(seen, wheels) > SLOW and .7 < seen / wheels < 1.4:
      self.looks = min(self.looks + 1, LONG)
      self.metre += (seen / wheels - self.metre) / self.looks
    most = FAR[0] + FAR[1] * abs(seen)
    return min(max(wheels * self.metre, seen - most), seen + most)
