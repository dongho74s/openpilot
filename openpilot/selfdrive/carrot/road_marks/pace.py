"""How fast the car goes. The camera's odometry has the metre of the picture, but is half a m/s off now this way, now that; the wheels are
even, but have a metre of their own. So: as the wheels say it, by the metre of the camera, which is learned over many seconds."""
import math

SURE = 40                             # looks for which the wheels' metre counts as the camera's at first
LONG = 400                            # and how many it is learned over: 20 s
SLOW = 3.                             # m/s: below that they tell nothing about each other
FAR = .8, .12                         # m/s, and part of it, the two may differ: more is wheels that slip, and nothing to learn from
SEEN = .3                             # m/s: from there on it is told apart whether it goes on or back


class Pace:
  def __init__(self):
    self.metre, self.looks, self.same = 1., SURE, 1.

  def stand(self):
    """whichever way it goes next, the lever is right about it at first"""
    self.same = 1.

  def __call__(self, seen, wheels, then=True):
    """seen: m/s from the camera, back when negative; wheels: the same from them, or None; then: that was so in that moment, not before"""
    if wheels is None or not math.isfinite(wheels):
      return seen
    if abs(wheels) < SEEN:
      self.stand()
    elif abs(seen) > SEEN:
      self.same += .2 * (math.copysign(1, seen * wheels) - self.same)
    wheels *= math.copysign(1, self.same)         # it rolls the other way than the lever says
    most, off = FAR[0] + FAR[1] * abs(seen), wheels * self.metre - seen
    if then and min(seen, wheels) > SLOW and abs(off) < most:
      self.looks = min(self.looks + 1, LONG)
      self.metre += (seen / wheels - self.metre) / self.looks
    return seen + min(max(off, -most), most)
