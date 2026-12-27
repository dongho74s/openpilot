"""Recorded RoadMarks messages for the custom cluster: [{"t": seconds, "msg": the message as a dict}, ...] in a JSON file."""
import json
from bisect import bisect_right

import cluster_roadmarks as M


class Recording:
  def __init__(self, path):
    with open(path, encoding="utf-8") as f:
      self.items = [(float(item["t"]), item["msg"]) for item in json.load(f)]
    self.times = [t for t, _msg in self.items]

  def at(self, t, start=0.0, delay=0.08):
    """What the cluster has at t: the last message that came, moved so that the recording begins at start. None: none yet, or
    it says that it is not valid."""
    i = bisect_right(self.times, t - start - delay) - 1
    if i < 0:
      return None
    came = self.times[i] + start + delay
    return M.read_message(self.items[i][1], came, delay)
