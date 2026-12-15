"""Start slowing a little before a car cutting in close from the next lane is taken as the lead (CutInEarlyBrake,
user request 2026-12-07).

On the Traverse (12/01-12/06 logs) openpilot took a car cutting in close as the lead 0.4-1.7 s, typically about 1 s,
after its body began to cross the lane line, by when about 1 m of it was already in our lane, and then slowed gently
(-0.4 to -0.8 m/s^2): the time gap closed to 0.7-0.9 s (12/06 12:45:18 at 63 km/h: 15 m -> 11.6 m; 12/05 16:50:43 at
46 km/h: 13 m -> 9.6 m). The early corner-radar risk (leadCutInRisk, cutin_predecel.py) fired 0.4-2.5 s earlier in 7
of those scenes but, as an MPC ceiling with a lead close ahead, moved the plan by only -0.1 to -0.3 m/s^2.

This module watches the front radar tracks radard lists beside and in our path (radarState leadsLeft, leadsCenter,
leadsRight; dPath is the distance from our path to the car's center, left positive) and turns on for a track that:
- is 7-25 m ahead, with us at 4 m/s or more;
- is now 1.75-2.65 m from our path (at the line, not yet in), and was 2.9 m or more out within the last 2 s;
- came in by 0.5 m or more over the last 1 s (from its oldest measurement in that second), with 85% or more of its
  steps (sampled at about 10 Hz, as the rule was measured) coming in: staying put or going out does not count;
- moves at 2 m/s or more (radard's vLead) and is not pulling away (vRel +2 m/s or less, on the Traverse +0.5 m/s
  averaged over 0.3 s; once on, it lets go only past +2 m/s);
- is within 1.5 s of time gap, or 5 s of time to collision;
- is not more than 2 m past the current lead, nor already the lead (leadOne/leadTwo);
- and our turn signal or lane change has been off for 3 s (counted through resets: pedals, outages).
On the 12/01-12/06 logs (3.85 h, replayed on the logged tracks) this rule caught 5 real cut-ins with no false one, a
median 0.9 s (0.5-1.4 s) before openpilot took the car as the lead; looser rules caught 6-7 with 2 false ones (a car
being passed whose near corner the radar saw at the line, and a car that crossed the line by about 0.5 m and went
back). Run as here on the logged radarState (4.05 h) with the planner's gating (openpilot long on, no pedal, not
stopped, radar validity), it turned on for 2 of them (12/02 19:46, 12/06 12:45), 0.89 s and 0.75 s before openpilot
took the car, and for no other car; two came with openpilot long off (12/05 16:50, 16:51) and one with the driver on
the accelerator (12/06 13:19). Put back through the long MPC with the other cars moving as logged, the two kept
1.9-2.4 m more at the closest, the hardest braking the same or softer (12/06 12:45: 4.1 m -> 5.9 m, -1.15 -> -1.07
m/s^2).

On the Traverse the radar puts every car about 0.4 m right of where it is (cars in our lane sit 0.40 m right of the
lane centre the model sees, 12/14 4 min; 0.42-0.51 m right of the GM camera's objects, 12/06 43 min), so a car in the
left lane looked 0.4 m closer than it was: on 12/14 it turned on 6 times, all on the left, twice for a car that then
became the lead (18:38:38, 19:19:30) and 4 times for one that never did (18:43:06, 18:45:59, and 19:14:46 and 19:14:57:
cars passing us at +0.75 m/s, 15-20 m ahead, 2.3-2.4 m out by the radar and about 2.6-2.8 m by the lane lines). The
planner hands the Traverse its RadarProfile (TRAVERSE_PROFILE; other GM cars keep the rule above, never measured):
- every position is measured from 0.4 m left (dPath and the car's own lateral position, yRel);
- a car pulling away by more than 0.5 m/s, averaged over its last 0.3 s (about 5 measurements, so one low reading
  does not do it), or whose newest measurement is already past +2 m/s, does not turn it on: it opens the gap by itself;
- and the car itself has to have come 0.3 m or more toward our side over that second (yRel; no yRel, no start): dPath
  is measured from our predicted path, so a path that swings toward a car going straight would otherwise look like
  the car coming in.
Replayed on the 12/14 drives with the planner's gating (the replay turned on at exactly the 6 logged moments with the
old rule), it turned on twice, at 18:38:38 (became the lead 0.3 s later) and 19:19:31 (2.0 s later); the 4 others
stayed off, as did 19:12:15, a car pulling away at +0.5 m/s that was taken as the lead 0.1 s later anyway.
Known limits (Codex's synthetic cases, 2026-12-15, not seen in those 77 min): it still measures "at the line" from our
predicted path, not from the lane lines, so a car moving 0.6 m toward us inside its own lane while we sit 0.3 m off our
lane centre toward it can turn it on (up to about -1 m/s^2 for 2.5 s); and on a bend (125 m radius) a car's yRel can
barely change while it crosses the line, so it may not turn on early there (openpilot still takes it as the lead).

It asks the planner for a bounded deceleration, from what the gap needs: -0.3 m/s^2 at a 1.5 s time gap (or a 6 s
time to collision) down to -1.2 m/s^2 at 0.6 s (or 2 s), the stronger of the two. The planner caps its final
acceleration target with it like Lead2Predecel (PredecelCap: eased in at 1.5 m/s^3 from what was commanded, out at
1.0 m/s^3, never more acceleration, never weaker braking). It lets go once openpilot takes the car as the lead (the
MPC, starting from what was commanded, then follows it), when the car goes back out (2.9 m or more, or 0.3 m back
from the closest it came), is missing from a new measurement (lost, or hidden behind a nearer car on that side: its
history goes too, so none is stitched across a gap), pulls away faster than 2 m/s, or 2.5 s after it began on the
planner's clock; a car it let go of does not turn it on again until its track restarts. A false one costs at most
about 1.2 m/s^2 for 2.5 s.

Its history runs on the radar measurement's own clock (radarState.liveTracksMonoTime) as in Lead2Predecel: a
radarState radard built again from the same track sample is no new observation. No new measurement for 0.3 s, one
0.3 s old when read, or an invalid radarState is an outage: off, history cleared.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any

CUTIN_EARLY_PARAM = "CutInEarlyBrake"

MIN_V_EGO = 4.0                # m/s
D_MIN = 7.0                    # m; closer, side reflections of a car being passed
D_MAX = 25.0                   # m
LINE = 2.65                    # |dPath| at or inside: at the line
INNER = 1.75                   # |dPath| inside: already in (openpilot's own selection handles it)
FROM_OUT = 2.9                 # |dPath| it must have come from ...
LOOKBACK_S = 2.0               # ... within this long
WINDOW_S = 1.0                 # inward motion measured over this long
WINDOW_MIN_SPAN = 0.7          # fraction of WINDOW_S the samples must span
WINDOW_MIN_SAMPLES = 4
SAMPLE_S = 0.09                # inward steps measured between samples at least this far apart (about 10 Hz)
INWARD_M = 0.5
INWARD_FRACTION = 0.85         # at least this share of the thinned steps must come in; staying put or going out does not
V_LEAD_MIN = 2.0               # m/s; slower, stopped or oncoming objects
V_REL_MAX = 2.0                # m/s; pulling away faster, no cut-in to answer (lets go; and the start bound below)
TG_MAX = 1.5                   # s time gap ...
TTC_MAX = 5.0                  # ... or time to collision to turn on
LEAD_MARGIN = 2.0              # m; more than this past the current lead changes nothing
SIGNAL_QUIET_S = 3.0           # our turn signal or lane change off this long

SERIES_JUMP_D = 3.0            # m; a range jump its relative speed does not explain: another car under the id
SERIES_JUMP_DPATH = 1.0        # m; a lateral jump: likewise
SERIES_JUMP_VREL = 3.0         # m/s; a relative speed jump between two measurements: likewise
HISTORY_S = LOOKBACK_S + 0.5

OUT_RELEASE = FROM_OUT         # back this far out: let go
OUTWARD_RELEASE = 0.3          # m back out from the closest it came: let go
MAX_ACTIVE_S = 2.5
STALE_S = 0.3

LIMIT_WEAK = -0.3              # m/s^2 at TG_MAX / TTC_ZERO
LIMIT_STRONG = -1.2            # m/s^2 at TG_FULL / TTC_FULL, the most this asks for
TG_FULL = 0.6
TTC_ZERO = 6.0
TTC_FULL = 2.0
EPS = 1e-6


@dataclass(frozen=True, slots=True)
class RadarProfile:
  """What one car's radar needs from the rule. The default is the rule as measured on 12/01-12/06 (every GM car);
  the Traverse's comes from its 12/14-15 logs (module docstring)."""
  y_offset: float = 0.0             # m added to every dPath and yRel (left positive): the radar's own lateral bias
  v_rel_start_max: float = V_REL_MAX  # m/s; pulling away faster than this does not turn it on
  v_rel_start_avg_s: float = 0.0    # s of measurements whose mean vRel is held to it (0: the newest alone)
  own_inward_m: float = 0.0         # m it must also have come in by in our own frame (yRel) over WINDOW_S (0: not asked)


DEFAULT_PROFILE = RadarProfile()
# The Traverse: its radar puts cars 0.4 m right; a car pulling away by more than 0.5 m/s (averaged over 0.3 s, about
# 5 measurements, so one low reading does not do it) opens the gap by itself; and the car itself, not only our
# predicted path, has to have come 0.3 m closer to us.
TRAVERSE_PROFILE = RadarProfile(y_offset=0.4, v_rel_start_max=0.5, v_rel_start_avg_s=0.3, own_inward_m=0.3)


def _finite(*values: float) -> bool:
  return all(math.isfinite(v) for v in values)


def needed_accel(d_rel: float, v_rel: float, v_ego: float) -> float:
  """The deceleration asked for a car at d_rel closing at -v_rel: LIMIT_WEAK..LIMIT_STRONG by time gap or time to
  collision, the stronger."""
  tg = d_rel / max(v_ego, 0.1)
  u_tg = min(max((TG_MAX - tg) / (TG_MAX - TG_FULL), 0.0), 1.0)
  ttc = d_rel / -v_rel if v_rel < -0.1 else math.inf
  u_ttc = min(max((TTC_ZERO - ttc) / (TTC_ZERO - TTC_FULL), 0.0), 1.0)
  return LIMIT_WEAK + (LIMIT_STRONG - LIMIT_WEAK) * max(u_tg, u_ttc)


def _lead_id(lead: Any) -> int:
  if lead is None or not bool(getattr(lead, "status", False)) or not bool(getattr(lead, "radar", False)):
    return -1
  return int(getattr(lead, "radarTrackId", -1))


def _candidates(radar_state: Any, v_ego: float,
                y_offset: float = 0.0) -> dict[int, tuple[float, float, float, float, float]]:
  """track id -> (dRel, dPath, vRel, vLead, yRel) of the radar tracks radard lists beside and in our path, dPath and
  yRel moved by y_offset (the radar's lateral bias, left positive). vLead is the message's own (radard's speed), or
  v_ego + vRel where a message has none; yRel (the car's lateral position in our own frame) is NaN where a message has
  none."""
  out: dict[int, tuple[float, float, float, float, float]] = {}
  for name in ("leadsLeft", "leadsCenter", "leadsRight"):
    try:
      leads = list(getattr(radar_state, name, ()))
    except Exception:
      continue
    for lead in leads:
      if not bool(getattr(lead, "status", True)) or not bool(getattr(lead, "radar", False)):
        continue
      tid = int(getattr(lead, "radarTrackId", -1))
      d_rel = float(getattr(lead, "dRel", math.nan))
      d_path = float(getattr(lead, "dPath", math.nan))
      v_rel = float(getattr(lead, "vRel", math.nan))
      v_lead = getattr(lead, "vLead", None)
      v_lead = v_ego + v_rel if v_lead is None else float(v_lead)
      y_rel = float(getattr(lead, "yRel", math.nan))
      if tid < 0 or tid in out or not _finite(d_rel, d_path, v_rel, v_lead) or d_rel <= 0.0:
        continue
      out[tid] = (d_rel, d_path + y_offset, v_rel, v_lead, y_rel + y_offset)
  return out


class _Track:
  __slots__ = ("samples", "fired", "on", "on_now", "closest", "need")

  def __init__(self):
    self.samples: deque[tuple[float, float, float, float, float, float]] = deque()  # (t, dRel, dPath, vRel, vLead, yRel)
    self.fired = False         # turned on (or let go) in this history: not again until it restarts
    self.on = False
    self.on_now = 0.0          # planner clock when it turned on
    self.closest = math.inf    # smallest |dPath| while on
    self.need = 0.0


class CutInEarlyBrake:
  """Decides when and how much (module docstring). update() returns the deceleration asked for (LIMIT_STRONG..
  LIMIT_WEAK, the strongest of the cars it is on for), or None."""

  def __init__(self, dt: float, profile: RadarProfile = DEFAULT_PROFILE):
    self.dt = dt
    self.profile = profile
    self.signal_t: float | None = None  # planner clock of our last turn signal or lane change; reset() keeps it
    self.reset()

  def reset(self):
    """Everything but the turn signal's time (driver input, toggle, outage)."""
    self.tracks: dict[int, _Track] = {}
    self.t_last: float | None = None
    self.now_last = 0.0
    self.target = 0.0          # last asked acceleration, for the log
    self.track_id = -1         # the car it asks for, for the log

  def note_signal(self, now: float) -> None:
    """Our turn signal or lane change on a plan update() is not called for (the planner holds it off)."""
    self.signal_t = now

  @property
  def active(self) -> bool:
    return any(tr.on for tr in self.tracks.values())

  def _release_all(self) -> None:
    for tr in self.tracks.values():
      tr.on = False

  def _result(self) -> float | None:
    on = [(tr.need, tid) for tid, tr in self.tracks.items() if tr.on]
    if not on:
      self.target, self.track_id = 0.0, -1
      return None
    self.target, self.track_id = min(on)
    return self.target

  def _expire(self, now: float, recognized: set[int]) -> None:
    """The time limit (planner clock, so a late measurement cannot stretch it) and the handover, on any plan."""
    for tid, tr in self.tracks.items():
      if tr.on and (tid in recognized or now - tr.on_now >= MAX_ACTIVE_S - EPS):
        tr.on = False

  def update(self, radar_state: Any, v_ego: float, allowed: bool, signal: bool, t_radar: float, now: float,
             radar_ok: bool = True) -> float | None:
    """t_radar: when the radar measured what radar_state holds (liveTracksMonoTime, s). allowed: the driving situation
    (mode, should-stop, ...): False lets go. signal: our turn signal or lane change now (lets go, and nothing turns on
    for SIGNAL_QUIET_S after). radar_ok: radarState valid and alive."""
    if signal:
      self.signal_t = now
    if not radar_ok or not _finite(t_radar, now) or t_radar > now + STALE_S:
      self.reset()
      return None
    if not allowed or signal or not _finite(v_ego):
      self._release_all()
    recognized = {i for i in (_lead_id(getattr(radar_state, "leadOne", None)),
                              _lead_id(getattr(radar_state, "leadTwo", None))) if i >= 0}

    if self.t_last is not None and t_radar <= self.t_last:
      # no new measurement: no history moves; the time limit runs on, and radard may have taken the car as the lead
      # on this camera frame (only from the same measurement: an older one's matching is not what the MPC sees now)
      quiet = max(now - self.now_last, 0.0)
      if quiet > STALE_S + EPS or now - self.t_last > STALE_S + EPS:
        self.reset()
        return None
      self._expire(now, recognized if t_radar >= self.t_last - EPS else set())
      return self._result()

    gap = None if self.t_last is None else t_radar - self.t_last
    self.t_last, self.now_last = t_radar, now
    if now - t_radar > STALE_S + EPS or (gap is not None and gap > STALE_S + EPS):
      self.reset()
      self.t_last, self.now_last = t_radar, now
      if now - t_radar > STALE_S + EPS:
        return None
    t = t_radar

    seen = _candidates(radar_state, v_ego, self.profile.y_offset)
    # a track missing from a new measurement (lost, or hidden behind a nearer car on that side) is let go and forgotten:
    # nothing is asked for a car not seen, and a history is never stitched across a gap
    for tid in [tid for tid in self.tracks if tid not in seen]:
      del self.tracks[tid]
    for tid, (d_rel, d_path, v_rel, v_lead, y_rel) in seen.items():
      tr = self.tracks.get(tid)
      if tr is not None:
        pt, pd, pdp, pvr, _, _ = tr.samples[-1]
        if (abs(d_rel - pd - v_rel * (t - pt)) > SERIES_JUMP_D or abs(d_path - pdp) > SERIES_JUMP_DPATH
            or abs(v_rel - pvr) > SERIES_JUMP_VREL):
          tr = None  # another car under this id: a new history
      if tr is None:
        tr = _Track()
        self.tracks[tid] = tr
      tr.samples.append((t, d_rel, d_path, v_rel, v_lead, y_rel))
      while t - tr.samples[0][0] > HISTORY_S + EPS:
        tr.samples.popleft()

    self._expire(now, recognized)
    lead_one = getattr(radar_state, "leadOne", None)
    lead_one_d = (float(getattr(lead_one, "dRel", math.nan))
                  if lead_one is not None and bool(getattr(lead_one, "status", False)) else math.nan)
    can_start = (allowed and not signal and _finite(v_ego) and v_ego >= MIN_V_EGO
                 and (self.signal_t is None or now - self.signal_t >= SIGNAL_QUIET_S - EPS))

    for tid, tr in self.tracks.items():
      _, d_rel, d_path, v_rel, _, _ = tr.samples[-1]
      if tr.on:
        tr.closest = min(tr.closest, abs(d_path))
        if abs(d_path) >= OUT_RELEASE - EPS or abs(d_path) - tr.closest >= OUTWARD_RELEASE - EPS or v_rel > V_REL_MAX + EPS:
          tr.on = False
        else:
          tr.need = needed_accel(d_rel, v_rel, v_ego)
      elif can_start and not tr.fired and tid not in recognized and self._starts(tr, t, v_ego, lead_one_d):
        tr.fired, tr.on, tr.on_now, tr.closest = True, True, now, abs(d_path)
        tr.need = needed_accel(d_rel, v_rel, v_ego)
    return self._result()

  def _starts(self, tr: _Track, t: float, v_ego: float, lead_one_d: float) -> bool:
    prof = self.profile
    _, d_rel, d_path, v_rel, v_lead, _ = tr.samples[-1]
    a = abs(d_path)
    # the bounds pass (EPS): radarState carries Float32 (2.65 is 2.6500001)
    if not (D_MIN - EPS <= d_rel <= D_MAX + EPS and INNER - EPS <= a <= LINE + EPS):
      return False
    v_start = v_rel
    if prof.v_rel_start_avg_s > 0.0:
      recent = [s[3] for s in tr.samples if t - s[0] <= prof.v_rel_start_avg_s + EPS]
      v_start = sum(recent) / len(recent)
    # the mean can sit under the bound with the newest already past where an active one lets go: not that either
    if v_lead < V_LEAD_MIN - EPS or v_start > prof.v_rel_start_max + EPS or v_rel > V_REL_MAX + EPS:
      return False
    if math.isfinite(lead_one_d) and lead_one_d < d_rel - LEAD_MARGIN:
      return False
    tg = d_rel / max(v_ego, 0.1)
    ttc = d_rel / -v_rel if v_rel < -0.1 else math.inf
    if not (tg < TG_MAX or ttc < TTC_MAX):
      return False
    back = [s for s in list(tr.samples)[:-1] if t - s[0] <= LOOKBACK_S + EPS]
    if not back or max(abs(s[2]) for s in back) < FROM_OUT - EPS:
      return False
    window = [s for s in tr.samples if t - s[0] <= WINDOW_S + EPS]
    # the net inward motion over the whole window, from its oldest measurement
    if abs(window[0][2]) - a < INWARD_M - EPS:
      return False
    if prof.own_inward_m > 0.0:
      # dPath is measured from our predicted path, which moves too: the car itself has to have come toward us, on its
      # side, in our own frame (a path that swings 0.6 m toward a car holding its lane is no cut-in)
      side = 1.0 if d_path > 0.0 else -1.0
      y0, y1 = window[0][5], window[-1][5]
      if not _finite(y0, y1) or side * (y0 - y1) < prof.own_inward_m - EPS:
        return False
    # the direction from steps thinned to about 10 Hz from the newest back, as the rule was measured: at the radar's
    # 15 Hz the steps are mostly noise. Nearly every step has to come in: a step that stays put or goes out, even by a
    # few mm, counts against it (a car that holds and then jumps, or keeps moving back out, is not cutting in; one step
    # out within the 15%, say one in seven, still passes even as the newest)
    thinned = [window[-1]]
    for s in reversed(window[:-1]):
      if thinned[-1][0] - s[0] >= SAMPLE_S - EPS:
        thinned.append(s)
    thinned.reverse()
    if len(thinned) < WINDOW_MIN_SAMPLES or thinned[-1][0] - thinned[0][0] < WINDOW_S * WINDOW_MIN_SPAN - EPS:
      return False
    steps = [abs(p[2]) - abs(q[2]) for p, q in zip(thinned, thinned[1:], strict=False)]
    return sum(1 for x in steps if x > 0) >= INWARD_FRACTION * len(steps) - EPS
