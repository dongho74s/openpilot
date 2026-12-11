"""Last-drive tuning advice, step 2: what the logged drive itself says about the steering settings (no simulation).

Signs: desired/actual lateral accel, curvatures and lane offsets are + to the right; steering torques + to the left
(carOutput torque is the controller's, so it carries the controller's sign).
"""
from __future__ import annotations

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

DT = 0.01
LAT_MIN_SPEED = 8 / 3.6
LOW_SPEED = 45 / 3.6          # turns and city streets below, curves above
CURVE_LA = 1.0                # m/s^2 of demand that counts as a curve
MIN_STRETCH = 300             # 3 s of continuous lateral control
# "how well the car followed" as on debug plot 6 (Y: torqueState.actualLateralAccel, G: desiredLateralAccel)
MATCH_TOL_ABS = 0.3           # m/s^2
MATCH_TOL_REL = 0.2           # or 20 % of the demand, whichever is larger
STRAIGHT_LA = 0.5
# 2: a sample matches when the actual lateral accel is within tolerance of any request made during the last steering
# delay (the car may reach a request anywhere from at once to one delay later), and curve time with the torque at the
# limit and the car still turning less than asked is counted apart (curve_limit_pct). modeld takes the desired
# curvature from the plan one steering delay ahead (lat_action_t), so at the same instant the car is still on its way
# there: on 2026-12-10 Bolt EUV city turns (0000007d--35) that lag cost most of the 18 curve points the same-instant
# measure missed (82.0 -> 99.5). A single shift by the whole delay is wrong too: the torque loop works on the
# same-instant error, so a tightly tuned car arrives sooner (2026-12-01 Bolt EUV 00000015--10: best at 0.15 s with a
# learned 0.4 s; shifted by 0.4 s it read 80.8 against 93.2 at the same instant). 1: same instant.
MATCH_METHOD = 2
SAT = 0.99                    # |sent torque| at the limit


def sm(x: np.ndarray, n: int) -> np.ndarray:
  return np.convolve(x, np.ones(n) / n, mode="same")


def stretches(mask: np.ndarray, minlen: int) -> list[tuple[int, int]]:
  out, k, n = [], 0, len(mask)
  while k < n:
    if mask[k]:
      j = k
      while j < n and mask[j]:
        j += 1
      if j - k >= minlen:
        out.append((k, j))
      k = j
    else:
      k += 1
  return out


def swings(err: np.ndarray, thr1: float, thr2: float, win: int) -> list[int]:
  """Peaks of |err| >= thr1 followed within win samples by an opposite peak >= thr2."""
  ev, k = [], 0
  while k < len(err) - 1:
    e = abs(err[k])
    if e >= thr1 and e >= abs(err[max(k - 1, 0)]) and e >= abs(err[k + 1]):
      seg = err[k:k + win] * -np.sign(err[k])
      if seg.max() >= thr2:
        ev.append(k)
        k += win
        continue
    k += 1
  return ev


def releases(sent: np.ndarray) -> list[int]:
  """|torque| at the limit (>= 0.95) that drops by >= 0.3 within 0.5 s."""
  out, k = [], 0
  while k < len(sent) - 50:
    if abs(sent[k]) >= 0.95 and np.min(sent[k:k + 50] * np.sign(sent[k])) <= abs(sent[k]) - 0.3:
      out.append(k)
      k += 50
      continue
    k += 1
  return out


class _Acc:
  def __init__(self):
    self.n = self.free = self.pressed = self.sat = 0
    self.err_sq = 0.0
    self.ratio = {"low": [], "high": []}
    self.jit, self.wob_windows, self.wob = [], 0, 0
    self.over = self.demand_swings = self.rel_ctrl = 0
    self.clip_rows = self.clip_sat = 0
    self.clip_out, self.curve_out = [], []
    self.bias, self.exit_over = [], 0
    self.takeovers = {"against": 0, "with": 0, "neutral": 0}
    self.with_clipped = 0
    self.against_low_demand_over_road = 0
    self.eps_refusals = 0
    self.match_err = self.match_mag = 0.0
    self.match = {"curve": [0, 0], "straight": [0, 0], "all": [0, 0]}   # [samples within tolerance, samples]
    self.curve_limit = [0, 0]   # [curve samples at the torque limit turning less than asked, curve samples]
    self.match_delays = []      # (steering delay of a stretch's window, samples compared)


def delay_rows(a: np.ndarray, C: dict, steer_delay: float) -> np.ndarray:
  """The steering delay modeld planned each row's request with (s): SteerActuatorDelay when set, else the learned one
  (liveDelay, logged per row; rows before its first message take the segment's median). 0 when neither is known."""
  n = len(a)
  if steer_delay > 0:
    return np.full(n, float(steer_delay))
  d = a[:, C["latDelay"]] if "latDelay" in C else np.full(n, np.nan)
  ok = np.isfinite(d) & (d > 0)
  if not ok.any():
    return np.zeros(n)
  return np.where(ok, d, float(np.median(d[ok])))


def _trailing(x: np.ndarray, k: int, f) -> np.ndarray:
  """f over each sample and the k before it; nan for the first k samples."""
  return np.r_[np.full(k, np.nan), f(sliding_window_view(x, k + 1), axis=1)]


def _stretch(acc: _Acc, a: np.ndarray, C: dict, s: int, e: int, lal: float, delay: np.ndarray | None = None) -> None:
  seg = slice(s, e)
  v = a[seg, C["v"]]
  pr = a[seg, C["pressed"]] > 0.5
  free = ~pr
  des = a[seg, C["desCurv"]] * v ** 2
  act = a[seg, C["act"]]
  sent = a[seg, C["sent"]]
  mdl = a[seg, C["mdlCurv"]] * v ** 2
  road = a[seg, C["laneCurv"]] * v ** 2
  lane = a[seg, C["laneOff"]]
  lane_ok = (a[seg, C["lp1"]] > 0.5) & (a[seg, C["lp2"]] > 0.5) & np.isfinite(lane)
  n = e - s
  acc.n += n
  acc.free += int(free.sum())
  acc.pressed += int(pr.sum())
  acc.err_sq += float(np.sum(((act - des) ** 2)[free]))

  # plot 6 agreement: the controller's desired lateral accel (green) against the measured one (yellow). The car may be
  # anywhere along what the request did over the last steering delay (MATCH_METHOD); the first delay of a stretch has
  # no full window and is left out
  k = 0 if delay is None else int(np.clip(np.rint(np.median(delay[seg]) / DT), 0, max(n - 1, 0)))
  req = a[seg, C["des"]]
  tol = np.maximum(MATCH_TOL_ABS, MATCH_TOL_REL * np.abs(req))
  lo, hi, lo0, hi0 = req - tol, req + tol, req.copy(), req.copy()
  pd = req.copy()                                    # the request due now (made one delay ago): curve or straight
  if k > 0:
    lo, hi, lo0, hi0 = _trailing(lo, k, np.min), _trailing(hi, k, np.max), _trailing(req, k, np.min), _trailing(req, k, np.max)
    pd = np.r_[np.full(k, np.nan), req[:-k]]
  pa = act
  okp = free & np.isfinite(pd) & np.isfinite(pa) & np.isfinite(lo) & np.isfinite(hi)
  pd, pa, ps, lo, hi, lo0, hi0 = pd[okp], pa[okp], sent[okp], lo[okp], hi[okp], lo0[okp], hi0[okp]
  inside = (pa >= lo) & (pa <= hi)
  e_abs = np.maximum(0.0, np.maximum(lo0 - pa, pa - hi0))   # how far the car was from the request's path
  # torque already at the limit with the car still turning less than asked: the car's steering cap, not the tuning
  limit = (np.abs(ps) >= SAT) & ~inside & ((pd - pa) * np.sign(pd) > 0)
  bend = np.abs(pd) > CURVE_LA
  acc.curve_limit[0] += int(np.sum(limit & bend))
  acc.curve_limit[1] += int(np.sum(bend))
  use = ~limit
  acc.match_err += float(e_abs[use].sum())
  acc.match_mag += float(np.maximum(np.abs(pa), np.abs(pd))[use].sum())
  for key, m in (("curve", bend), ("straight", np.abs(pd) < STRAIGHT_LA), ("all", np.ones_like(inside))):
    acc.match[key][0] += int(np.sum(inside & m & use))
    acc.match[key][1] += int(np.sum(m & use))
  acc.match_delays.append((k * DT, int(okp.sum())))
  acc.sat += int(np.sum((np.abs(sent) >= 0.99)[free]))

  # torque jitter: 0.25 s high-pass spread, and 0.5 s windows whose detrended torque swings by more than 0.1
  if n > 100:
    acc.jit.append(float(np.std((sent - sm(sent, 25))[30:-30])))
  hp = sent - sm(sent, 50)
  for w in range(25, n - 75, 50):
    if free[w:w + 50].all():
      acc.wob_windows += 1
      if np.ptp(hp[w:w + 50]) > 0.1:
        acc.wob += 1

  # curve tracking by speed band
  hi = (np.abs(des) > CURVE_LA) & free
  low = v < LOW_SPEED
  for band, m in (("low", hi & low), ("high", hi & ~low)):
    if m.any():
      acc.ratio[band].append(np.abs(act[m]) / np.abs(des[m]))

  # controller overshoot: the car beyond the demand by >= 0.6, then the other way by >= 0.4 within 2 s
  err = sm(act - des, 15)
  err[pr] = 0
  acc.over += len(swings(err, 0.6, 0.4, 200))
  # demand swing: the demand itself reverses while the road does not
  d = sm(des, 15)
  for k in swings(d - sm(d, 300), 0.6, 0.4, 200):
    rr = road[k:k + 200]
    if np.isfinite(rr).all() and (np.sign(rr.max()) == np.sign(rr.min()) or np.ptp(rr) < 0.5):
      acc.demand_swings += 1
  # torque-limit releases the controller made (steering stayed on, driver off the wheel)
  for k in releases(sent):
    if not pr[k:k + 50].any():
      acc.rel_ctrl += 1

  # demand cut by the lateral accel limit (model asked beyond it) and where the car then sat in the lane
  sgn = np.sign(sm(des, 50))
  fast = v > 30 / 3.6
  clipped = free & fast & (np.abs(mdl) > lal) & (np.abs(mdl) - np.abs(des) > 0.2)
  acc.clip_rows += int(clipped.sum())
  acc.clip_sat += int(np.sum(clipped & (np.abs(sent) >= 0.99)))
  outward = lane * sgn                       # + = toward the outside of the curve
  m = clipped & lane_ok
  if m.any():
    acc.clip_out.append(outward[m])
  m = free & fast & ~clipped & (np.abs(des) > 1.5) & lane_ok
  if m.any():
    acc.curve_out.append(outward[m])

  # steady curves: the remaining under-turn after 1 s (integrator) and an overshoot right after the exit (windup)
  steady = free & (np.abs(des) > 1.2)
  for k, j in stretches(steady, 300):
    if np.ptp(sm(des[k:j], 50)[50:-50]) < 1.0:
      acc.bias.append(float(np.mean(((des - act) * np.sign(des))[k + 100:j])))
      tail = slice(j, min(j + 150, n))
      if j + 50 < n and free[tail].all() and np.abs(des[j:j + 100]).min() < 0.5:
        if np.max((act[tail] - des[tail]) * np.sign(des[j - 1])) > 0.5:
          acc.exit_over += 1


def _takeovers(acc: _Acc, a: np.ndarray, C: dict, lal: float) -> None:
  v = a[:, C["v"]]
  lat = a[:, C["latActive"]] > 0.5
  pr = a[:, C["pressed"]] > 0.5
  sent = a[:, C["sent"]]
  drv = a[:, C["drvTq"]]
  des = a[:, C["desCurv"]] * v ** 2
  mdl = a[:, C["mdlCurv"]] * v ** 2
  road = a[:, C["laneCurv"]] * v ** 2
  k = 150
  while k < len(a) - 30:
    if pr[k] and not pr[k - 1] and lat[k - 150:k].all() and not pr[k - 150:k].any() and v[k] > LAT_MIN_SPEED:
      op = float(np.mean(sent[k - 30:k]))
      osign = np.sign(op) if abs(op) > 0.05 else 0.0
      dsign = np.sign(np.mean(drv[k:k + 30]))
      kind = "against" if osign and dsign == -osign else ("with" if osign and dsign == osign else "neutral")
      acc.takeovers[kind] += 1
      w = slice(k - 50, k)
      if kind == "with" and np.mean(np.abs(mdl[w]) - np.abs(des[w])) > 0.2 and np.mean(np.abs(mdl[w])) > lal:
        acc.with_clipped += 1
      rw = road[w]
      if kind == "against" and v[k] < LOW_SPEED and np.isfinite(rw).all():
        if np.mean((des[w] - rw) * np.sign(np.mean(des[w]) or 1.0)) > 0.5:
          acc.against_low_demand_over_road += 1
      k += 200
      continue
    k += 1


def drive_metrics(segments: list[tuple[np.ndarray, dict]], lal: float, checkpoint=None, steer_delay: float = 0.0) -> dict:
  """segments: (rows, column index) per log segment; lal: the lateral accel limit the drive used (m/s^2);
  steer_delay: SteerActuatorDelay in seconds (0: the learned delay logged per row). checkpoint() runs between segments
  (the runner's pacing)."""
  acc = _Acc()
  for a, C in segments:
    if checkpoint is not None:
      checkpoint()
    if len(a) < MIN_STRETCH:
      continue
    v = a[:, C["v"]]
    ok = (a[:, C["latActive"]] > 0.5) & (v > LAT_MIN_SPEED)
    delay = delay_rows(a, C, steer_delay)
    for s, e in stretches(ok, MIN_STRETCH):
      _stretch(acc, a, C, s, e, lal, delay)
    _takeovers(acc, a, C, lal)
    if "faultTemp" in C:
      f = a[:, C["faultTemp"]] > 0.5
      acc.eps_refusals += int(np.sum(f[1:] & ~f[:-1] & (v[1:] > LAT_MIN_SPEED)))

  minutes = acc.n * DT / 60
  free = max(acc.free, 1)
  ratio = {b: (float(np.median(np.concatenate(r))) if r and sum(len(x) for x in r) >= 200 else None) for b, r in acc.ratio.items()}
  ratio_n = {b: int(sum(len(x) for x in r)) for b, r in acc.ratio.items()}

  def cat_median(parts):
    return float(np.median(np.concatenate(parts))) if parts and sum(len(x) for x in parts) >= 100 else None

  per_min = (lambda x: x / minutes) if minutes > 0 else (lambda x: 0.0)

  def inside_pct(key, minimum=200):
    k, n = acc.match[key]
    return round(k / n * 100, 1) if n >= minimum else None

  lim, bends = acc.curve_limit
  delay_n = sum(c for _, c in acc.match_delays)
  # the delay most of the compared time was judged with
  delay_s = None
  if delay_n:
    ds = sorted(acc.match_delays)
    half, run = delay_n / 2, 0
    for d, c in ds:
      run += c
      if run >= half:
        delay_s = round(d, 2)
        break

  return {
    "lat_minutes": round(minutes, 2),
    "pressed_pct": round(acc.pressed / max(acc.n, 1) * 100, 1),
    "curve_seconds": round(sum(ratio_n.values()) * DT, 1),
    "err": round(float(np.sqrt(acc.err_sq / free)), 3) if acc.free else None,
    # 100 x (1 - sum|actual - desired| / sum max(|actual|, |desired|)): the average share of the request the car met
    "match_pct": round(max(0.0, 1 - acc.match_err / acc.match_mag) * 100, 1) if acc.match_mag > 1.0 else None,
    "match_curve_pct": inside_pct("curve"),
    "match_straight_pct": inside_pct("straight"),
    "match_all_pct": inside_pct("all"),
    "match_method": MATCH_METHOD,
    "match_delay_s": delay_s,
    # share of curve time (|request| > CURVE_LA) the torque was at the limit and the car still turned less than asked;
    # left out of the match figures above
    "curve_limit_pct": round(lim / bends * 100, 1) if bends >= 200 else None,
    "ratio_low": None if ratio["low"] is None else round(ratio["low"], 3),
    "ratio_high": None if ratio["high"] is None else round(ratio["high"], 3),
    "curve_seconds_low": round(ratio_n["low"] * DT, 1),
    "curve_seconds_high": round(ratio_n["high"] * DT, 1),
    "sat_pct": round(acc.sat / free * 100, 2),
    "jit": round(float(np.median(acc.jit)), 4) if acc.jit else None,
    "wobble_pct": round(acc.wob / acc.wob_windows * 100, 1) if acc.wob_windows else None,
    "overshoot_per_min": round(per_min(acc.over), 2),
    "demand_swing_per_min": round(per_min(acc.demand_swings), 2),
    "release_per_min": round(per_min(acc.rel_ctrl), 2),
    "clip_seconds": round(acc.clip_rows * DT, 1),
    "clip_sat_pct": round(acc.clip_sat / acc.clip_rows * 100, 1) if acc.clip_rows else None,
    "clip_outward_cm": None if cat_median(acc.clip_out) is None else round(cat_median(acc.clip_out) * 100, 1),
    "curve_outward_cm": None if cat_median(acc.curve_out) is None else round(cat_median(acc.curve_out) * 100, 1),
    "steady_curves": len(acc.bias),
    "steady_bias": round(float(np.median(acc.bias)), 3) if acc.bias else None,
    "exit_overshoots": acc.exit_over,
    "takeovers": dict(acc.takeovers),
    "takeovers_per_min": round(per_min(sum(acc.takeovers.values())), 2),
    "takeovers_with_clipped": acc.with_clipped,
    "takeovers_against_model_over_road": acc.against_low_demand_over_road,
    "eps_refusals": acc.eps_refusals,
  }
