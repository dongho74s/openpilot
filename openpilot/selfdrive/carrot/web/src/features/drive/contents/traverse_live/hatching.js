// Ground that nobody may drive on, in both modes: it is many bars, stripes and the pieces of a rim, that begin at a line. A new message puts the
// line and these bars a little elsewhere, and each glides there in its own way; so that nothing comes apart, every corner of a bar is held by
// how far along the road it is and how far beside the line, and goes where that line is drawn. Plain calculation.
import { settle } from './ffsd_clock.js';
import { LaneEnds, grounded, laneEnds } from './lane_ends.js';

const GLIDE = 5, FAR_M = 2.5, NEAR_LINE_M = 0.4, STRIPE_M = 0.6;       // a stripe leads away from the line, a piece of the rim runs along it

/** A message's middle of our lane: at(x) gives [metres to the right, slope]; null: there is none. */
function middleOf(xy) {
  const n = xy ? xy.length >> 1 : 0, x = [], y = [], m = [];
  for (let i = 0; i < n; i++) { if (!Number.isFinite(xy[2 * i]) || !Number.isFinite(xy[2 * i + 1]) || (i && xy[2 * i] <= x[i - 1])) return null; x.push(xy[2 * i]); y.push(xy[2 * i + 1]); }
  if (n < 2) return null;
  for (let i = 0; i < n; i++) { const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); m.push((y[b] - y[a]) / (x[b] - x[a])); }
  return (at) => {
    let i = 0;
    while (i < n - 2 && x[i + 1] < at) i++;
    const h = x[i + 1] - x[i], u = (at - x[i]) / h, v = 1 - u;
    if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1; return [y[k] + m[k] * (at - x[k]), m[k]]; }
    return [y[i] * v * v * (1 + 2 * u) + y[i + 1] * u * u * (3 - 2 * u) + h * u * v * (m[i] * v - m[i + 1] * u), m[i] * v + m[i + 1] * u];
  };
}
const spread = (list) => Math.max(...list) - Math.min(...list), middle = (list) => list.sort((a, b) => a - b)[list.length >> 1];

/** The hatched ground of a message, with the lines that have heard it. list: [{ pts: on the ground, held: what this gave it before, or none }];
 * pose: where the car was; along(x): metres along the road of what is x metres ahead. */
export function holdHatching(list, msg, lines, pose, along) {
  const at = middleOf(msg.center), wide = msg.laneWidth, told = [], c = Math.cos(pose.h), s = Math.sin(pose.h);
  if (!at || !(wide > 1.5 && wide < 6) || !(lines?.count > 1 || lines?.total > 1)) { for (const o of list) o.held = null; return; }
  for (const o of list) {
    const n = o.pts.length >> 1, feet = [], off = [];
    for (let i = 0; i < n; i++) {
      const dx = o.pts[2 * i] - pose.x, dy = o.pts[2 * i + 1] - pose.y, x = dx * c - dy * s, y = dx * s + dy * c;
      let foot = x, lat, slope;
      for (let k = 0; k < 5; k++) { [lat, slope] = at(foot); if (k < 4) foot += ((x - foot) + (y - lat) * slope) / (1 + slope * slope); }       // what it is right beside
      feet.push(foot); off.push(((y - lat) - (x - foot) * slope) / Math.sqrt(1 + slope * slope));
    }
    told.push({ o, n, feet, off, side: off.reduce((a, b) => a + b, 0) < 0 ? -1 : 1 });
  }
  const own = (msg.lines || []).filter((l) => Number.isInteger(l?.place)).map((l) => {
    const ends = laneEnds(l), aside = ends && new LaneEnds(grounded(ends, (x) => x, wide));
    return { place: l.place, at: (x) => (l.place - 0.5 + (aside ? aside.aside(x) : 0)) * wide };
  });
  for (const side of [-1, 1]) {
    const mine = told.filter((one) => one.side === side), stripes = mine.filter((one) => spread(one.off) > STRIPE_M);
    let line = null, best = NEAR_LINE_M;
    for (const one of stripes.length ? own : []) {
      const away = middle(stripes.map(({ off, feet }) => { let k = 0; off.forEach((v, i) => { if (Math.abs(v) < Math.abs(off[k])) k = i; }); return Math.abs(off[k] - one.at(feet[k])); }));
      if (away < best) { best = away; line = one; }
    }
    const known = [], fresh = [];
    for (const { o, n, feet, off } of mine) {
      const held = { lines, place: line ? line.place : 0.5, lanes: lines.lanes, mark: Float64Array.from(feet, along), aside: Float64Array.from(off, (v, i) => v - (line ? line.at(feet[i]) : 0)),
        left: new Float64Array(2 * n), going: new Float64Array(2 * n) }, was = o.held;
      if (was && was.lines === lines && was.mark.length === n) {
        for (let i = 0; i < n; i++) {
          const mark = was.mark[i] + was.left[2 * i];
          held.left[2 * i] = mark - held.mark[i]; held.left[2 * i + 1] = was.aside[i] + was.left[2 * i + 1] + lineAt(was, mark) - held.aside[i] - lineAt(held, held.mark[i]);
        }
        if (held.left.every((v) => Math.abs(v) < FAR_M)) { held.going.set(was.going); known.push(held); } else held.left.fill(0);
      } else fresh.push(held);
      o.held = held;
    }
    for (const held of known.length ? fresh : []) for (let i = 0; i < held.mark.length; i++) {       // what comes anew goes over with what is beside it
      let near = Infinity;
      for (const one of known) for (let k = 0; k < one.mark.length; k++) {
        const d = (one.mark[k] - held.mark[i]) ** 2 + (one.aside[k] - held.aside[i]) ** 2;
        if (d < near) { near = d; for (const e of [0, 1]) { held.left[2 * i + e] = one.left[2 * k + e]; held.going[2 * i + e] = one.going[2 * k + e]; } }
      }
    }
  }
}
/** Metres from the middle of our lane to the line that something is held by, as it is drawn `mark` metres along the road. */
function lineAt({ lines, place, lanes }, mark) {
  const now = place - (lines.lanes - lanes), line = lines.tracks.find((o) => o.place === now);       // (we may have changed lanes since)
  return lines.offset(line ? lines.lies(line, mark)[0] : now);
}
/** Where it is seen now, into `out`; false: its road is not drawn, and it lies where it was told. */
export function hatchingAt(held, dt, out) {
  if (!held || !(held.lines.count > 1)) return false;
  const { lines, mark, aside, left, going } = held, near = lines.along[0], far = lines.along[lines.n - 1];
  for (let i = 0; i < left.length; i++) settle(left, going, i, GLIDE, dt);
  for (let i = 0; i < mark.length; i++) {
    const along = mark[i] + left[2 * i], x = lines.ahead(along), on = Math.max(near, Math.min(far, x)), slope = lines.slopeAt(on), y = lines.at(lines.lat, on) + slope * (x - on);
    const off = (lineAt(held, along) + aside[i] + left[2 * i + 1]) / Math.sqrt(1 + slope * slope);
    out[2 * i] = x - slope * off; out[2 * i + 1] = y + off;
  }
  return true;
}
