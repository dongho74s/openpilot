// Pretty mode's road paint and traffic light: the road's lines, crosswalks, stop lines, arrows, symbols and posts
// (roadMarks), and the light we stop at. Pure state and geometry; pretty_view.js draws it.
//
// The comma tidies the road up (roadmarksd.py): parallel lanes of one width, everything set straight into them. It is
// drawn as it comes. roadMarks comes at 10 Hz and the screen draws at 60. Between two messages everything on the road is
// carried by our own motion (the message's speed and yaw rate): each message is placed in a frame fixed to the ground
// where the car was at its picture's time, and drawn from where the car is now. Coordinates are modelV2's: x forward,
// y right, metres. Without fresh, valid messages RoadPaint.update() returns null and only what the model knows is drawn.
import { EDGE_OUT_M, FRONT_M, ROAD_NEAR_M, SCENE_FAR_M, SHAPE, approach, ease, forwardSamples, lateralAt, lineHalf,
  sceneDepth, sceneHeading, smooth } from './pretty_model.js';
import { Curve, Gaps, SideRoads, across, runsWithout } from './pretty_sides.js';
import { BENDS_MOST, LaneEnds, grounded, laneEnds, sameEnds } from './lane_ends.js';
import { hatchingAt, holdHatching } from './hatching.js';

export const MARKS_FRESH_S = 0.5;       // no message for this long, or an invalid one: the marks fade away
export const PICTURE_MAX_S = 0.7;       // and a picture older than this says nothing any more, however late or often its message comes
export const PLAN_FRESH_S = 1.5;
const FADE_IN_S = 0.3, FADE_OUT_S = 0.3;
const SHIFT_TAU_S = 0.15;               // a mark whose place is corrected by a new message glides there
const ARROW_AHEAD_M = 3, ARROW_BESIDE_M = 1, ARROW_FADE_S = 0.3;   // our own lane's arrow is gone before we are over it
const SHIFT_MAX_M = 2.0;                // further than this it is another mark
const HISTORY_S = 1.5, OFFSET_RESET_S = 10, OFFSET_DRIFT_S = 0.001;
const MAX_MARKS = 200, MAX_POSTS = 80, MAX_POINTS = 6000, MAX_MARK_POINTS = 400;

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const finite = (v, fallback = 0) => (Number.isFinite(Number(v)) ? Number(v) : fallback);

/** Marks: full to 30 m, gone at 74 m. */
export const markFade = (forward) => 1 - smooth(forward, 30, 74);
/** The stripes of ground that nobody may drive on are that much fainter than what else is painted there. */
export const HATCH = 0.7;

/** Where the car was on the ground over the last moments: x, y (m), h (rad, left positive), s (m driven). */
export class EgoTrack {
  constructor() { this.reset(); }
  reset() { this.x = 0; this.y = 0; this.h = 0; this.s = 0; this.v = 0; this.w = 0; this.t = null; this.hist = []; }
  advance(t, v, w) {
    const dt = this.t === null ? 0 : t - this.t;
    if (dt < 0 || dt > HISTORY_S) { this.reset(); return this.advance(t, v, w); }
    this.v = v; this.w = w;
    const p = this.step(this, dt);
    this.x = p.x; this.y = p.y; this.h = p.h; this.s = p.s; this.t = t;
    this.hist.push({ t, x: p.x, y: p.y, h: p.h, s: p.s });
    while (this.hist.length > 2 && t - this.hist[0].t > HISTORY_S) this.hist.shift();
    return undefined;
  }
  step(p, dt) {
    const ds = this.v * dt, mid = p.h + this.w * dt / 2;
    return { x: p.x + ds * Math.cos(mid), y: p.y - ds * Math.sin(mid), h: p.h + this.w * dt, s: p.s + ds };
  }
  at(t) {
    const h = this.hist;
    if (!h.length) return { x: this.x, y: this.y, h: this.h, s: this.s };
    if (t <= h[0].t) return this.step(h[0], t - h[0].t);
    for (let i = h.length - 1; i > 0; i--) {
      if (h[i - 1].t > t) continue;
      const a = h[i - 1], b = h[i], f = b.t - a.t > 1e-9 ? Math.min(1, (t - a.t) / (b.t - a.t)) : 1;
      return { x: a.x + (b.x - a.x) * f, y: a.y + (b.y - a.y) * f, h: a.h + (b.h - a.h) * f, s: a.s + (b.s - a.s) * f };
    }
    return h[h.length - 1];
  }
}

/** A given strength that is no number: what carries it is not drawn at all. */
const sound = (alpha) => alpha === undefined || Number.isFinite(alpha);

/** [x0, y0, ...] seen from pose p, onto the ground frame. Every outline comes out in the same turning direction, so
 * outlines filled together never cancel each other out. */
function toGround(xy, p) {
  const n = xy.length >> 1, out = new Float64Array(n * 2), c = Math.cos(p.h), s = Math.sin(p.h);
  let area = 0;
  for (let i = 0, j = n - 1; i < n; j = i++) area += xy[2 * j] * xy[2 * i + 1] - xy[2 * i] * xy[2 * j + 1];
  for (let i = 0; i < n; i++) {
    const k = area < 0 ? n - 1 - i : i, x = xy[2 * k], y = xy[2 * k + 1];
    out[2 * i] = p.x + x * c + y * s; out[2 * i + 1] = p.y - x * s + y * c;
  }
  return out;
}
function centre(pts) {
  let x = 0, y = 0;
  for (let i = 0; i < pts.length; i += 2) { x += pts[i]; y += pts[i + 1]; }
  return [x / (pts.length / 2), y / (pts.length / 2)];
}
const usable = (xy) => Array.isArray(xy) && xy.length >= 6 && xy.length <= 2 * MAX_MARK_POINTS && xy.length % 2 === 0
  && xy.every((v, i) => Number.isFinite(v) && (i % 2 ? Math.abs(v) < 60 : v > -20 && v < 150));

// ---------- the lines of the road ----------
export const LINE_NEAR_M = -14;           // further back than the road's near end: in a bend the outer lines need it
export const DOUBLE_OFFSET_M = 0.15;      // two lines: each this far off the middle
const CENTER_TAU_S = 0.15, WIDTH_TAU_S = 0.3, LOOK_FADE_S = 0.3, ROAD_FADE_S = 0.4;
const KERB_TAU_S = 0.2, KERB_MAX_M = 60, RIM_LEAST_M = 1, KERB_END_M = 4;
const PAST_M = 0.15, WITHIN_M = 0.4, PAST_NEAR_M = 50;    // a line this near the road's end, or beyond it, is not one; it is again this far within
const KNOTS = 64, MAX_PLACE = 12, MIN_DEPTH = 1.2, CORNERS_MOST = 12 + 10 * BENDS_MOST;
/** The parts of each kind of line: [offset (m, right positive), dashed]. */
export const PARTS = {
  solid: [[0, false]], dashed: [[0, true]], doubleSolid: [[-DOUBLE_OFFSET_M, false], [DOUBLE_OFFSET_M, false]],
  solidDashed: [[-DOUBLE_OFFSET_M, false], [DOUBLE_OFFSET_M, true]], dashedSolid: [[-DOUBLE_OFFSET_M, true], [DOUBLE_OFFSET_M, false]],
};
/** Two drawings of the same thing changing places: the new one comes in over the old one, which leaves after that, so
 * that where both have paint nothing gets fainter on the way. */
export const comes = (w) => Math.min(1, 2 * w);
export const leaves = (w) => Math.min(1, 2 * (1 - w));

/** Where the road ends on one side (-1 left, 1 right): the message's metres from the middle and strength at each of its points, and
 * the same for the drawing at every step along the road. */
export class Rim {
  constructor(side) { this.side = side; this.to = new Float64Array(KNOTS); this.tilt = new Float64Array(KNOTS); this.part = new Float64Array(KNOTS);
    this.gaps = new Gaps(); this.runs = new Float64Array(3 * 16); this.cuts = 0; this.reset(); }
  reset() { this.on = false; this.blind = true; this.show = 0; this.most = 0; this.open = 0; this.flat = true; this.even = true; this.base = 0; this.end = 0; this.gaps.clear(); this.cuts = 0; }
  room(n) {
    for (const name of ['dist', 'seen', 'offDist', 'offSeen', 'out', 'shut', 'glow', 'mouth']) this[name] = new Float64Array(n);
    // dist: metres to the kerb; glow: how much of it is seen; out: how far the road's surface goes; shut: whether it ends there or
    // melts away; mouth: whether another road leaves it there (its ground goes on from ours)
  }
  /** What a message says, if it says it for each of the `count` points. */
  tell(dist, part, count) {
    this.on = Array.isArray(dist) && Array.isArray(part) && dist.length === count && part.length === count
      && dist.every((v) => v >= 0 && v < KERB_MAX_M) && part.every((v) => v >= 0 && v <= 1.001);
    this.blind = !this.on;
    if (!this.on) return;
    const n = Math.min(KNOTS, count), known = (i) => part[i] > 0.01 || dist[i] >= RIM_LEAST_M;
    this.blind = true;
    for (let i = 0; i < n; i++) {
      this.part[i] = part[i];
      // nobody knows the end there: no distance either. The nearest one that is known, so that the curve does not dive to the middle
      let near = 0;
      while (near < n && !(i - near >= 0 && known(i - near)) && !(i + near < n && known(i + near))) near++;
      if (near >= n) continue;
      this.to[i] = i - near >= 0 && known(i - near) ? dist[i - near] : dist[i + near]; this.blind = false;
    }
  }
  /** The slopes at the points: a curve through them without humps of its own. */
  bend(kx, count) {
    for (let i = 0; i < count; i++) {
      const a = i ? (this.to[i] - this.to[i - 1]) / (kx[i] - kx[i - 1]) : 0, b = i < count - 1 ? (this.to[i + 1] - this.to[i]) / (kx[i + 1] - kx[i]) : 0;
      this.tilt[i] = a * b > 0 ? 2 * a * b / (a + b) : 0;
    }
  }
  lay(j, i, h, u) {
    const { to, tilt, part } = this;
    if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1; this.dist[j] = to[k]; this.seen[j] = part[k]; return; }
    const v = 1 - u;
    this.dist[j] = to[i] * v * v * (1 + 2 * u) + to[i + 1] * u * u * (3 - 2 * u) + h * u * v * (tilt[i] * v - tilt[i + 1] * u);
    this.seen[j] = part[i] * v + part[i + 1] * u;
  }
  /** Where its kerb is drawn (runs: from, to, strength; whole: all along) and where it is not. */
  cut(dt, s, near, along, ends) {
    this.gaps.step(dt, s + near);
    const { gaps: { list }, mouth, runs } = this;
    this.cuts = runsWithout(runs, [...list, ...ends], s, near); this.whole = !list.length && !ends.length;
    mouth.fill(0);
    for (const o of list) for (let j = 0; j < mouth.length; j++) if (along[j] > o.a - s - 0.5 && along[j] < o.b - s + 0.5) mouth[j] = Math.max(mouth[j], o.w);
  }
  /** base: how far out its last line runs, a number or one for each step; end: how sure it is that the road ends there. */
  step(dt, base, end) {
    const each = typeof base === 'number' ? null : base, { dist, seen, offDist, offSeen, out, shut, glow, mouth } = this, n = dist.length, keep = 1 - ease(dt, KERB_TAU_S);
    this.show = approach(this.show, this.on ? 1 : 0, dt, FADE_IN_S);
    this.most = 0; let least = 1, whole = 0, dim = Infinity;
    for (let j = 0; j < n; j++) {
      offDist[j] *= keep; offSeen[j] *= keep; dist[j] = Math.max(0, dist[j] + offDist[j]); seen[j] = clamp(seen[j] + offSeen[j], 0, 1);
      shut[j] = end + (seen[j] - end) * this.show; glow[j] = seen[j] * this.show;
      if (mouth[j] > shut[j]) shut[j] = mouth[j];
      if (each) base = each[j];
      out[j] = base + (dist[j] - base) * Math.max(glow[j], mouth[j]) + EDGE_OUT_M * shut[j];       // where the end is not seen the last line is what there is
      if (glow[j] > this.most) this.most = glow[j]; if (glow[j] < dim) dim = glow[j];
      if (shut[j] < least) least = shut[j]; if (shut[j] > whole) whole = shut[j];
    }
    this.open = 1 - least; this.flat = whole - least < 0.004; this.even = this.most - dim < 0.004;
  }
}

/** The road's lines from roadMarks: they run side by side along the middle of our lane, one lane width apart, and every
 * dashed one has the same dashes in the same places. Between two messages the middle is carried by the car's motion; a
 * new one is reached gently. When we change lanes the message counts from another lane: here the lines keep their place
 * and only their numbers change. update() once per drawn frame, then `strokes` and trace() give what to draw. */
export class RoadLines {
  constructor() {
    this.rims = [new Rim(-1), new Rim(1)]; this.shape = SHAPE;       // shape: how lines are painted (FFSD mode sets its own)
    this.reach(LINE_NEAR_M);
    this.knots = new Float64Array(KNOTS * 2); this.kx = new Float64Array(KNOTS); this.ky = new Float64Array(KNOTS); this.km = new Float64Array(KNOTS);
    this.solid = new Float64Array(3 * 32); this.dash = new Float64Array(3 * 96);   // painted stretches: from, to, strength
    this.strokes = []; this.pool = [];
    this.openings = new Gaps(CENTER_TAU_S); this.finish = new Gaps(); this.runs = new Float64Array(3 * 8); this.wall = new Curve();      // where no line is; beyond the end of our road
    this.reset();
  }
  /** Where the lines begin, metres ahead of the camera: FFSD mode's 3D road shows more of them behind us. */
  reach(near) {
    if (near === this.near) return;
    this.near = near;
    this.along = Float64Array.from(forwardSamples(near, SCENE_FAR_M, 1.5, 0.08)); this.n = this.along.length; this.i10 = this.along.findIndex((x) => x >= 10);
    const { n } = this;
    this.lat = new Float64Array(n); this.slope = new Float64Array(n);     // the middle of our lane at `along`, now
    this.sin = new Float64Array(n); this.cos = new Float64Array(n);
    this.off = new Float64Array(n);                                       // what is left of the way over to it
    for (const name of ['px', 'py', 'ph']) this[name] = new Float64Array(n + CORNERS_MOST);
    for (const rim of this.rims) rim.room(n);
  }
  reset() {
    this.run = (this.run || 0) + 1;       // another road from now on: what was held by its lines is not held by these
    this.count = 0; this.lanes = 0; this.on = false; for (const rim of this.rims) rim.reset(); this.off.fill(0); this.width = this.wide = 3.4; this.show = 0; this.tracks = []; this.openings.clear(); this.finish.clear(); this.cuts = 0; this.end = null; this.whole = true; this.ended = false; this.driven = 0;
    this.solids = 0; this.dashes = 0; this.left = 0; this.right = 1; this.strokes.length = 0;
  }

  /** The middle as it lies on the ground (knots), seen from where the car is now, into lat and slope at `along`. */
  carry(ego) {
    const { knots, kx, ky, km, count, lat, slope, along, n, rims } = this, c = Math.cos(ego.h), s = Math.sin(ego.h);
    for (let i = 0; i < count; i++) {
      const dx = knots[2 * i] - ego.x, dy = knots[2 * i + 1] - ego.y;
      kx[i] = dx * c - dy * s; ky[i] = dx * s + dy * c;
      if (i && kx[i] - kx[i - 1] < 0.2) return false;        // turned too far away from it
    }
    for (let i = 0; i < count; i++) {
      const a = Math.max(0, i - 1), b = Math.min(count - 1, i + 1);
      km[i] = (ky[b] - ky[a]) / (kx[b] - kx[a]);
    }
    for (let j = 0, i = 0; j < n; j++) {
      const x = along[j];
      while (i < count - 2 && kx[i + 1] < x) i++;
      const h = kx[i + 1] - kx[i], u = (x - kx[i]) / h;
      if (u <= 0) { lat[j] = ky[i] + km[i] * (x - kx[i]); slope[j] = km[i]; }
      else if (u >= 1) { lat[j] = ky[i + 1] + km[i + 1] * (x - kx[i + 1]); slope[j] = km[i + 1]; }
      else {       // a smooth curve through the knots
        const v = 1 - u;
        lat[j] = ky[i] * v * v * (1 + 2 * u) + ky[i + 1] * u * u * (3 - 2 * u) + h * u * v * (km[i] * v - km[i + 1] * u);
        slope[j] = km[i] * v + km[i + 1] * u;
      }
      rims[0].lay(j, i, h, u); rims[1].lay(j, i, h, u);
    }
    return true;
  }

  /** A new message: its middle and lines, seen from `pose`; the car is at `ego` now. */
  observe(msg, pose, ego) {
    const xy = msg.center || [], wide = finite(msg.laneWidth), lines = [];
    for (const l of msg.lines || []) if (Number.isInteger(l?.place) && Math.abs(l.place) <= MAX_PLACE && PARTS[l.style] && sound(l.alpha)) lines.push(l);
    let count = Math.min(KNOTS, xy.length >> 1);
    for (let i = 0; i < 2 * count; i++) if (!Number.isFinite(xy[i]) || (i > 1 && i % 2 === 0 && xy[i] <= xy[i - 2])) count = 0;
    this.lose();
    if (count < 2 || !(wide > 1.5 && wide < 6)) return;       // no road in it; without lines (at a crosswalk) there is still one
    const seen = this.count > 1 && this.carry(ego), was = this.lat[this.i10], { n, rims } = this;
    if (seen) for (let j = 0; j < n; j++) {
      this.off[j] += this.lat[j];
      for (const rim of rims) { rim.offDist[j] += rim.dist[j]; rim.offSeen[j] += rim.seen[j]; }
    }
    this.on = true;
    const c = Math.cos(pose.h), s = Math.sin(pose.h);
    for (let i = 0; i < count; i++) {
      this.knots[2 * i] = pose.x + xy[2 * i] * c + xy[2 * i + 1] * s; this.knots[2 * i + 1] = pose.y - xy[2 * i] * s + xy[2 * i + 1] * c;
    }
    this.count = count;
    if (!this.carry(ego)) { this.count = 0; this.on = false; return; }
    if (seen) {
      const lanes = Math.round((this.lat[this.i10] - was) / wide);
      for (let j = 0; j < n; j++) this.off[j] += lanes * this.width - this.lat[j];
      if (lanes) { for (const o of this.tracks) o.place -= lanes; this.left -= lanes; this.right -= lanes; this.lanes += lanes; }
      this.tellRims(msg, xy.length >> 1, lanes * this.width);
    } else { this.off.fill(0); this.width = wide; this.tracks = []; this.openings.clear(); this.finish.clear(); for (const rim of rims) rim.gaps.clear(); this.tellRims(msg, xy.length >> 1, null); }
    this.wide = wide;
    for (const l of lines) {
      let o = this.tracks.find((k) => k.place === l.place);
      if (!o) { o = { place: l.place, alpha: 0, past: null, beyond: false, target: 0, edge: 0, ends: false, on: true, looks: [] }; o.edge = l.edge ? 1 : 0; this.tracks.push(o); }
      o.on = true; o.target = clamp(finite(l.alpha, 1), 0, 1); o.ends = l.edge === true;
      this.look(o, l.style, l.color, grounded(laneEnds(l), (x) => x + pose.s, wide));
    }
    this.tracks.sort((a, b) => a.place - b.place);
    // where no line is drawn, where no kerb is, and where our road ends
    this.openings.tell(msg.open, pose.s, seen);
    rims[0].gaps.tell(msg.leftOpen, pose.s, seen); rims[1].gaps.tell(msg.rightOpen, pose.s, seen);
    this.finish.tell(msg.roadEnd > 0 && msg.roadEnd < SCENE_FAR_M ? [msg.roadEnd, 1000] : [], pose.s, seen);
  }
  /** The message says nothing of the road any more. */
  lose() { this.on = false; for (const o of this.tracks) o.on = false; for (const rim of this.rims) rim.on = false; }
  /** Where the road ends, from the message's new middle, which lies `moved` metres to the right of the last one (null: there was none). */
  tellRims(msg, points, moved) {
    const { kx, count, n } = this;
    for (const [rim, dist, part] of [[this.rims[0], msg.leftEdge, msg.leftEdgeAlpha], [this.rims[1], msg.rightEdge, msg.rightEdgeAlpha]]) {
      const known = moved !== null && rim.show > 0, shift = known ? -rim.side * moved : 0;
      rim.tell(dist, part, points);
      if (rim.blind) {
        // on its way out it stays where it is
        for (let i = 0; i < count; i++) { rim.to[i] = known ? this.at(rim.offDist, kx[i]) + shift : 0; if (!rim.on) rim.part[i] = known ? this.at(rim.offSeen, kx[i]) : 0; }
      }
      rim.bend(kx, count);
      for (let j = 0; j < n; j++) {
        this.rimAt(rim, j);
        rim.offDist[j] = known && rim.offSeen[j] > 0.02 ? rim.offDist[j] + shift - rim.dist[j] : 0; rim.offSeen[j] = known ? rim.offSeen[j] - rim.seen[j] : 0;
      }
    }
  }
  rimAt(rim, j) {
    const { kx, count, along } = this;
    let i = 0;
    while (i < count - 2 && kx[i + 1] < along[j]) i++;
    rim.lay(j, i, kx[i + 1] - kx[i], (along[j] - kx[i]) / (kx[i + 1] - kx[i]));
  }
  /** What a line looks like: the last of its looks, coming in over the one before it. While that is still to be seen another change has to
   * wait, the last one that was asked for (o.next): however often a line changes, there are two at most, and it ends as it was last told.
   * ends: where it begins, ends and runs aside, on the ground (lane_ends.js grounded), null: all along in its place. */
  look(o, style, color, ends = null) {
    const now = o.looks[o.looks.length - 1];
    o.next = null;
    if (now?.style === style && now.color === color && sameEnds(now.ends, ends)) { now.ends?.hear(ends); return; }
    if (now && comes(now.w) < 1) { o.next = { style, color, ends }; return; }
    if (now) now.w = 1;
    const one = { style, color, w: now ? 0 : 1, ends: ends && new LaneEnds(ends) };
    o.looks = now ? [now, one] : [one];
  }
  /** Once a drawn frame. */
  lookOn(o, dt, fade) {
    const now = o.looks[o.looks.length - 1];
    now.w = approach(now.w, 1, dt, fade);
    for (const look of o.looks) if (look.ends) { look.ends.step(dt); this.ended = true; }
    if (o.next) this.look(o, o.next.style, o.next.color, o.next.ends);
    if (now.w >= 1 && o.looks.length > 1 && o.looks[1] === now) o.looks = [now];
  }

  // --- lines that begin, end or run aside (ended: there are any just now) ---
  /** Metres along the road at the middle's step j, and of what is x metres ahead. */
  markOn(j) { return this.along[j] + this.driven; }
  markOf(x) { return x + this.driven; }
  /** How far ahead is what lies `mark` metres along the road. */
  ahead(mark) { return mark - this.driven; }
  /** Line o there: [lanes to the right of the middle of our lane, as its place counts them, how much of it there is]. */
  lies(o, mark) {
    const last = o.looks.length - 1, { w } = o.looks[last];
    let aside = 0, part = 0;
    o.looks.forEach(({ ends }, k) => { const much = (k < last ? 1 - w : last ? w : 1) * (ends ? ends.part(mark) : 1); part += much; if (ends) aside += much * ends.aside(mark); });
    return [o.place + (part > 0 ? aside / part : 0), part];
  }
  /** The place of the outermost line there is on that side (-1 left, 1 right) `mark` metres along the road: what `left` and `right` are for a
   * road whose lines all go on. */
  outer(side, mark) {
    const own = side < 0 ? 0 : 1, { tracks } = this;
    let out = own;
    for (let k = 0; k < tracks.length; k++) {
      const o = tracks[side < 0 ? tracks.length - 1 - k : k];
      if (side < 0 ? o.place > own : o.place < own) continue;
      const [at, part] = this.lies(o, mark), much = o.alpha * (1 - o.past) * part;
      out += ((o.place === own ? at : side < 0 ? Math.min(out, at) : Math.max(out, at)) - out) * much;
    }
    return out;
  }
  /** Whether there is lane n (0: ours, 1: the one to its right) `mark` metres along the road; the ones beside ours are, unless a line says so. */
  hasLane(n, mark) {
    const side = n < 0 ? -1 : 1, out = this.outer(side, mark);
    if (!n || (side < 0 ? n >= out - 0.5 : n + 1 <= out + 0.5)) return true;
    return Math.abs(n) === 1 && !this.tracks.some((o) => (side < 0 ? o.place <= 0 : o.place >= 1) && o.looks.some((look) => look.ends));
  }
  /** Metres from the middle to where the road's last line runs on a rim's side: one number, or one for each step. */
  last(rim) {
    if (!this.ended) return rim.side * this.offset(rim.side < 0 ? this.left : this.right);
    const out = rim.last?.length === this.n ? rim.last : rim.last = new Float64Array(this.n);
    for (let j = 0; j < this.n; j++) out[j] = rim.side * this.offset(this.outer(rim.side, this.markOn(j)));
    return out;
  }

  /** Returns whether there is anything to draw. */
  update(ego, dt) {
    if (!this.count || (!this.on && !this.tracks.length && this.show <= 0) || !this.carry(ego)) { if (this.count) this.reset(); this.show = 0; return false; }
    const keep = 1 - ease(dt, CENTER_TAU_S), e = ease(dt, CENTER_TAU_S);
    for (let j = 0; j < this.n; j++) {
      this.off[j] *= keep; this.lat[j] += this.off[j];
      this.cos[j] = 1 / Math.sqrt(1 + this.slope[j] * this.slope[j]); this.sin[j] = this.slope[j] * this.cos[j];
    }
    this.width += (this.wide - this.width) * ease(dt, WIDTH_TAU_S); this.driven = ego.s; this.ended = false;
    for (const o of this.tracks) {
      o.alpha = approach(o.alpha, o.on ? o.target : 0, dt, FADE_IN_S);
      o.edge = approach(o.edge, o.ends ? 1 : 0, dt, FADE_IN_S);
      this.lookOn(o, dt, LOOK_FADE_S);
    }
    this.show = approach(this.show, this.on ? 1 : 0, dt, ROAD_FADE_S);
    if (this.tracks.some((o) => !o.on && o.alpha <= 0)) this.tracks = this.tracks.filter((o) => o.on || o.alpha > 0);
    this.openings.step(dt, ego.s + this.near); this.finish.step(dt, ego.s + this.near);
    const ends = this.finish.list;
    this.stretches(ego.s, ends);
    this.plan();
    this.cuts = runsWithout(this.runs, [...ends], ego.s, this.near);
    for (const rim of this.rims) { rim.cut(dt, ego.s, this.near, this.along, ends); rim.step(dt, this.last(rim), rim.end); }
    this.whole = !ends.length && this.rims[0].whole && this.rims[1].whole;
    this.end = ends.length ? ends.reduce((p, o) => (o.w > p.w ? o : p)) : null;
    if (this.end) this.end = { x: this.end.a - ego.s, w: this.end.w };
    for (const o of this.tracks) this.within(o, dt);
    return this.show > 0;
  }
  /** Once in a while a message has a line on the road's end or beyond it. Nobody drives there: it fades. Our own lane's two always stay. */
  within(o, dt) {
    if (o.place === 0 || o.place === 1) { o.past = 0; o.beyond = false; return; }
    const rim = this.rims[o.place < 0 ? 0 : 1], out = Math.abs(this.offset(o.place)), { along, n } = this;
    const bent = o.looks.some((look) => look.ends);
    let sum = 0, whole = 0;
    for (let j = 0; j < n && along[j] < PAST_NEAR_M; j++) if (along[j] >= 0) {
      if (bent) { const [at, part] = this.lies(o, this.markOn(j)), much = rim.glow[j] * part; sum += (rim.dist[j] - rim.side * this.offset(at)) * much; whole += much; continue; }
      sum += (rim.dist[j] - out) * rim.glow[j]; whole += rim.glow[j];
    }
    if (whole < 1) o.beyond = false; else o.beyond = sum / whole < (o.beyond ? WITHIN_M : PAST_M);
    o.past = o.past === null ? +o.beyond : approach(o.past, o.beyond ? 1 : 0, dt, FADE_IN_S);
  }
  /** Where solid and dashed lines have paint now, the same for all of them. */
  stretches(s, ends) {
    const { solid, dash, shape: { dash: { length, period } } } = this;
    let n = 0;
    this.solids = runsWithout(solid, [...this.openings.list, ...ends], s, this.near);
    for (let a = Math.floor((s + this.near) / period) * period - s, k = 0; a < SCENE_FAR_M && k < dash.length; a += period, k++) {
      for (let i = 0; i < this.solids && n < dash.length; i += 3) {
        const from = Math.max(a, solid[i]), to = Math.min(a + length, solid[i + 1]);
        if (to - from > 0.02) { dash[n] = from; dash[n + 1] = to; dash[n + 2] = solid[i + 2]; n += 3; }
      }
    }
    this.dashes = n;
  }
  /** `strokes`: everything to draw, a line's old looks before its new one; and how far the road goes to each side. */
  plan() {
    const { strokes, tracks, solid, shape: { aside } } = this;
    strokes.length = 0;
    const add = (color, alpha, off, dashed, part, ends) => {
      if (aside) alpha *= aside(off);
      if (alpha < 0.01) return;
      const o = this.pool[strokes.length] ||= {};
      o.color = color; o.alpha = Math.round(alpha * 100) / 100; o.off = off; o.dashed = dashed; o.part = part; o.ends = ends; o.drawn = false;
      strokes.push(o);
    };
    for (let i = 0; i < this.solids; i += 3) {
      const part = solid[i + 2];
      let again = false;
      for (let k = 0; k < i; k += 3) if (solid[k + 2] === part) again = true;
      if (again) continue;
      for (const old of [true, false]) for (const o of tracks) {
        const last = o.looks.length - 1, off = this.offset(o.place), w = o.looks[last].w;
        for (let k = 0; k <= last; k++) {
          if ((k < last) !== old) continue;
          const look = o.looks[k], alpha = o.alpha * (1 - o.past) * part * (old ? look.w * leaves(w) : last ? comes(w) : 1);
          for (const [side, dashed] of PARTS[look.style]) add(look.color, alpha, off + side, dashed, part, look.ends);
        }
      }
    }
    if (!tracks.some((o) => o.on)) return;        // no lines just now: the road stays as wide as it was
    for (const rim of this.rims) rim.end = this.ends(rim.side);
    let left = 0, right = 1;
    for (let i = tracks.length - 1; i >= 0; i--) if (tracks[i].place < 0) left += (Math.min(left, tracks[i].place) - left) * tracks[i].alpha * (1 - tracks[i].past);
    for (const o of tracks) if (o.place > 1) right += (Math.max(right, o.place) - right) * o.alpha * (1 - o.past);
    this.left = left; this.right = right;
  }

  /** The paint at `place`: [[metres to the right of the middle of our lane, how much], ...]; where there is no line, or not all of one yet,
   * the place itself has the rest. */
  paint(place) {
    const out = new Map(), add = (off, w) => out.set(off, Math.min(1, (out.get(off) || 0) + w));
    let rest = 1;
    for (const { place: at, alpha, looks } of this.tracks) {
      if (at !== place && !looks.some((look) => look.ends)) continue;
      const last = looks.length - 1, { w } = looks[last];
      let gone = 0;
      looks.forEach((look, k) => {
        const here = this.beside_(look, at - place);
        gone += (k < last ? 1 - w : last ? w : 1) * (1 - here);
        if (here > 0) for (const [side] of PARTS[look.style]) add(side, alpha * here * (k < last ? look.w * leaves(w) : last ? comes(w) : 1));
      });
      rest *= 1 - alpha * (1 - gone);
    }
    if (rest > 0.01) add(0, rest);
    return [...out].map(([side, w]) => [this.offset(place) + side, w]);
  }
  /** How much of a look runs beside our car in the place `off` lanes to the left of its own. */
  beside_({ ends }, off) {
    if (!ends) return off ? 0 : 1;
    const mark = this.markOf(0);
    return ends.part(mark) * (1 - smooth(Math.abs(off + ends.aside(mark)), 0.1, 0.4));
  }
  /** Metres to the right of the middle of our lane at a place (0: our left line, 1: our right line). */
  offset(place) { return (place - 0.5) * this.width; }
  /** Adds to ctx's path what lies between two offsets from `from` to `to` metres along the middle; ends: beside a line that has some. */
  trace(ctx, vp, from, to, d0, d1, ends = null) {
    if (ends) {
      const [a, b] = this.within_(ends, from, to), d = (off) => (j) => off + ends.aside(this.markOn(j)) * this.width;
      if (b - a > 0.02) this.betweenRun(ctx, vp, d(d0), d(d1), a, b);
      return;
    }
    const { along, n } = this;
    let a = 1, b;
    while (a < n - 1 && along[a] <= from) a++;
    for (b = a; b < n - 1 && along[b] < to;) b++;
    this.corner(ctx, vp, d0, from, a, true);
    for (let i = a; i < b; i++) this.corner(ctx, vp, d0, along[i], i, false);
    this.corner(ctx, vp, d0, to, b, false); this.corner(ctx, vp, d1, to, b, false);
    for (let i = b - 1; i >= a; i--) this.corner(ctx, vp, d1, along[i], i, false);
    this.corner(ctx, vp, d1, from, a, false);
    ctx.closePath();
  }
  /** The same all along, between two offsets that change on the way: d0(j), d1(j) at the middle's step j. */
  between(ctx, vp, d0, d1) {
    const { n } = this;
    for (let j = 0; j < n; j++) this.stand(ctx, vp, d0(j), j, 0, j === 0);
    for (let j = n - 1; j >= 0; j--) this.stand(ctx, vp, d1(j), j, 0, false);
    ctx.closePath();
  }
  /** The kerb across the end of our road, or null. */
  crossKerb() {
    const { end, rims: [left, right], wall } = this;
    if (!end || end.x < this.near || end.x > SCENE_FAR_M - 1) return null;
    const at = (d) => { const s = this.at(this.sin, end.x) * d, c = this.at(this.cos, end.x) * d; return [end.x - s, this.at(this.lat, end.x) + c]; };
    return across(wall, at(-this.at(left.dist, end.x)), at(this.at(right.dist, end.x)));
  }
  /** Where our kerb ends for a side road's, that begins about [x, y]: { x, y, its way on from there as sin and cos, w: how much of ours
   * there is }, or null. before: the near one of the two. */
  kerbEnd(x, y, before) {
    const { end, near } = this, rim = this.rims[y > this.at(this.lat, x) ? 1 : 0], turn = before ? 1 : -1;
    let u = null;
    for (let k = 0; k < rim.cuts; k += 3) {
      const at = rim.runs[k + (before ? 1 : 0)];
      if (rim.runs[k + 2] > 0.5 && at > near + 0.01 && at < SCENE_FAR_M - 1 && Math.abs(at - x) < KERB_END_M && !(u !== null && Math.abs(u - x) < Math.abs(at - x))) u = at;
    }
    const across = u === null && !before && end && Math.abs(end.x - x) < KERB_END_M;      // the kerb across the end of our road
    if (across) u = end.x;
    if (u === null) return null;
    const sin = this.at(this.sin, u), cos = this.at(this.cos, u), d = rim.side * this.at(rim.dist, u);
    return { x: u - sin * d, y: this.at(this.lat, u) + cos * d, sin: across ? rim.side * cos : turn * sin, cos: across ? -rim.side * sin : turn * cos, w: across ? end.w : this.at(rim.glow, u) };
  }
  /** Along the middle from `from` to `to`: put(u, lateral, sin, cos there, i, f): f of the way from along[i - 1] to along[i]. */
  pass(from, to, put) {
    const { along, lat, sin, cos, n } = this;
    const at = (u, i) => { const f = (u - along[i - 1]) / (along[i] - along[i - 1]), g = 1 - f; put(u, lat[i - 1] * g + lat[i] * f, sin[i - 1] * g + sin[i] * f, cos[i - 1] * g + cos[i] * f, i, f); };
    let i = 1;
    while (i < n - 1 && along[i] <= from) i++;
    at(from, i);
    for (; i < n - 1 && along[i] < to; i++) at(along[i], i);
    at(to, i);
  }
  /** As between() and thread(), but only from `from` to `to`. */
  betweenRun(ctx, vp, d0, d1, from, to) {
    const back = [];
    this.pass(from, to, (u, y, s, c, i, f) => {
      this.spot(ctx, vp, u, y, s, c, d0(i - 1) * (1 - f) + d0(i) * f, 0, !back.length); back.push([u, y, s, c, d1(i - 1) * (1 - f) + d1(i) * f]);
    });
    for (let k = back.length - 1; k >= 0; k--) this.spot(ctx, vp, ...back[k], 0, false);
    ctx.closePath();
  }
  threadRun(ctx, vp, d, half, least, from, to) {
    const all = [];
    this.pass(from, to, (u, y, s, c, i, f) => all.push([u, y, s, c, d(i - 1) * (1 - f) + d(i) * f]));
    all.forEach((p, k) => this.spot(ctx, vp, ...p, -half, !k, least));
    for (let k = all.length - 1; k >= 0; k--) this.spot(ctx, vp, ...all[k], half, false, least);
    ctx.closePath();
  }
  /** A thin line at such an offset, `half` a metre wide to each side and at least `least` pixels. */
  thread(ctx, vp, d, half, least) {
    const { n } = this;
    for (let j = 0; j < n; j++) this.stand(ctx, vp, d(j), j, -half, j === 0, least);
    for (let j = n - 1; j >= 0; j--) this.stand(ctx, vp, d(j), j, half, false, least);
    ctx.closePath();
  }
  stand(ctx, vp, d, j, half, first, least = 0) { this.spot(ctx, vp, this.along[j], this.lat[j], this.sin[j], this.cos[j], d, half, first, least); }
  spot(ctx, vp, u, lateral, sin, cos, d, half, first, least = 0) {
    const depth = Math.max(MIN_DEPTH, sceneDepth(u - sin * d)), k = vp.focal / depth, y = lateral + cos * d;
    const lean = half ? Math.min(8, Math.sqrt(1 + ((y - sin / cos * depth) / vp.camH) ** 2)) : 0;
    const x = vp.cx + k * y + Math.sign(half) * Math.max(Math.abs(half) * k, least * lean);
    if (first) ctx.moveTo(x, vp.horizon + k * vp.camH); else ctx.lineTo(x, vp.horizon + k * vp.camH);
  }
  /** Where that is on the road, for the 3D road: put(forward, lateral, sin, cos, j). */
  follow(d, put) {
    const { lat, sin, cos, along, n } = this;
    for (let j = 0; j < n; j++) { const a = d(j); put(along[j] - sin[j] * a, lat[j] + cos[j] * a, sin[j], cos[j], j); }
  }
  /** The point d metres to the right of the middle at u, which lies between along[i - 1] and along[i]. */
  corner(ctx, vp, d, u, i, first) {
    const { lat, sin, cos, along } = this, f = (u - along[i - 1]) / (along[i] - along[i - 1]), g = 1 - f;
    const k = vp.focal / Math.max(MIN_DEPTH, sceneDepth(u - (sin[i - 1] * g + sin[i] * f) * d));
    const x = vp.cx + k * (lat[i - 1] * g + lat[i] * f + (cos[i - 1] * g + cos[i] * f) * d), y = vp.horizon + k * vp.camH;
    if (first) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  }
  /** The middle of a painted line there, and half its width across the screen, into px, py and ph at m. */
  point(vp, d, u, i, m, width) {
    const { lat, sin, cos, along } = this, f = (u - along[i - 1]) / (along[i] - along[i - 1]), g = 1 - f, s = sin[i - 1] * g + sin[i] * f, c = cos[i - 1] * g + cos[i] * f;
    const depth = Math.max(MIN_DEPTH, sceneDepth(u - s * d)), y = lat[i - 1] * g + lat[i] * f + c * d;
    this.px[m] = vp.cx + vp.focal / depth * y; this.py[m] = vp.horizon + vp.focal / depth * vp.camH;
    this.ph[m] = lineHalf(vp, depth, y - s / c * depth, width, this.shape.least);
  }
  /** One stroke with all its stretches. */
  stroke(ctx, vp, o) {
    const list = o.dashed ? this.dash : this.solid, n = o.dashed ? this.dashes : this.solids, width = this.shape.width[o.dashed ? 'dashed' : 'solid'];
    for (let i = 0; i < n; i += 3) if (list[i + 2] === o.part && list[i + 1] > list[i]) this.strokeRun(ctx, vp, o.off, list[i], list[i + 1], width, o.ends);
  }
  /** Where between `from` and `to` metres ahead there is anything of a line with such ends. */
  within_(ends, from, to) { return [Math.max(from, this.ahead(ends.at[0])), Math.min(to, this.ahead(ends.at[1]))]; }
  strokeRun(ctx, vp, off, from, to, width, ends = null) {
    if (ends) {
      const { px, py, ph, along, n } = this, places = [];
      [from, to] = this.within_(ends, from, to);
      if (to - from < 0.02) return;
      places.push(from, to); for (const x of along) if (x > from && x < to) places.push(x);
      for (const mark of ends.corners()) { const x = this.ahead(mark); if (x > from && x < to) places.push(x); }
      places.sort((a, b) => a - b);
      const m = Math.min(places.length, px.length);
      for (let k = 0, i = 1; k < m; k++) { while (i < n - 1 && along[i] < places[k]) i++; this.point(vp, off + ends.aside(this.markOf(places[k])) * this.width, places[k], i, k, width); }
      this.ribbon(ctx, px, py, ph, m);
      return;
    }
    const { px, py, ph, along } = this, last = this.n - 1;
    let a = 1, m = 0;
    while (a < last && along[a] <= from) a++;
    this.point(vp, off, from, a, m++, width);
    for (; a < last && along[a] < to; a++) this.point(vp, off, along[a], a, m++, width);
    this.point(vp, off, to, a, m++, width);
    this.ribbon(ctx, px, py, ph, m);
  }
  ribbon(ctx, px, py, ph, m) {
    ctx.moveTo(px[0] - ph[0], py[0]);
    for (let k = 1; k < m; k++) ctx.lineTo(px[k] - ph[k], py[k]);
    for (let k = m - 1; k >= 0; k--) ctx.lineTo(px[k] + ph[k], py[k]);
    ctx.closePath();
  }
  /** On the road itself, for the 3D road: put(forward, lateral, sin, cos of the road there) at `from`, at every step on the way
   * and at `to` metres along the middle, d metres to its right. */
  walk(from, to, d, put) {
    const { lat, sin, cos, along } = this, last = this.n - 1;
    const at = (u, i) => {
      const f = (u - along[i - 1]) / (along[i] - along[i - 1]), g = 1 - f, s = sin[i - 1] * g + sin[i] * f, c = cos[i - 1] * g + cos[i] * f;
      put(u - s * d, lat[i - 1] * g + lat[i] * f + c * d, s, c);
    };
    let i = 1;
    while (i < last && along[i] <= from) i++;
    at(from, i);
    for (; i < last && along[i] < to; i++) at(along[i], i);
    at(to, i);
  }
  /** How sure it is that the road ends at its outermost line on that side (-1 left, 1 right). */
  ends(side) {
    let w = 0;
    for (const o of this.tracks) if ((o.place > 0.5) === (side > 0)) w = Math.max(w, o.edge * o.alpha);
    return w;
  }
  /** Lateral place of the line at `place`, `forward` metres ahead; and the road's slope there. */
  lateral(place, forward) { return this.at(this.lat, forward) + this.offset(place) * Math.sqrt(1 + this.slopeAt(forward) ** 2); }
  slopeAt(forward) { return this.at(this.slope, forward); }
  at(values, forward) {
    const { along, n } = this;
    let i = 1;
    while (i < n - 1 && along[i] < forward) i++;
    const f = clamp((forward - along[i - 1]) / (along[i] - along[i - 1]), 0, 1);
    return values[i - 1] * (1 - f) + values[i] * f;
  }
  /** [[forward, lateral], ...] of the line at `place` beside our car. */
  beside(place) { const out = []; for (let x = 0; x <= 16; x += 2) out.push([x, this.lateral(place, x)]); return out; }
}

// ---------- which lane we are in ----------
/** Is there a valid roadMarks message to draw from now? */
export const marksFresh = (msg, receivedAt, t) => !!msg && msg.valid === true && t - receivedAt < MARKS_FRESH_S
  && Math.abs(finite(msg.speed, 0)) < 90 && Math.abs(finite(msg.yawRate, 0)) < 3;

const STRIP_FADE_S = 0.3, STRIP_TAU_S = 0.1, STRIP_MAX = 9;
/** The lane strip under our car: how many lanes go our way and the one we are in. Nothing unless both are known: a
 * wrong number is worse than none. A change slides over in about 0.3 s. */
export class LaneStrip {
  constructor() { this.show = 0; this.count = 0; this.index = 0; this.now = null; this.old = null; this.mix = 1; }
  /** Returns { show, count, index (both eased, for the cells), now, old: { count, index }, mix: now's share } or null. */
  update(count, index, dt) {
    const known = Number.isInteger(count) && Number.isInteger(index) && index >= 1 && index <= count && count <= STRIP_MAX;
    if (known && (this.now?.count !== count || this.now?.index !== index)) {
      if (this.show <= 0) { this.count = count; this.index = index; this.old = null; this.mix = 1; } else { this.old = this.now; this.mix = 0; }
      this.now = { count, index };
    }
    this.show = approach(this.show, known ? 1 : 0, dt, STRIP_FADE_S);
    if (this.show <= 0 || !this.now) { this.now = null; return null; }
    this.mix = approach(this.mix, 1, dt, STRIP_FADE_S);
    const e = ease(dt, STRIP_TAU_S), to = (v, target) => (Math.abs(target - v) < 0.005 ? target : v + (target - v) * e);
    this.count = to(this.count, this.now.count); this.index = to(this.index, this.now.index);
    return { show: this.show, count: this.count, index: this.index, now: this.now, old: this.mix < 1 ? this.old : null, mix: this.mix };
  }
}

// ---------- the traffic light ----------
export const SIGNAL_MIN_M = 7;           // nearer than this it stays where it is, over our car
export const SIGNAL_DEFAULT_M = 30;
export const SIGNAL_FADE_S = 0.3;
const SIGNAL_FAR_M = 60, SIGNAL_NAVI_M = 150, SIGNAL_TAU_S = 0.5, SIGNAL_RED_HOLD_S = 0.6, SIGNAL_GREEN_SHOW_S = 2, SIGNAL_PASS_M = -2;
const NAVI_SIGNAL_FRESH_S = 2.5;         // as the external HUD (cluster_models.HudTrafficSignal)

/** The navigation's lamp now: { lamp: 'red'|'green'|..., seconds (0 unknown), distance, at: when it was told, made: the same by the comma's own
 * clock, 0 where that is not known } or null. The comma republishes an old value on its heartbeat, so its age is counted from when it got it. */
export function naviSignal(cn, receivedAt, t) {
  const sig = cn?.connected === false ? null : cn?.trafficSignal;
  if (!sig?.visible || sig.present === false) return null;
  const heldNs = Number(cn.publishMonoTimeNanos) - Number(sig.receivedMonoTimeNanos);
  const age = (heldNs > 0 && Number(sig.receivedMonoTimeNanos) > 0 ? heldNs * 1e-9 : 0) + Math.max(0, t - receivedAt);
  if (!(age < NAVI_SIGNAL_FRESH_S)) return null;
  for (const lamp of ['red', 'left', 'green', 'right', 'uturn']) {   // the external HUD's order
    if (!sig[`${lamp}Valid`] || !sig[`${lamp}On`]) continue;
    const raw = finite(sig[`${lamp}RemainSec`]) || (sig.uiCounterValid ? finite(sig.uiCounterRemainSec) : 0);
    return { lamp, seconds: raw >= 1 && raw <= 999 ? Math.max(0, raw - Math.floor(age)) : 0, distance: finite(sig.distanceM), at: t - age, made: Number(sig.receivedMonoTimeNanos) * 1e-9 || 0 };
  }
  return null;
}

/** How much later (s) one thing was told than another; each { at: when it came, made: the same by the comma's own clock, 0 not known }. The
 * comma's clock counts where it is known of both: one of them may have been long on its way. Where the two say the opposite by far the comma
 * has started again. */
const NEVER = Object.freeze({ at: -99, made: 0 }), ANOTHER_RUN_S = 10;
function later(a, b) {
  const came = a.at - b.at, own = a.made - b.made;
  return a.made > 0 && b.made > 0 && !(own * came < 0 && Math.abs(own) > ANOTHER_RUN_S) ? own : came;
}

/** The light ahead. longitudinalPlan.trafficState 1 (red) means the model stops for one; 2 only means the model wants to
 * go on: on an open road it is 2 all the time, and also once whatever told of a red light has fallen silent. It is no green
 * light. Green is drawn for 2 s after a red, and only when it was seen: by the camera (signalObservationColor) or by the
 * navigation, and after the red (whoever told of that). Without that a red one that is over just goes out.
 * A red the navigation told of before the camera began to see green is over. One it tells of after that (a new one, or the same once
 * more) counts for as long as it holds, also while the camera goes on seeing green: the two of them do not take turns. */
export class SignalLight {
  constructor() { this.show = 0; this.lit = [0, 0, 0]; this.x = null; this.color = null; this.redAt = this.greenAt = -99; this.seconds = 0; this.secShow = 0;
    this.redSaid = this.naviSaid = this.greenFrom = this.greenSaid = NEVER; }      // greenFrom: since when the camera has seen green, greenSaid: when last
  /** state: { traffic, observed, planAt: when the plan said so, planMade: the same by the comma's clock, navi, stopX, modelStop } with distances
   * in metres or null; v: m/s. */
  update(state, t, dt, v) {
    const { navi } = state, near = navi && navi.distance <= SIGNAL_NAVI_M ? navi : null, plan = { at: state.planAt ?? t, made: state.planMade || 0 };
    // told once, however late it comes again
    if (navi) { const at = navi.at ?? t, made = navi.made || 0; this.naviSaid = { at: made && made === this.naviSaid.made ? Math.min(this.naviSaid.at, at) : at, made }; }
    // while the camera sees a red light there is no green one, whoever says so
    const seesRed = state.observed === 1, seesGreen = state.observed === 2 && state.traffic !== 1;
    if (state.traffic === 1 || seesRed) { if (later(plan, this.redSaid) > 0) this.redSaid = plan; this.greenFrom = this.greenSaid = NEVER; }
    if (seesGreen && later(plan, this.greenSaid) > 0) { if (later(plan, this.greenSaid) >= NAVI_SIGNAL_FRESH_S) this.greenFrom = plan; this.greenSaid = plan; }
    const toldRed = near?.lamp === 'red' && later(this.naviSaid, this.greenFrom) > 0;
    if (toldRed && later(this.naviSaid, this.redSaid) > 0) this.redSaid = this.naviSaid;
    const go = !seesRed && ((seesGreen && later(plan, this.redSaid) > 0) || (near?.lamp === 'green' && later(this.naviSaid, this.redSaid) > 0));
    let color = null;
    if (state.traffic === 1 || toldRed || (seesRed && this.color === 'red')) { color = 'red'; this.redAt = t; }
    else if (this.color === 'red') color = go ? 'green' : (t - this.redAt < SIGNAL_RED_HOLD_S ? 'red' : null);
    else if (this.color === 'green' && !seesRed && t - this.greenAt < SIGNAL_GREEN_SHOW_S) color = 'green';
    if (color === 'green' && this.color !== 'green') this.greenAt = t;
    const fresh = color && this.show <= 0;
    this.color = color;
    if (this.x !== null) this.x -= v * dt;
    let to = state.stopX ?? (state.traffic === 1 ? state.modelStop : null) ?? (near && near.distance > 0 ? near.distance : null);
    if (color === 'red') to = clamp(to ?? this.x ?? SIGNAL_DEFAULT_M, SIGNAL_MIN_M, SIGNAL_FAR_M);
    else if (to !== null) to = to >= SIGNAL_MIN_M ? Math.min(to, SIGNAL_FAR_M) : null;   // a green one is driven through, not held
    if (fresh) this.x = to ?? SIGNAL_DEFAULT_M;
    else if (color && to !== null && this.x !== null) this.x += (to - this.x) * ease(dt, SIGNAL_TAU_S);
    const passed = this.x !== null && this.x < SIGNAL_PASS_M;
    this.show = approach(this.show, color && !passed ? 1 : 0, dt, SIGNAL_FADE_S);
    if (color) this.lit = this.lit.map((l, i) => approach(l, i === (color === 'red' ? 0 : 2) ? 1 : 0, dt, SIGNAL_FADE_S));
    const seconds = near && near.lamp === color && later(this.naviSaid, color === 'green' ? this.redSaid : this.greenFrom) > 0 ? near.seconds : 0;
    if (seconds > 0) this.seconds = seconds;
    this.secShow = approach(this.secShow, seconds > 0 ? 1 : 0, dt, SIGNAL_FADE_S);
    if (this.show <= 0) { this.lit = [0, 0, 0]; this.secShow = 0; if (!color) this.x = null; return null; }
    return { show: this.show, lit: this.lit, forward: clamp(this.x, SIGNAL_MIN_M, SIGNAL_FAR_M), seconds: this.seconds, secondsShow: this.secShow };
  }
}

// ---------- all of it, once per drawn frame ----------
export class RoadPaint {
  constructor() { this.ego = new EgoTrack(); this.marks = new Map(); this.posts = new Map(); this.lines = new RoadLines(); this.sides = new SideRoads(); this.light = new SignalLight(); this.strip = new LaneStrip(); this.reset(); }
  reset() { this.ego.reset(); this.marks.clear(); this.posts.clear(); this.lines.reset(); this.sides.clear(); this.msg = null; this.heard = null; this.takenAt = 0; this.offset = null; this.t = null; }

  /** in: { marks: decoded roadMarks | null, marksAt, plan: { traffic, observed } | null, navi, modelStop, speed } ;
   * scene: the smoother's view (path, cars, travel). Returns null when there is nothing to add. */
  update(input, scene, t) {
    if (this.t !== null && (t < this.t || t - this.t > 1)) this.reset();
    const dt = this.t === null ? 0 : t - this.t;
    this.t = t;
    if (input.marks && input.marks !== this.heard) { this.heard = input.marks; this.takenAt = this.pictureTime(input.marks, input.marksAt); }
    const fresh = marksFresh(input.marks, input.marksAt, t) && t - this.takenAt < PICTURE_MAX_S;
    const v = fresh ? finite(input.marks.speed) : finite(input.speed);
    this.ego.advance(t, v, fresh ? finite(input.marks.yawRate) : 0);
    if (!fresh) {
      for (const m of this.marks.values()) m.on = false;
      for (const p of this.posts.values()) p.on = false;
      this.lines.lose(); this.sides.lose();
      this.msg = null;
    } else if (input.marks !== this.msg) {
      this.msg = input.marks;
      this.observe(input.marks);
    }
    const lines = this.lines.update(this.ego, dt) ? this.lines : null;
    const marks = this.moveMarks(dt, lines ? (x) => lines.at(lines.lat, x) : (x) => lateralAt(scene.path, Math.max(0, x)) ?? 0), posts = this.movePosts(dt), sides = this.sides.update(this.ego, dt);
    this.sides.join(sides, lines);
    const wall = this.sides.wall(sides, dt);
    scene.travel = this.ego.s;       // the model's own lines, drawn without messages, have their dashes in the same places
    if (lines) {
      // cars stand along the lines that are drawn
      for (const car of scene.cars || []) car.heading += (sceneHeading(lines.slopeAt(car.forward + 2)) - car.heading) * lines.show;
    }
    const signal = this.light.update({ traffic: input.plan?.traffic ?? 0, observed: input.plan?.observed ?? 0, planAt: input.planAt, planMade: input.plan?.made, navi: input.navi ?? null,
      stopX: this.stopAhead(marks, scene), modelStop: input.modelStop ?? null }, t, dt, v);
    if (signal) signal.lateral = lateralAt(scene.path, Math.max(0, signal.forward)) ?? 0;
    const strip = this.strip.update(fresh ? input.marks.laneCount : 0, fresh ? input.marks.laneIndex : 0, dt);
    return marks.length || posts.length || lines || signal || strip || sides.length ? { marks, posts, lines, signal, strip, sides: sides.length ? sides : null, wall, quiet: 1 - sides.reduce((most, o) => Math.max(most, o.alpha * smooth(o.at, -30, -18) * (1 - smooth(o.at, 40, 55))), 0) } : null;
  }

  /** When a message's picture was taken, by our clock. The comma's clock is another one, but the shortest way from it to us
   * is steady: placing messages by their own time also takes the network's and the comma's 100 ms tick's jitter out of the
   * motion. (madeAt: when the comma sent it; without it the picture counts as taken then.) */
  pictureTime(msg, receivedAt) {
    const eof = finite(msg.timestampEof) * 1e-9, made = finite(msg.madeAt) * 1e-9;
    if (!(eof > 0)) return receivedAt;
    const offset = receivedAt - (made || eof);
    this.offset = this.offset === null || Math.abs(offset - this.offset) > OFFSET_RESET_S ? offset : Math.min(offset, this.offset + OFFSET_DRIFT_S);
    return eof + this.offset;
  }

  observe(msg) {
    const pose = this.ego.at(this.takenAt), used = new Set();
    let points = 0;
    for (const m of this.marks.values()) m.on = false;
    for (const m of (msg.marks || []).slice(0, MAX_MARKS)) {
      if (!m || !sound(m.alpha) || !usable(m.xy) || points + m.xy.length / 2 > MAX_POINTS) continue;
      points += m.xy.length / 2;
      let key = `${m.id}|${m.kind}`;
      while (used.has(key)) key += '+';
      used.add(key);
      const pts = toGround(m.xy, pose), [cx, cy] = centre(pts), alpha = clamp(finite(m.alpha, 1), 0, 1), old = this.marks.get(key);
      const track = { kind: m.kind, color: m.color, pts, cx, cy, ox: 0, oy: 0, target: alpha, alpha, vis: 0, under: old?.under ?? 0, on: true, out: new Float64Array(pts.length) };
      if (old) {
        const dx = old.cx + old.ox - cx, dy = old.cy + old.oy - cy, moved = Math.hypot(dx, dy) > SHIFT_MAX_M;
        track.alpha = old.alpha; track.vis = moved ? 0 : old.vis;
        if (!moved) { track.ox = dx; track.oy = dy; }
        track.held = moved ? null : old.held;
      }
      this.marks.set(key, track);
    }
    for (const p of this.posts.values()) p.on = false;
    const c = Math.cos(pose.h), s = Math.sin(pose.h);
    for (const p of (msg.posts || []).slice(0, MAX_POSTS)) {
      if (!p || !(p.x > -20 && p.x < 150 && Math.abs(p.y) < 60 && p.height > 0 && p.height < 100 && sound(p.alpha))) continue;
      const x = pose.x + p.x * c + p.y * s, y = pose.y - p.x * s + p.y * c, old = this.posts.get(p.id);
      const track = { x, y, ox: 0, oy: 0, height: clamp(p.height, 0.2, 2), striped: p.striped === true, target: clamp(finite(p.alpha, 1), 0, 1), alpha: 0, vis: 0, on: true };
      track.alpha = track.target;
      if (old) {
        const dx = old.x + old.ox - x, dy = old.y + old.oy - y;
        track.alpha = old.alpha;
        if (Math.hypot(dx, dy) <= SHIFT_MAX_M) { track.ox = dx; track.oy = dy; track.vis = old.vis; track.height = old.height + (track.height - old.height) * 0.3; }
      }
      this.posts.set(p.id, track);
    }
    this.lines.observe(msg, pose, this.ego);
    holdHatching([...this.marks.values()].filter((m) => m.on && m.kind === 'hatch'), msg, this.lines, pose, (x) => x + pose.s);
    this.sides.observe(msg.sides, pose, msg.roadEnd !== undefined && msg.roadEnd !== 0 && !(msg.center?.length > 3));
  }

  /** The marks from where the car is now: [{ kind, color, alpha, pts: [x, y, ...], x0, x1, y0, y1 }]. middle(x): our lane's, there. */
  moveMarks(dt, middle) {
    const out = [], { x, y, h } = this.ego, c = Math.cos(h), s = Math.sin(h), keep = 1 - ease(dt, SHIFT_TAU_S), e = ease(dt, FADE_IN_S);
    for (const [key, m] of this.marks) {
      m.ox *= keep; m.oy *= keep;
      m.alpha += (m.target - m.alpha) * e;
      m.vis = approach(m.vis, m.on ? 1 : 0, dt, m.on ? FADE_IN_S : FADE_OUT_S);
      if (!m.on && m.vis <= 0) { this.marks.delete(key); continue; }
      let x0 = Infinity, x1 = -Infinity, y0 = Infinity, y1 = -Infinity;
      const beside = hatchingAt(m.held, dt, m.out, this.ego);
      for (let i = 0; i < m.pts.length; i += 2) {
        const dx = m.pts[i] + m.ox - x, dy = m.pts[i + 1] + m.oy - y;
        if (!beside) { m.out[i] = dx * c - dy * s; m.out[i + 1] = dx * s + dy * c; }
        const px = m.out[i], py = m.out[i + 1];
        if (px < x0) x0 = px; if (px > x1) x1 = px; if (py < y0) y0 = py; if (py > y1) y1 = py;
      }
      if (m.kind === 'arrow') {
        const near = x0 < FRONT_M + ARROW_AHEAD_M + (m.under > 0 ? 1 : 0) && Math.abs((y0 + y1) / 2 - middle((x0 + x1) / 2)) < ARROW_BESIDE_M;
        m.under = approach(m.under, near ? 1 : 0, dt, ARROW_FADE_S);
      }
      const alpha = m.alpha * m.vis * (1 - m.under) * (m.kind === 'hatch' ? HATCH : 1);
      if (alpha < 0.01 || x1 < ROAD_NEAR_M || x0 > SCENE_FAR_M) continue;
      out.push({ kind: m.kind, color: m.color, alpha, pts: m.out, x0, x1, y0, y1 });
    }
    return out;
  }

  /** The posts from where the car is now, far ones first: [{ x, y (their foot), height, striped, alpha }]. */
  movePosts(dt) {
    const out = [], { x, y, h } = this.ego, c = Math.cos(h), s = Math.sin(h), keep = 1 - ease(dt, SHIFT_TAU_S), e = ease(dt, FADE_IN_S);
    for (const [id, p] of this.posts) {
      p.ox *= keep; p.oy *= keep;
      p.alpha += (p.target - p.alpha) * e;
      p.vis = approach(p.vis, p.on ? 1 : 0, dt, p.on ? FADE_IN_S : FADE_OUT_S);
      if (!p.on && p.vis <= 0) { this.posts.delete(id); continue; }
      const dx = p.x + p.ox - x, dy = p.y + p.oy - y, px = dx * c - dy * s, alpha = p.alpha * p.vis;
      if (alpha >= 0.01 && px > ROAD_NEAR_M && px < SCENE_FAR_M) out.push({ x: px, y: dx * s + dy * c, height: p.height, striped: p.striped, alpha });
    }
    return out.sort((a, b) => b.x - a.x);
  }

  /** Metres to the stop line across our path (without one, to the near edge of a crosswalk across it). */
  stopAhead(marks, scene) {
    let line = null, walk = null;
    for (const m of marks) {
      if (m.kind !== 'stopLine' && m.kind !== 'crosswalk') continue;
      const x = (m.x0 + m.x1) / 2, lat = lateralAt(scene.path, Math.max(0, x)) ?? 0;
      if (x < 0.5 || lat < m.y0 - 1.2 || lat > m.y1 + 1.2) continue;
      if (m.kind === 'stopLine') line = Math.min(line ?? Infinity, x); else walk = Math.min(walk ?? Infinity, m.x0);
    }
    return line ?? walk;
  }
}
