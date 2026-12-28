// FFSD mode's road: the middle of our lane as a row of places on the ground, 2.5 m apart, with everything that runs along it (the lines, their
// dashes, where the road ends, where another one opens). A place stays where it is while we drive over it. Each message (roadMarks, or the
// model's own lines while there is none) moves it a little across the road, the less the further ahead it is, and what is drawn glides there.
// Pretty mode's RoadLines gives the rest: the same numbers for the same drawing.
import { PARTS, Rim, RoadLines, comes, leaves } from './pretty_marks.js';
import { SCENE_FAR_M, aheadOnly, approach, lateralAt, sceneDepth, smooth, steadyPath } from './pretty_model.js';
import { Gaps, runsWithout } from './pretty_sides.js';
import { Follow, settle } from './ffsd_clock.js';
import { dashAlpha, dashSoft, dashWide, edgeSoft } from './ffsd_blur.js';
import { BENDS_AT_M, lateral } from './lane_change.js';
import { grounded, laneEnds } from './lane_ends.js';
import { soundMiddle } from './state.js';

const STEP_M = 2.5, MOST = 100, BACK_MOST = 40, BACK_M = 56, ON_M = SCENE_FAR_M + 6, NEAR_X = 25;
const FADE_S = 0.3, SHOW_S = 0.4, GONE_S = 3, LANE_MAX = 12;
const ODD_SHARE = 0.36, ODD_FOR = 5;             // so far off (of a lane) it is another road, once that many messages say so
const EDGE_JUMP_M = 0.9, EDGE_FOR = 3;           // an end of the road that is somewhere else goes and comes again there
const WAVER_S = 0.3, CALM_S = 0.8, SWING = [1, 2.4], SURE_M = 25, TAIL_M = 12, ASKEW = [0.45, 0.68];      // m/s across the road; the cosine of how far it has turned from us
const ALONE = 1e4;                                // metres to the next dash, where each is drawn by itself
const GLIDE = 4, WIDTH_RATE = 3, JOIN = 0.16;
const BESIDE_M = 8, NEW_AT = 0.3, ASKS_S = 1;                 // while we may change lanes: a line that was not seen before is one of ours that near to its place (lanes), and what it looks like is asked for until so long after the first answer
const LOOK_M = 60;                                // so far on we are past what a message saw of a line
export const PASSED_M = [-2, 4];                  // metres to the end of our road: over them our own way goes on beyond it
const MESSAGE_S = 0.1, OPENS_MPS = 30, CLOSED_M = 6, ENDLESS_M = 1000, CORNER_M = 1.5, OVER = 10;
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const finite = (v, fallback = 0) => (Number.isFinite(Number(v)) ? Number(v) : fallback);
/** How far off a message's road is x metres ahead (m), and how much a place may have moved by the next one (m²): a place takes over the more of
 * a message the less sure it is of itself, so that far ones, which swing, wait until we are nearer. */
const off_ = (x) => 0.08 + 0.6 * (Math.max(0, x) / 60) ** 2, Q = [0.0003, 0.005], drift = (x) => Q[0] + Q[1] * (Math.max(0, x) / 60) ** 4;

/** How much is left x metres ahead where the stretches of `list` are not: each begins and ends over `soft` metres. */
const left = (list, x, soft) => { let w = 1; for (const o of list) w *= 1 - o.w * smooth(x, o.a - soft / 2, o.a + soft / 2) * (1 - smooth(x, o.b - soft / 2, o.b + soft / 2)); return w; };

/** The middle a message tells: x ahead, y to the right at its points, with a smooth curve through them. */
class Middle {
  constructor(xy) {
    const n = this.n = xy.length >> 1; this.x = new Float64Array(n); this.y = new Float64Array(n); this.m = new Float64Array(n);
    for (let i = 0; i < n; i++) { this.x[i] = xy[2 * i]; this.y[i] = xy[2 * i + 1]; }
    for (let i = 0; i < n; i++) { const a = Math.max(0, i - 1), b = Math.min(n - 1, i + 1); this.m[i] = (this.y[b] - this.y[a]) / (this.x[b] - this.x[a]); }
    this.bends = [this.bend(0, Math.min(n - 1, 5)), this.bend(Math.max(0, n - 6), n - 1)];
    for (const [i, k] of [[0, 1], [n - 1, n - 2]]) this.m[i] += this.bends[i ? 1 : 0] * (this.x[i] - this.x[k]) / 2;      // (a slope between two points is that half way)
    this.from = this.x[0]; this.to = this.x[n - 1]; this.lateral = 0; this.slope = 0; this.i = 0; this.f = 0;
  }
  /** How it bends between two of its points (1/m). */
  bend(a, b) { return b - a < 3 ? 0 : clamp((this.m[b] - this.m[a]) / (this.x[b] - this.x[a]), -0.02, 0.02); }
  /** Into lateral and slope: where it is at x, beyond its ends as it bends there; i, f: between which points. */
  at(x) {
    const { n } = this;
    let i = 0;
    while (i < n - 2 && this.x[i + 1] < x) i++;
    const h = this.x[i + 1] - this.x[i], u = (x - this.x[i]) / h, v = 1 - u;
    this.i = i; this.f = clamp(u, 0, 1);
    if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1, on = clamp(x - this.x[k], -40, 40), bend = this.bends[u <= 0 ? 0 : 1]; this.slope = this.m[k] + bend * on; this.lateral = this.y[k] + (this.m[k] + bend * on / 2) * on + this.slope * (x - this.x[k] - on); return this; }
    this.lateral = this.y[i] * v * v * (1 + 2 * u) + this.y[i + 1] * u * u * (3 - 2 * u) + h * u * v * (this.m[i] * v - this.m[i + 1] * u);
    this.slope = this.m[i] * v + this.m[i + 1] * u;
    return this;
  }
}

/** How the model's path runs is told unevenly from point to point: evened out over so many metres of it. */
const EVEN_M = 1.5, FIRST = 7, ROOM = 8, PLACE_MOST = 1000;
/** The curve along `points` ([ahead, to the right], ...) as places `step` metres apart on it from near to end: { m, x, y, s, c } (s, c: sin
 * and cos of the way it runs). It is a cubic spline through them whose direction is evened out, so that its edges have no corners. There
 * are none of points that are no numbers or do not lie ever further ahead. */
export function rounded(points, near, end, step = 0.5) {
  if (points.length < 2 || !(end - near < PLACE_MOST) || !points.every(([x, y], i) => Number.isFinite(x + y) && (!i || x > points[i - 1][0]))) return { m: 0, x: [], y: [], s: [], c: [] };
  const n = points.length, X = (i) => points[i][0], Y = (i) => points[i][1], bend = new Float64Array(n), up = new Float64Array(n);
  for (let i = 1; i < n - 1; i++) {      // (it runs straight at both its ends)
    const a = X(i) - X(i - 1), b = X(i + 1) - X(i), d = 2 * (a + b) - a * up[i - 1];
    up[i] = b / d; bend[i] = (6 * ((Y(i + 1) - Y(i)) / b - (Y(i) - Y(i - 1)) / a) - a * bend[i - 1]) / d;
  }
  for (let i = n - 2; i > 0; i--) bend[i] -= up[i] * bend[i + 1];
  let i = 0, lateral = 0, slope = 0;
  const at = (x) => {
    while (i < n - 2 && X(i + 1) < x) i++;
    while (i > 0 && X(i) > x) i--;
    const h = X(i + 1) - X(i), u = clamp((x - X(i)) / h, 0, 1), v = 1 - u;
    slope = (Y(i + 1) - Y(i)) / h + h / 6 * ((3 * u * u - 1) * bend[i + 1] - (3 * v * v - 1) * bend[i]);
    lateral = Y(i) * v + Y(i + 1) * u + h * h / 6 * ((v * v * v - v) * bend[i] + (u * u * u - u) * bend[i + 1]) + slope * (x - X(i) - u * h);
  };
  // which way it runs, also a little beyond end; before near it bends as it does after it
  const wide = Math.ceil(2.5 * EVEN_M / step), share = Array.from({ length: wide + 1 }, (_, k) => Math.exp(-((k * step / EVEN_M) ** 2) / 2)), way = [];
  at(near);
  const from = lateral, most = 2 * wide + 1 + ROOM * Math.max(0, end - near) / step;       // (however steep it is: only so far along it)
  for (let x = near, more = -1; more < 2 * wide && way.length < most; more += x > end || more >= 0 ? 1 : 0) { at(x); way.push(Math.atan(slope)); x += step / Math.sqrt(1 + slope * slope); }
  let first = 0;       // the way it sets out: of a straight run through the first few of them
  for (let k = 0; k < FIRST; k++) first += way[Math.min(way.length - 1, k)] * (4 * FIRST - 2 - 6 * k) / (FIRST * (FIRST + 1));
  const even = (k) => {
    let sum = way[Math.min(way.length - 1, k)], all = 1;
    for (let j = 1; j <= wide; j++) { sum += share[j] * ((k >= j ? way[k - j] : 2 * first - way[j - k]) + way[Math.min(way.length - 1, k + j)]); all += 2 * share[j]; }
    return sum / all;
  };
  const out = { m: 0, x: [], y: [], s: [], c: [] };
  for (let k = 0, x = near, y = from, turn = even(0), last = false; k < way.length; k++) {
    out.x.push(x); out.y.push(y); out.s.push(Math.sin(turn)); out.c.push(Math.cos(turn));
    if (last) break;
    const next = even(k + 1), mid = (turn + next) / 2, go = Math.min(step, (end - x) / Math.cos(mid));
    last = go < step || !(go > 0); x += go * Math.cos(mid); y += go * Math.sin(mid); turn += (next - turn) * go / step;
  }
  out.m = out.x.length;
  return out;
}

/** A roadMarks message's road, or null when there is none in it. */
export function toldRoad(msg) {
  const xy = msg?.center || [], wide = finite(msg?.laneWidth);
  if (xy.length < 4 || !(wide > 1.5 && wide < 6) || !soundMiddle(xy)) return null;
  return { middle: new Middle(xy), wide, lines: msg.lines || [], left: [msg.leftEdge, msg.leftEdgeAlpha], right: [msg.rightEdge, msg.rightEdgeAlpha],
    open: msg.open, leftOpen: msg.leftOpen, rightOpen: msg.rightOpen, end: Number.isFinite(msg.roadEnd) && msg.roadEnd < SCENE_FAR_M ? msg.roadEnd : 0, told: true };
}

const FIT_AT = Array.from({ length: 11 }, (_, i) => i / 10);
/** [a, b, c] of the curve a + b u + c u² nearest to the values at AT (u: 0..1 over the first 40 m). */
export function curveThrough(values) {
  const s = [0, 0, 0, 0, 0], r = [0, 0, 0];
  FIT_AT.forEach((u, i) => { for (let k = 0, p = 1; k < 5; k++, p *= u) { s[k] += p; if (k < 3) r[k] += p * values[i]; } });
  const m = [[s[0], s[1], s[2], r[0]], [s[1], s[2], s[3], r[1]], [s[2], s[3], s[4], r[2]]];
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) {
    if (i === j) continue;
    const f = m[j][i] / m[i][i];
    for (let k = i; k < 4; k++) m[j][k] -= f * m[i][k];
  }
  return m.map((row, i) => row[3] / row[i]);
}


const LINE_ON = 0.5, LINE_OFF = 0.3, EDGE_ON = 1.1, EDGE_OFF = 1.5, AT = Array.from({ length: 21 }, (_, i) => i * 5), FIT_M = 40, PATH_STEEP = 1.7;
/** The road as the model sees it, while nobody tells it better. It says how sure it is of every line; one counts until it is much less so. */
export class ModelRoad {
  constructor() { this.lines = [false, false, false, false]; this.edges = [false, false]; }
  /** md: LiveState.md; types: the stock camera's kinds of line (state.js laneTypes); width: our lane's before. Returns a road as toldRoad does, or null. */
  read(md, types, width) {
    const pts = (xy) => { const out = []; for (let i = 0; i < (xy?.[0]?.length || 0); i++) if (Number.isFinite(xy[0][i]) && Number.isFinite(xy[1][i]) && xy[0][i] <= 120) out.push([xy[0][i], xy[1][i]]); return out; };
    const all = md.ll.map(pts), at = (p, x) => lateralAt(p, x);
    for (let i = 0; i < 4; i++) this.lines[i] = all[i].length > 3 && (md.lp[i] ?? 0) >= (this.lines[i] ? LINE_OFF : LINE_ON);
    const [, l, r] = all, [, left, right] = this.lines, path = steadyPath(pts(md.path)), gaps = l.length > 3 && r.length > 3 ? [5, 10, 15, 20, 25].map((x) => at(r, x) - at(l, x)).sort((a, b) => a - b) : null;
    const own = gaps ? gaps[2] : 0, whole = own > 2.4 && own < 4.8, wide = left && right && whole ? own : width, sure = left || right;
    // where no line is seen the road is where we mean to go; one that comes back towards us ends near, but it led further ahead
    const reach = path.length > 3 ? Math.max(path[path.length - 1][0], aheadOnly(path, PATH_STEEP).at(-1)[0]) : 0;
    let to = AT, middle = null;
    if (left && right && whole) middle = (x) => (at(l, x) + at(r, x)) / 2;
    else if (sure) middle = left && !(right && Math.abs(at(r, 10) - width / 2) < Math.abs(at(l, 10) + width / 2)) ? (x) => at(l, x) + wide / 2 : (x) => at(r, x) - wide / 2;
    else if (reach > 15) { middle = (x) => at(path, x); to = AT.filter((x) => x <= reach); }
    else return null;
    const xy = to.flatMap((x) => [x, middle(x)]);
    if (!soundMiddle(xy)) return null;
    const road = { middle: new Middle(xy), wide, lines: [], left: null, right: null, open: [], leftOpen: [], rightOpen: [], end: 0, told: false, sure };
    for (let i = 0; i < 4; i++) {
      if (!this.lines[i] || Math.abs(at(all[i], 10) - middle(10) - (i - 1.5) * wide) > 1) continue;
      road.lines.push({ place: i - 1, style: types?.[i] === 1 || types?.[i] === 6 ? 'solid' : 'dashed', known: types?.[i] > 0, color: 'white', alpha: 1, edge: false });
    }
    [-1, 1].forEach((side, i) => {
      const line = pts(md.re?.[i]), far = line.length > 3 ? Array.from({ length: 11 }, (_, k) => side * (at(line, k * 4) - middle(k * 4))) : null, std = md.rs?.[i];
      this.edges[i] = !!far && far.every((v) => v > 1 && v < 30) && std >= 0 && std <= (this.edges[i] ? EDGE_OFF : EDGE_ON);
      if (!this.edges[i]) return;
      const [a, b, c] = curveThrough(far), dist = to.map((x) => { const u = Math.min(1, x / FIT_M); return Math.max(0.5, a + b * u + c * u * u); });
      road[i ? 'right' : 'left'] = [dist, dist.map(() => 1)];
    });
    return road;
  }
}

/** Stretches along the road that glide to where a message has them. */
class SoftGaps extends Gaps {
  step(dt, behind) {
    for (const o of this.list) {
      o.left ||= new Float64Array(2); o.going ||= new Float64Array(2);
      o.left[0] = o.a - o.from; o.left[1] = o.b - o.to;
      settle(o.left, o.going, 0, GLIDE, dt, 2); settle(o.left, o.going, 1, GLIDE, dt, 2);
      o.a = o.from + o.left[0]; o.b = o.to + o.left[1]; o.w = approach(o.w, o.on ? 1 : 0, dt, FADE_S);
    }
    if (this.list.some((o) => (!o.on && o.w <= 0) || o.b < behind)) this.list = this.list.filter((o) => (o.on || o.w > 0) && o.b >= behind);
  }
}

/** Those the messages open and close by themselves, from nothing in their middle to where the kerbs turn off and back: they lie on the ground,
 * and each end only goes evenly from what one message says to what the next one does. One without an end comes from far away. */
class ToldGaps extends Gaps {
  tell(pairs, s, known) {
    const had = new Set(this.list);
    super.tell(pairs, s, known);
    for (const o of this.list) {
      const endless = o.to - s > ENDLESS_M / 2;
      if (o.on && !had.has(o) && known && !endless) { o.a = o.b = (o.from + o.to) / 2; o.w = 1; }
      if (o.on) { o.into = null; for (const k of this.list) if (!k.on && k.from > o.from - 1 && k.to < o.to + 1) k.into = o; }      // two have become one: this one stays until that one has come over it
      if (!o.on && !o.into && o.b - o.a < CLOSED_M) o.from = o.to = (o.a + o.b) / 2;
      o.go = [o.from - o.a, o.to - o.b].map((way) => Math.min(OPENS_MPS, Math.abs(way) / MESSAGE_S));
    }
  }
  step(dt, behind) {
    for (const o of this.list) {
      const [a, b] = o.go, { into } = o;
      if (into && into.on && into.w >= o.w) { if (into.a < o.a + 0.05 && into.b > o.b - 0.05) o.w = 0; continue; }
      o.a += clamp(o.from - o.a, -a * dt, a * dt); o.b += clamp(o.to - o.b, -b * dt, b * dt); o.w = approach(o.w, o.on ? 1 : 0, dt, FADE_S);
    }
    if (this.list.some((o) => (!o.on && (o.w <= 0 || o.b - o.a < 0.05)) || o.b < behind)) this.list = this.list.filter((o) => (o.on || (o.w > 0 && o.b - o.a >= 0.05)) && o.b >= behind);
  }
}

/** Where the road ends on one side, for each place along it: far: metres from the middle (the message's), left, going: what is left of the way there. */
class SteadyRim extends Rim {
  constructor(side) {
    super(side); this.gapsNow = [];
    for (const name of ['to', 'tilt', 'part', 'far', 'left', 'going', 'sure', 'here', 'astray', 'away']) this[name] = new Float64Array(MOST);
    this.gaps = new ToldGaps();
  }
  /** Place i: `far` metres and `sure` as this message has it. */
  hear(i, far, sure, gain, fresh) {
    if (fresh) { this.far[i] = far; this.left[i] = this.going[i] = 0; this.sure[i] = sure; this.here[i] = 0; this.astray[i] = this.away[i] = 0; return; }
    this.sure[i] = sure;
    if (!(sure > 0.01)) return;
    if (this.here[i] < 0.02 && this.sure[i] > 0) { this.far[i] = far; this.left[i] = this.going[i] = 0; this.astray[i] = this.away[i] = 0; return; }     // nothing of it is seen: it may begin anywhere
    const off = far - this.far[i];
    this.astray[i] = Math.abs(off) > EDGE_JUMP_M ? this.astray[i] + 1 : 0;
    if (this.astray[i] >= EDGE_FOR) this.away[i] = 1;
    if (!this.astray[i]) { this.far[i] += off * gain; this.left[i] -= off * gain; }
  }
  move(from, to) { for (const name of ['far', 'left', 'going', 'sure', 'here', 'astray', 'away']) this[name][to] = this[name][from]; }
  /** Place i on the way to place k of what is drawn. */
  glide(i, dt) {
    settle(this.left, this.going, i, GLIDE, dt);
    this.here[i] = approach(this.here[i], this.away[i] ? 0 : this.sure[i], dt, FADE_S);
  }
  /** Where it is not the same end of the road from one place to the next each goes on by itself, less and less, up to the other. */
  lay(j, i, h, u) {
    super.lay(j, i, h, u);
    const { to, part } = this, apart = u > 0 && u < 1 ? smooth(Math.abs(to[i + 1] - to[i]), 0.5, 1.3) : 0;
    if (apart <= 0) return;
    const a = part[i] * (1 - u), b = part[i + 1] * u;
    this.dist[j] += ((a >= b ? to[i] : to[i + 1]) - this.dist[j]) * apart; this.seen[j] += (Math.abs(a - b) - this.seen[j]) * apart;
  }
  cutAt(dt, behind, seen, near, along, ends) {
    this.gaps.step(dt, behind);
    const { mouth, runs } = this, list = this.gapsNow = this.gaps.list.map((o) => seen(o, this.side));
    this.cuts = runsWithout(runs, [...list, ...ends], 0, near); this.whole = !list.length && !ends.length;
    mouth.fill(0);
    for (const o of list) for (let j = 0; j < mouth.length; j++) if (along[j] > o.a - 0.5 && along[j] < o.b + 0.5) mouth[j] = Math.max(mouth[j], o.w);
  }
}

let made = 0;
export class SteadyLines extends RoadLines {
  constructor() {
    super();
    this.uid = ++made; this.rims = [new SteadyRim(-1), new SteadyRim(1)]; for (const rim of this.rims) rim.room(this.n);
    for (const name of ['kx', 'ky', 'km']) this[name] = new Float64Array(MOST);
    // the places: bx, by on the ground (the messages'), nx, ny across the road to the right, left, going: what is left of the way there
    for (const name of ['bx', 'by', 'nx', 'ny', 'left_', 'going', 'doubt', 'waver', 'ax', 'ay', 'ad', 'gx', 'gy']) this[name] = new Float64Array(MOST);
    this.total = 0; this.first = 0; this.lanes = 0; this.openings = new ToldGaps(); this.finish = new SoftGaps(); this.wideNow = new Follow(3.4); this.odd = 0; this.silent = 0;
    this.sigma = new Float64Array(this.n); this.trust = new Float64Array(this.n).fill(1); this.square = 1; this.numbers = []; this.gaps = { ends: [], open: [] };
  }
  reset() { super.reset(); this.total = 0; this.odd = 0; this.sure = false; this.toldS = null; }
  reach(near) { super.reach(near); this.sigma = new Float64Array(this.n); this.trust = new Float64Array(this.n).fill(1); }
  /** Metres along the road of place i. */
  mark(i) { return (this.first + i) * STEP_M; }

  /** A message's road seen from `pose` (EgoClock.at). Returns false when it is another road than this one. */
  hear(road, pose) {
    const { middle } = road, c = Math.cos(pose.h), s = Math.sin(pose.h);
    this.silent = 0; this.sure = road.told || !!road.sure;
    if (!this.total) { this.lay(road, pose, c, s); this.take(road, false, pose.s); return true; }
    const { bx, by, nx, ny, ax, ad, width } = this, near = [];
    for (let i = 0; i < this.total; i++) {
      const dx = bx[i] - pose.x, dy = by[i] - pose.y, x = dx * c - dy * s, y = dx * s + dy * c, sin = nx[i] * c - ny[i] * s, cos = nx[i] * s + ny[i] * c;
      ax[i] = x; ad[i] = NaN;
      if (x < middle.from - 1 || cos < 0.2) continue;
      middle.at(x);
      const across = cos - middle.slope * sin;
      if (across < 0.8 * Math.sqrt(1 + middle.slope * middle.slope)) continue;
      ad[i] = (middle.lateral - y) / across;
      if (x > -2 && x < NEAR_X) near.push(ad[i]);
    }
    near.sort((a, b) => a - b);
    const all = near.length >= 5, off = all ? near[near.length >> 1] : 0, lanes = all ? Math.round(off / width) : 0;
    if (!all || Math.abs(off - lanes * width) > ODD_SHARE * width || near[near.length - 1] - near[0] > 2.2) { this.odd++; return this.odd < ODD_FOR; }
    this.odd = 0;
    if (lanes) { this.over(lanes); for (let i = 0; i < this.total; i++) ad[i] -= lanes * width; }
    for (let i = 0; i < this.total; i++) {
      if (!Number.isFinite(ad[i])) continue;
      const x = ax[i], wide = off_(x), p = this.doubt[i] + drift(x), g = p / (p + wide * wide), way = g * clamp(ad[i], -3 * wide - 0.1, 3 * wide + 0.1);
      this.doubt[i] = (1 - g) * p;
      bx[i] += nx[i] * way; by[i] += ny[i] * way; this.left_[i] -= way;
      this.ends(road, i, x, ad[i] - way, g, false);
    }
    // where one far ahead has come next to the one before it (they went to the side on a road that turned) nothing beyond it can be drawn: laid anew from there
    for (let i = 1; i < this.total; i++) if (ax[i] > NEAR_X && (bx[i] - bx[i - 1]) * ny[i - 1] - (by[i] - by[i - 1]) * nx[i - 1] < 0.4 * STEP_M) { this.total = i; break; }
    this.extend(road, pose, c, s);
    this.take(road, true, pose.s);
    return true;
  }
  /** We are in another lane now, so many to the right: the places go over to its middle, and every line keeps its own. */
  over(lanes) {
    const { bx, by, nx, ny, rims } = this, way = lanes * this.width;
    for (let i = 0; i < this.total; i++) { bx[i] += nx[i] * way; by[i] += ny[i] * way; for (const rim of rims) rim.far[i] -= rim.side * way; }
    for (const o of this.tracks) o.place -= lanes;
    this.left -= lanes; this.right -= lanes; this.lanes += lanes;
  }
  /** Where the middle of our lane is x metres ahead of where ax, ay were counted: by what was told, not by what is drawn on its way there. */
  toldAt(x) {
    const { ax, ay } = this;
    let best = NaN;
    for (let i = 1; i < this.total; i++) if (ax[i - 1] <= x && ax[i] > x) { const y = ay[i - 1] + (ay[i] - ay[i - 1]) * (x - ax[i - 1]) / (ax[i] - ax[i - 1]); if (!(Math.abs(y) >= Math.abs(best))) best = y; }
    return best;
  }
  /** How far to the right place i is, seen from `pose` (c, s: of its heading). */
  sideAt(i, pose, c, s) { return (this.bx[i] - pose.x) * s + (this.by[i] - pose.y) * c; }
  /** The model's picture (md, seen from `pose`) while we may be changing lanes: the road stays where it lies (lane_change.js). road: as the
   * model sees it, only for how it goes on far ahead. Returns false when we are not. */
  keep(change, md, pose, told, road) {
    if (!this.total || !this.sure || !this.tracks.some((o) => o.on && o.target > 0)) { change.reset(); return false; }      // (nothing lies there but where we meant to go, or it is on its way out)
    const { bx, by, nx, ny, ax, ay, left_, total } = this, c = Math.cos(pose.h), s = Math.sin(pose.h);
    for (let i = 0; i < total; i++) { const dx = bx[i] - pose.x, dy = by[i] - pose.y; ax[i] = dx * c - dy * s; ay[i] = dx * s + dy * c; }
    const now = change.hear(md, pose.t, { ...told, width: this.width, wide: this.wide }, (x) => this.toldAt(x));
    if (!now) return false;
    if (now.lanes) this.over(now.lanes);
    this.wide += now.wider;
    // it bends as the model has it, and which way it runs beside us is known better from what it did
    const { ll } = md, theirs = (x) => (lateral(ll[1], x) + lateral(ll[2], x)) / 2, [a, b] = BENDS_AT_M, la = this.toldAt(a), sa = theirs(a), turn = ((this.toldAt(b) - la) - (theirs(b) - sa)) / (b - a), ease = 1 - Math.exp(-3 * now.dt);
    for (let i = 0; i < total; i++) {
      const more = ax[i] > b ? (la + (ax[i] - a) * turn + theirs(ax[i]) - sa - ay[i]) * (nx[i] * s + ny[i] * c) * ease * clamp((ax[i] - b) / 10, 0, 1) : 0, way = now.by + (Number.isFinite(more) ? more : 0);
      bx[i] += nx[i] * way; by[i] += ny[i] * way; left_[i] -= way; this.doubt[i] += drift(ax[i]);
    }
    for (let i = 1; i < total - 1; i++) if (ax[i] > b) { const dx = bx[i + 1] - bx[i - 1], dy = by[i + 1] - by[i - 1], l = Math.hypot(dx, dy); if (l > 0.1) { nx[i] = -dy / l; ny[i] = dx / l; } }
    this.extend(road, pose, c, s, true);
    this.odd = 0; this.on = true; this.silent = 0;
    // in the lane that we are in: a line that nobody saw until now, where it belongs, and once we went over into it both of them, seen or not
    const own = this.toldAt(BESIDE_M);
    for (const place of [0, 1]) {
      const l = road?.sure ? road.lines.find((k) => k.place === place) : null, seen = l && Math.abs(lateral(ll[place + 1], BESIDE_M) - own - (place - 0.5) * this.wide) < NEW_AT * this.wide;
      if (!seen && !change.crossed) continue;
      let o = this.tracks.find((k) => k.place === place);
      if (!o) { o = { place, alpha: 0, past: null, beyond: false, target: 1, edge: 0, ends: false, on: true, looks: [], told: false }; this.look(o, seen ? l.style : 'dashed', 'white'); o.asks = Infinity; this.tracks.push(o); }
      else {
        // it was gone: what it looks like now, once somebody says so, who may need a moment to be sure (but not where a message told it)
        const past = !o.told || Math.abs(pose.s - this.toldS) > LOOK_M;
        if (past && (o.told || !(o.on && o.target > 0))) { o.asks = Infinity; o.told = false; }
        if (pose.t <= o.asks && seen && l.known) { this.look(o, l.style, o.looks.at(-1)?.color || 'white'); o.asks = Math.min(o.asks, pose.t + ASKS_S); }
      }
      o.on = true; if (!(o.target > 0)) o.target = 1;
    }
    this.tracks.sort((a, b) => a.place - b.place);
    // and so the kerbs; where the road ends and opens only a message told, and that is over
    for (const rim of this.rims) if (!rim.on && Array.isArray(road?.[rim.side < 0 ? 'left' : 'right']?.[0])) {
      for (let i = 0; i < this.total; i++) { road.middle.at(ax[i]); this.ends(road, i, ax[i], (road.middle.lateral - this.sideAt(i, pose, c, s)) / Math.sqrt(1 + road.middle.slope * road.middle.slope), 1, true, rim); }
      rim.on = true;
    }
    const zero = this.along_(0);
    for (const gaps of [this.openings, this.finish, this.rims[0].gaps, this.rims[1].gaps]) gaps.tell([], zero, true);
    return true;
  }
  /** Where the road ends beside place i, x metres ahead: the message measures from its own middle, `off` metres to the right of the place. */
  ends(road, i, x, off, gain, fresh, only = null) {
    if (i === undefined) return 0;      // (RoadLines.ends asks for a side only)
    const { middle } = road;
    middle.at(x);
    for (const rim of this.rims) {
      if (only && rim !== only) continue;
      const told = road[rim.side < 0 ? 'left' : 'right'], [dist, part] = told || [];
      if (!Array.isArray(dist) || dist.length !== middle.n || part?.length !== middle.n) { if (fresh) rim.hear(i, 5, 0, 1, true); else rim.sure[i] = 0; continue; }
      const { i: k, f } = middle, a = part[k], b = part[k + 1], known = (v) => v > 0.01, d = known(a) && known(b) ? dist[k] * (1 - f) + dist[k + 1] * f : known(a) ? dist[k] : known(b) ? dist[k + 1] : dist[k];
      rim.hear(i, clamp(d, 0, 60) + rim.side * off, clamp(a * (1 - f) + b * f, 0, 1), gain, fresh);
    }
    return 0;
  }
  /** The first message: places all along its middle, and straight on behind us. */
  lay(road, pose, c, s) {
    const { middle } = road;
    this.reset(); this.first = 0; this.piece = null;
    let x = middle.from;
    for (let k = 0; x > -BACK_M && k < BACK_MOST; k++) { middle.at(x); x -= STEP_M / Math.sqrt(1 + middle.slope * middle.slope); }
    middle.at(x);
    this.put(0, x, middle.lateral, middle.slope, pose, c, s); this.ends(road, 0, x, 0, 1, true); this.total = 1;
    this.extend(road, pose, c, s);
    this.width = this.wide = this.wideNow.jump(road.wide); this.anew = true;
  }
  put(i, x, y, slope, pose, c, s) {
    const l = Math.sqrt(1 + slope * slope), sin = slope / l, cos = 1 / l;
    this.bx[i] = pose.x + x * c + y * s; this.by[i] = pose.y - x * s + y * c;
    this.nx[i] = -sin * c + cos * s; this.ny[i] = sin * s + cos * c;
    this.left_[i] = this.going[i] = this.waver[i] = 0; this.doubt[i] = off_(x) ** 2; this.ax[i] = x;
  }
  /** Places we left far behind go, new ones come at the far end: from the last one on along the message's middle. beside: only the way it runs
   * there counts, not where it is (null: straight on). */
  extend(road, pose, c, s, beside = false) {
    const { rims, nx, ny } = this, last = this.total - 1, middle = road?.middle || { at() {}, lateral: 0, slope: (ny[last] * s - nx[last] * c) / Math.max(0.3, nx[last] * s + ny[last] * c) };
    let gone = 0;
    while (gone < this.total - 2 && this.ax[gone] < -BACK_M) gone++;
    if (gone) {
      for (let i = gone; i < this.total; i++) { for (const name of ['bx', 'by', 'nx', 'ny', 'left_', 'going', 'doubt', 'waver', 'ax']) this[name][i - gone] = this[name][i]; for (const rim of rims) rim.move(i, i - gone); }
      this.total -= gone; this.first += gone;
    }
    while (this.total < MOST && this.ax[this.total - 1] < ON_M) {
      const i = this.total, k = i - 1, dx = this.bx[k] - pose.x, dy = this.by[k] - pose.y, x0 = dx * c - dy * s, y0 = dx * s + dy * c;
      middle.at(x0); const l0 = 1 / Math.sqrt(1 + middle.slope * middle.slope);
      middle.at(x0 + l0 * STEP_M / 2); const { slope } = middle, l = 1 / Math.sqrt(1 + slope * slope), x = x0 + l * STEP_M, told = y0 + slope * l * STEP_M;
      middle.at(x); const off = beside ? told : told + (middle.lateral - told) * JOIN;      // (what the last one is off by is soon left behind)
      this.put(i, x, off, middle.slope, pose, c, s); this.left_[i] = this.left_[k]; this.going[i] = this.going[k]; this.waver[i] = this.waver[k]; this.doubt[i] = Math.min(off_(x) ** 2, this.doubt[k] + 0.02);
      if (beside) for (const rim of rims) rim.move(k, i); else this.ends(road, i, x, (middle.lateral - off) / Math.sqrt(1 + middle.slope * middle.slope), 1, true);
      this.total++;
      if (l < 0.3) break;
    }
  }
  /** Its lines, and where nothing of them is. s: how far we had driven then. */
  take(road, known, s) {
    this.lose(); this.on = true; this.silent = 0;
    if (road.told) this.toldS = s;
    const seen = !road.told && (this.toldS === null || Math.abs(s - this.toldS) > LOOK_M);       // the stock camera's word for the kind of line
    if (road.told || road.lines.length > 1) this.wide = road.wide;
    for (const rim of this.rims) rim.on = Array.isArray(road[rim.side < 0 ? 'left' : 'right']?.[0]);
    for (const l of road.lines) {
      if (!Number.isInteger(l?.place) || Math.abs(l.place) > LANE_MAX || !PARTS[l.style] || !(l.alpha === undefined || Number.isFinite(l.alpha))) continue;
      let o = this.tracks.find((k) => k.place === l.place);
      if (!o) { o = { place: l.place, alpha: 0, past: null, beyond: false, target: 0, edge: l.edge ? 1 : 0, ends: false, on: true, looks: [] }; this.tracks.push(o); }
      o.on = true; o.target = clamp(finite(l.alpha, 1), 0, 1); o.ends = l.edge === true;
      // the model does not see what a line looks like: it keeps the look a message told for as far as that saw it, then the stock camera's
      if (road.told || !o.looks.length || (seen && (l.known || o.told))) { this.look(o, l.style, l.color, road.told ? grounded(laneEnds(l), (x) => this.along_(x), this.wide) : null); o.told = road.told; if (road.told) o.asks = 0; }
      if (!road.told && known) this.standsFor(o);
    }
    this.tracks.sort((a, b) => a.place - b.place);
    const zero = this.along_(0), pairs = (list) => (list || []).map((x) => (Number.isFinite(x) ? this.along_(x) - zero : x));
    this.openings.tell(pairs(road.open), zero, known); this.rims[0].gaps.tell(pairs(road.leftOpen), zero, known); this.rims[1].gaps.tell(pairs(road.rightOpen), zero, known);
    this.finish.tell(road.end ? [this.along_(road.end) - zero, 1000] : [], zero, known);
  }
  /** The model tells only that a line runs in this place: while the one that belongs there has not begun, it is another that comes over from beside it. */
  standsFor(o) {
    const now = o.looks[o.looks.length - 1], here = (k, look) => this.beside_(look, k.place - o.place);
    if (!now.ends || here(o, now) > 0.5) return;
    const other = this.tracks.find((k) => k !== o && k.looks.length && here(k, k.looks[k.looks.length - 1]) > 0.5);
    if (other) { const { style, color } = other.looks[other.looks.length - 1]; this.look(o, style, color); }
  }
  markOn(j) { return this.sigma[j]; }
  markOf(x) { return this.sigmaAt(x); }
  /** Metres along the road of what the message has x metres ahead. */
  along_(x) {
    const { ax, total } = this;
    let i = 1;
    while (i < total - 1 && ax[i] < x) i++;
    return this.mark(i - 1) + (x - ax[i - 1]) / Math.max(0.3, ax[i] - ax[i - 1]) * STEP_M;
  }

  /** The places from where our car is now, what of them lies ahead of each other, and the road at `along`. */
  carry(ego, dt = 0) {
    const { bx, by, nx, ny, left_, going, gx, gy, total, along, n, rims, sigma, waver } = this, { cos: c, sin: s, x: ex, y: ey } = ego;
    if (total < 4) return false;
    this.turn = [c, s];
    let from = 0, best = Infinity;
    for (let i = 0; i < total; i++) {
      const x0 = (bx[i] - ex) * c - (by[i] - ey) * s;
      if (dt > 0) { settle(left_, going, i, GLIDE, dt); const fast = Math.abs(going[i]); waver[i] += (fast - waver[i]) * Math.min(1, dt / (fast > waver[i] ? WAVER_S : CALM_S)); for (const rim of rims) rim.glide(i, dt); }
      const dx = bx[i] + nx[i] * left_[i] - ex, dy = by[i] + ny[i] * left_[i] - ey;
      gx[i] = dx * c - dy * s; gy[i] = dx * s + dy * c;
      const d = Math.abs(gx[i] - 1) + Math.max(0, Math.abs(gy[i]) - 6) * 2;
      if (d < best) { best = d; from = i; }
    }
    if (best > 12) return false;
    let lo = from, hi = from;
    const least = 0.34 * STEP_M;        // what turns further away than 70 degrees cannot be told by how far ahead it is
    while (hi < total - 1 && gx[hi + 1] - gx[hi] > least) hi++;
    while (lo > 0 && gx[lo] - gx[lo - 1] > least) lo--;
    if (hi - lo < 4) return false;
    const { kx, ky, km } = this, count = this.count = hi - lo + 1;
    for (let k = 0; k < count; k++) { const i = lo + k; kx[k] = gx[i]; ky[k] = gy[i]; for (const rim of rims) { rim.to[k] = Math.max(0, rim.far[i] + rim.left[i]); rim.part[k] = rim.here[i]; } }
    for (let i = 0; i < count; i++) { const a = Math.max(0, i - 1), b = Math.min(count - 1, i + 1); km[i] = (ky[b] - ky[a]) / (kx[b] - kx[a]); }
    this.low = lo;
    for (const rim of rims) rim.bend(kx, count);
    const { lat, slope } = this;
    for (let j = 0, i = 0; j < n; j++) {
      const x = along[j];
      while (i < count - 2 && kx[i + 1] < x) i++;
      const h = kx[i + 1] - kx[i], u = (x - kx[i]) / h, v = 1 - u;
      sigma[j] = this.sigmaOn(i, u);
      if (u <= 0 || u >= 1) { const k = u <= 0 ? i : i + 1; lat[j] = ky[k] + km[k] * (x - kx[k]); slope[j] = km[k]; }
      else { lat[j] = ky[i] * v * v * (1 + 2 * u) + ky[i + 1] * u * u * (3 - 2 * u) + h * u * v * (km[i] * v - km[i + 1] * u); slope[j] = km[i] * v + km[i + 1] * u; }
      rims[0].lay(j, i, h, u); rims[1].lay(j, i, h, u);
    }
    this.tail = hi < total - 1 ? kx[count - 1] : 1e4; this.head = lo > 0 ? kx[0] : -1e4;
    // where it still swings far ahead it is not shown yet; nor what turns away from us, softly
    const { first } = this, before = this.piece, at = from - lo, l = Math.sqrt(1 + km[at] * km[at]), turned = smooth(this.tail, 1, 10);
    if (before && Math.min(before[1], first + hi) - Math.max(before[0], first + lo) < 3) this.trust.fill(0);        // round a corner: another piece of the road, that comes softly
    this.piece = [first + lo, first + hi];
    this.square = this.show > 0 ? approach(this.square, smooth(1 / l, ASKEW[0], ASKEW[1]), dt, SHOW_S) : smooth(1 / l, ASKEW[0], ASKEW[1]);
    for (let j = 0, i = 0, sure = 1; j < n; j++) {
      const x = along[j];
      while (i < count - 2 && kx[i + 1] < x) i++;
      const f = clamp((x - kx[i]) / (kx[i + 1] - kx[i]), 0, 1), k = lo + i;
      if (x > SURE_M) sure = Math.min(sure, 1 - smooth(waver[k] * (1 - f) + waver[k + 1] * f, SWING[0], SWING[1]) * smooth(x, SURE_M, SURE_M + 20));
      const trust = sure * turned * (1 - smooth(x, this.tail - TAIL_M, this.tail - 1)) * smooth(x, this.head + 1, this.head + TAIL_M);
      this.trust[j] = this.show > 0 ? approach(this.trust[j], trust, dt, SHOW_S) : trust;
    }
    return true;
  }
  /** Metres along the road between places i and i + 1 of those drawn, u of the way ahead: a smooth curve too. */
  sigmaOn(i, u) {
    const { kx, count, low } = this, h = kx[i + 1] - kx[i], at = (k) => (kx[Math.min(count - 1, k + 1)] - kx[Math.max(0, k - 1)]) / (Math.min(count - 1, k + 1) - Math.max(0, k - 1));
    const a = this.mark(low + i), m0 = STEP_M / at(i), m1 = STEP_M / at(i + 1);
    if (u <= 0) return a + u * h * m0;
    if (u >= 1) return a + STEP_M + (u - 1) * h * m1;
    const v = 1 - u;
    return a + STEP_M * u * u * (3 - 2 * u) + h * u * v * (m0 * v - m1 * u);
  }
  /** How far ahead is what lies `mark` metres along the road. */
  ahead(mark) {
    const { kx, count, low } = this, i = clamp(Math.floor(mark / STEP_M) - this.first - low, 0, count - 2);
    let lo = -40, hi = 41;      // beyond the ends it goes straight on
    if (mark > this.mark(low + i) && mark < this.mark(low + i + 1)) { lo = 0; hi = 1; }
    for (let k = 0; k < 24; k++) { const mid = (lo + hi) / 2; if (this.sigmaOn(i, mid) < mark) lo = mid; else hi = mid; }
    return kx[i] + (lo + hi) / 2 * (kx[i + 1] - kx[i]);
  }
  /** The line across the road where it ends, on the ground as our car sees it now however far that has turned: a point of it (x, y), the way
   * the road runs there (fx, fy) and how much of it there is. */
  barAt({ a, w }) {
    const { gx, gy, nx, ny, total, turn: [c, s] } = this, at = a / STEP_M - this.first, i = clamp(Math.floor(at), 0, total - 2), u = clamp(at - i, 0, 1);
    const mix = (list) => list[i] + (list[i + 1] - list[i]) * u, across = mix(nx), along = mix(ny), long = Math.hypot(across, along) || 1;
    const fx = (across * s + along * c) / long, fy = (along * s - across * c) / long, on = (at - i - u) * STEP_M;       // (beyond the last place it goes straight on)
    return { x: mix(gx) + fx * on, y: mix(gy) + fy * on, fx, fy, w };
  }
  sigmaAt(x) {
    const { along, sigma, n } = this;
    let i = 1;
    while (i < n - 1 && along[i] < x) i++;
    return sigma[i - 1] + (sigma[i] - sigma[i - 1]) * (x - along[i - 1]) / (along[i] - along[i - 1]);
  }

  update(ego, dt) {
    if (!this.on) this.silent += dt;
    if (!this.total) { this.bar = null; return false; }
    if (this.anew) {      // it comes as one: nothing of it by itself on top of that
      this.anew = false;
      for (const rim of this.rims) { rim.here.set(rim.sure); rim.show = rim.on ? 1 : 0; }
      for (const o of this.tracks) { o.alpha = o.target; for (const look of o.looks) look.w = 1; }
    }
    if ((!this.on && this.show <= 0 && this.silent > GONE_S) || !this.carry(ego, dt)) { this.total = 0; this.count = 0; this.show = 0; this.tracks = []; this.strokes.length = 0; this.bar = null; return false; }
    for (let j = 0; j < this.n; j++) { this.cos[j] = 1 / Math.sqrt(1 + this.slope[j] * this.slope[j]); this.sin[j] = this.slope[j] * this.cos[j]; }
    this.width = this.wideNow.to(this.wide, WIDTH_RATE, dt, 0.4); this.ended = false;
    for (const o of this.tracks) {
      o.alpha = approach(o.alpha, o.on ? o.target : 0, dt, FADE_S); o.edge = approach(o.edge, o.ends ? 1 : 0, dt, FADE_S);
      this.lookOn(o, dt, FADE_S);
    }
    this.show = approach(this.show, this.on ? 1 : 0, dt, SHOW_S);
    if (this.tracks.some((o) => !o.on && o.alpha <= 0)) this.tracks = this.tracks.filter((o) => o.on || o.alpha > 0);
    const behind = this.mark(this.low) - 2, seen = (o, side = 0) => this.toCorners(o, side, dt);
    this.openings.step(dt, behind); this.finish.step(dt, behind);
    const ends = this.finish.list.map((o) => ({ a: this.ahead(o.a), b: this.ahead(o.b), w: o.w })), open = this.openings.list.map((o) => seen(o));
    this.gaps = { ends, open };
    this.paintAt([...open, ...ends]);
    this.plan();
    this.cuts = runsWithout(this.runs, ends, 0, this.near);
    for (const rim of this.rims) { rim.cutAt(dt, behind, seen, this.near, this.along, ends); rim.step(dt, this.last(rim), rim.end); }
    for (const rim of this.rims) { rim.most = 0; for (let j = 0; j < this.n; j++) { rim.glow[j] *= this.trust[j]; if (rim.glow[j] > rim.most) rim.most = rim.glow[j]; } }
    this.whole = !ends.length && this.rims[0].whole && this.rims[1].whole;
    const end = ends.length ? ends.reduce((p, o) => (o.w > p.w ? o : p)) : null;
    this.bar = ends.length ? this.barAt(this.finish.list[ends.indexOf(end)]) : null;
    this.end = end && end.a > PASSED_M[0] ? { x: end.a, w: end.w * smooth(end.a, ...PASSED_M) } : null;       // (once we are over it our way goes on)
    for (const o of this.tracks) if (o.ends) { o.beyond = false; o.past = approach(o.past ?? 0, 0, dt, FADE_S); } else this.within(o, dt);      // (the line told as the road's own end belongs there)
    return this.show > 0;
  }
  /** A stretch between the two corners of a side road, ours to theirs as they are drawn (ffsd_motion.js: a little behind the messages). side: whose, 0 either. */
  toCorners(o, side, dt) {
    const { corners } = this, gap = { a: this.ahead(o.a), b: this.ahead(o.b), w: o.w }, endless = gap.b > SCENE_FAR_M;
    let best = CORNER_M, over = null;
    if (corners) for (const [x0, y0, x1, y1, over0, over1] of corners) {
      if (side && (y0 > this.at(this.lat, x0) ? 1 : -1) !== side) continue;
      // the place along the road next to which a corner lies
      const place = (x, y) => { const k = this.slopeAt(x); return x + k * (y - this.at(this.lat, x)) / (1 + k * k); }, a = place(x0, y0), b = place(x1, y1), near = Math.min(a, b), far = Math.max(a, b);
      const miss = endless ? Math.abs(gap.a - near) : Math.abs((gap.a + gap.b - near - far) / 2);
      if (miss < best) { best = miss; over = a < b ? [over0, over1] : [over1, over0]; }
    }
    // (another corner comes in the place of one that is too far off: over to that one)
    o.over ||= [new Follow(), new Follow()];
    gap.a += o.over[0].to(over ? over[0] : 0, OVER, dt); gap.b = Math.max(gap.a, gap.b + o.over[1].to(over && !endless ? over[1] : 0, OVER, dt));
    return gap;
  }
  /** Where solid and dashed lines have paint now. Every dash has a number of its own and stays where it lies on the ground. */
  paintAt(gaps) {
    const { solid, dash, shape: { dash: { length, period } }, numbers } = this;
    let n = 0;
    this.solids = runsWithout(solid, gaps, 0, this.near); numbers.length = 0;
    const from = Math.floor(this.sigmaAt(this.near) / period), to = Math.ceil(this.sigmaAt(SCENE_FAR_M) / period);
    for (let k = from; k <= to; k++) {
      const a = this.ahead(k * period), b = this.ahead(k * period + length);
      for (let i = 0; i < this.solids && n < dash.length; i += 3) {
        const f = Math.max(a, solid[i]), t = Math.min(b, solid[i + 1]);
        if (t - f > 0.02) { dash[n] = f; dash[n + 1] = t; dash[n + 2] = solid[i + 2]; numbers.push(f === a ? k : k + 0.5); n += 3; }
      }
    }
    this.dashes = n;
  }
  /** How much of a line there is x metres ahead. */
  strength(x) { return this.at(this.trust, x); }
  dashNumber(i) { return this.numbers[i / 3]; }

  /** For the 3D road: places along it from the nearest to the furthest, close together where something begins or ends over `soft` metres.
   * x, y, s, c: ahead, to the right, sin and cos of the way it runs; way: metres along the road (modulo `period`, but ever more); lines, road:
   * how much there is of what is painted and of the ground; mark: metres along the road as a line that begins or ends has them; rims: [{ dist, out, shut, glow }], the last with where a kerb is drawn. */
  stations(soft) {
    const { along, n, shape: { dash: { period } }, gaps: { ends, open } } = this, near = along[0], far = along[n - 1], cuts = [], all = Array.from(along);
    const add = (list, wide) => { for (const { a, b } of list) for (const x of [a, b]) if (x > near - wide && x < far + wide) { cuts.push(x); for (const k of [-0.5, -0.25, 0, 0.25, 0.5]) { const at = x + k * wide; if (at > near && at < far) all.push(at); } } };
    add(open, soft); add(ends, soft); for (const rim of this.rims) add(rim.gapsNow, soft);
    if (this.ended) for (const o of this.tracks) for (const { ends: some } of o.looks) if (some) for (const mark of some.corners(soft)) { const x = this.ahead(mark); if (x > near && x < far) { cuts.push(x); all.push(x); } }
    if (cuts.length) all.sort((a, b) => a - b);
    const m = all.length, make = () => new Float64Array(m), out = { m, x: all, y: make(), s: make(), c: make(), way: make(), mark: make(), soft, lines: make(), road: make(), rims: this.rims.map((rim) => ({ side: rim.side, most: rim.most, open: rim.open, dist: make(), out: make(), shut: make(), glow: make(), free: make() })) };
    const base = Math.floor(this.sigma[0] / period) * period;
    for (let k = 0, j = 1; k < m; k++) {
      const x = all[k];
      while (j < n - 1 && along[j] < x) j++;
      const f = clamp((x - along[j - 1]) / (along[j] - along[j - 1]), 0, 1), at = (values) => values[j - 1] + (values[j] - values[j - 1]) * f, trust = at(this.trust), end = left(ends, x, soft);
      out.y[k] = at(this.lat); out.s[k] = at(this.sin); out.c[k] = at(this.cos); out.mark[k] = at(this.sigma); out.way[k] = out.mark[k] - base; out.road[k] = trust * end; out.lines[k] = trust * end * left(open, x, soft);
      for (let i = 0; i < 2; i++) { const rim = this.rims[i], to = out.rims[i]; to.dist[k] = at(rim.dist); to.out[k] = at(rim.out); to.shut[k] = at(rim.shut); to.free[k] = end * left(rim.gapsNow, x, soft); to.glow[k] = at(rim.glow) * to.free[k]; to.free[k] *= trust; }
    }
    return out;
  }
  /** Where the road is drawn flat: one of paints() on the screen, going so fast, a dash at a time and a solid line at once. put(m): of the
   * places px, py (half as wide as ph), the nearest first, there are m, and as much of the line at each as pa says. */
  brush(vp, { off, dashed, ends: some }, speed, put) {
    const { along, n, gaps: { ends, open }, shape: { width, dash: { length, period } } } = this, far = along[n - 1], edge = edgeSoft(speed), pa = this.pa ||= new Float64Array(this.px.length);
    let i = 1, m = 0, most = 0;
    const add = (x, much, wide) => {
      while (i < n - 1 && along[i] < x) i++;
      const mark = some ? this.markOf(x) : 0;
      this.point(vp, some ? off + some.aside(mark) * this.width : off, x, i, m, wide); pa[m] = much * this.strength(x) * left(ends, x, edge) * left(open, x, edge) * (some ? some.part(mark, edge) : 1); most = Math.max(most, pa[m++]);
    };
    if (!dashed && some) {
      const places = [...along, ...some.corners(edge).map((mark) => this.ahead(mark))].filter((x) => x >= this.near && x <= far).sort((a, b) => a - b);
      for (const x of places) if (m < pa.length) add(x, 1, width.solid);
      if (most > 0.01) put(m);
      return;
    }
    if (!dashed) { for (let j = 0; j < n; j++) if (along[j] >= this.near) add(along[j], 1, width.solid); if (most > 0.01) put(m); return; }
    for (let k = Math.floor(this.sigmaAt(this.near) / period) - 1, to = Math.ceil(this.sigmaAt(far) / period); k <= to; k++) {
      // a pixel far ahead covers more of the road than the shutter
      const depth = Math.max(1, sceneDepth(this.ahead(k * period))), soft = Math.hypot(dashSoft(speed), 1.5 * depth * depth / (vp.focal * vp.camH)), h = soft / 2, steps = depth < 60 ? 14 : 6;
      i = 1; m = 0; most = 0;
      for (let q = 0; q <= steps; q++) {
        const s = -h + (length + soft) * q / steps, x = this.ahead(k * period + s), much = dashAlpha(s, soft, length, ALONE);
        if (x >= this.near && x <= far) add(x, much, width.dashed * dashWide(much));
      }
      if (m > 1 && most > 0.01) put(m);
    }
  }
  /** Every line there is now, its old looks before its new one: [{ off (metres from the middle), color, alpha, dashed, ends (LaneEnds, null) }]. */
  paints() {
    const out = [], { shape: { aside } } = this;
    for (const old of [true, false]) for (const o of this.tracks) {
      const last = o.looks.length - 1, off = this.offset(o.place), w = o.looks[last].w;
      o.looks.forEach((look, k) => {
        if ((k < last) !== old) return;
        const alpha = o.alpha * (1 - o.past) * (old ? look.w * leaves(w) : last ? comes(w) : 1);
        for (const [side, dashed] of PARTS[look.style]) if (alpha > 0.004) out.push({ off: off + side, color: look.color, alpha: alpha * (aside ? aside(off + side) : 1), dashed, ends: look.ends });
      });
    }
    return out;
  }
}
