// Junctions (roadMarks' sides, leftOpen, rightOpen, roadEnd): the roads that go off to a side of ours, their ground, their kerbs round
// the corners and a yellow line in the middle of the large ones; and the stretches of our own road where nothing of it is drawn.
// Pure state and geometry as pretty_marks.js, which carries them over the ground with everything else; pretty_view.js and
// ffsd_road3d.js draw them. Coordinates are modelV2's: x forward, y right, metres.
import { SCENE_FAR_M, approach, ease, smooth } from './pretty_model.js';

const FOLLOW_S = 0.2, FADE_S = 0.3, SAME_M = 3, ENDLESS_M = 1000;
const MAX_SIDES = 8, MAX_POINTS = 24, REACH_M = 300, BEHIND_M = -70, BAR_MAX_M = 60, MOUTH_M = 0.5, HEAD_M = 5;
export const JOIN_M = 1.5, JOIN_LONG_M = 10;
const STEPS = 4, LONG = 3, CORNER = Math.cos(50 * Math.PI / 180), STRAIGHT = Math.cos(1.5 * Math.PI / 180);
export const PATH_ENDS_M = 6;            // so far before the end of our road the band of our way begins to go

// ---------- stretches where something is not drawn ----------
/** [from, to] along our road in metres driven (EgoTrack.s) + x. Each comes and goes softly, and glides to where a new message has it. */
export class Gaps {
  constructor(tau = FOLLOW_S) { this.tau = tau; this.list = []; }
  clear() { this.list = []; }
  /** pairs: from, to, from, to, ... metres ahead when we had driven s; known: there was a road before, so new ones fade in. */
  tell(pairs, s, known) {
    for (const o of this.list) o.on = false;
    for (let i = 0; i + 1 < (pairs?.length || 0); i += 2) {
      const from = pairs[i] + s, to = Math.min(pairs[i + 1], ENDLESS_M) + s;
      if (!(to - from > 0.05 && Number.isFinite(from) && Number.isFinite(pairs[i + 1]))) continue;
      let o = null, most = -SAME_M;          // the one it lies over the most, or was just beside
      for (const k of this.list) { const over = Math.min(k.to, to) - Math.max(k.from, from); if (!k.on && over > most) { most = over; o = k; } }
      if (!o) { o = { a: from, b: to, from, to, w: known ? 0 : 1, on: true }; this.list.push(o); }
      o.from = from; o.to = to; o.on = true;
    }
  }
  /** behind: metres driven of the place where nothing can be seen any more. */
  step(dt, behind) {
    const e = ease(dt, this.tau);
    for (const o of this.list) { o.a += (o.from - o.a) * e; o.b += (o.to - o.b) * e; o.w = approach(o.w, o.on ? 1 : 0, dt, FADE_S); }
    if (this.list.some((o) => (!o.on && o.w <= 0) || o.b < behind)) this.list = this.list.filter((o) => (o.on || o.w > 0) && o.b >= behind);
  }
}
/** What is drawn between `near` and the end of the scene, without those gaps: from, to, strength into `out`; returns how many numbers. */
export function runsWithout(out, gaps, s, near) {
  let n = 0, x = near;
  while (x < SCENE_FAR_M && n < out.length) {      // up to the next place where one of them begins or ends
    let to = SCENE_FAR_M, w = 1;
    for (const o of gaps) {
      const a = o.a - s, b = o.b - s;
      if (a <= x && b > x) { w = Math.min(w, 1 - o.w); if (b < to) to = b; } else if (a > x && a < to) to = a;
    }
    if (w > 0 && to - x > 0.02) { out[n] = x; out[n + 1] = to; out[n + 2] = w; n += 3; }
    x = to;
  }
  return n;
}
/** Where the band of our way ends with our road: { x, w } or null. FFSD mode works it out by itself (ffsd_motion.js). */
export const pathStop = (view) => (view.pathStop === undefined ? view.road?.lines?.end : view.pathStop) || null;
/** How much of the band of our way is left `forward` metres ahead where our road ends: end: { x, w } or null. */
export const pathLeft = (end, forward) => (end ? 1 - end.w * smooth(forward, end.x - PATH_ENDS_M, end.x) : 1);

// ---------- the roads themselves ----------
const numbers = (list, n) => Array.isArray(list) && list.length === n && list.every((v) => Number.isFinite(v) && Math.abs(v) < REACH_M);
/** Points on each of its kerbs, or 0 when it cannot be drawn. */
function pointsOf(side) {
  const n = Array.isArray(side?.near) ? side.near.length >> 1 : 0;
  return n >= 3 && n <= MAX_POINTS && numbers(side.near, 2 * n) && numbers(side.far, 2 * n) && Number.isFinite(side.alpha ?? 1) ? n : 0;
}

/** A line on the ground, ready to be drawn: x, y, its heading's sin and cos, `part` of its strength at each of m points. out: which
 * side (1 right, -1 left of the way it runs) lies outside of the road, and room: how far one can go there before the lines meet.
 * met: how much of another kerb there is where it begins. */
export class Curve {
  constructor() { this.m = 0; this.size = 0; this.out = 1; this.tail = 0; this.met = 1; }
  hold(m) {
    if (m > this.size) { this.size = m + 16; for (const name of ['x', 'y', 's', 'c', 'part', 'room']) this[name] = new Float64Array(this.size); }
    this.m = m;
  }
  /** Headings from the points, and the room outside. */
  finish(out) {
    const { x, y, s, c, room, m } = this;
    this.out = out;
    for (let k = 0; k < m; k++) {
      const a = Math.max(0, k - 1), b = Math.min(m - 1, k + 1), dx = x[b] - x[a], dy = y[b] - y[a], d = Math.hypot(dx, dy);
      if (d > 1e-6) { c[k] = dx / d; s[k] = dy / d; } else { c[k] = k ? c[k - 1] : 1; s[k] = k ? s[k - 1] : 0; }
    }
    for (let k = 0; k < m; k++) {
      const a = Math.max(0, k - 1), b = Math.min(m - 1, k + 1), turn = out * (s[b] * c[a] - c[b] * s[a]), way = Math.hypot(x[b] - x[a], y[b] - y[a]);
      room[k] = turn > 1e-4 ? Math.max(0.1, 0.85 * way / turn) : 1e3;
    }
  }
  /** put(x, y) at k, d metres outside of it. */
  beside(k, d, put) { const w = this.out * Math.min(d, this.room[k]); put(this.x[k] - this.s[k] * w, this.y[k] + this.c[k] * w); }
}

/** The way a kerb runs at each of its points: round through its neighbours, straight where a long stretch begins. */
function ways(p, n, from, wx, wy) {
  const dx = (i) => p[from + 2 * i + 2] - p[from + 2 * i], dy = (i) => p[from + 2 * i + 3] - p[from + 2 * i + 1];
  for (let i = 0; i < n; i++) {
    const a = Math.max(0, i - 1), b = Math.min(n - 2, i), la = Math.hypot(dx(a), dy(a)), lb = Math.hypot(dx(b), dy(b));
    let x, y;
    if (la < 1e-3 || lb > LONG * la) { x = dx(b); y = dy(b); } else if (lb < 1e-3 || la > LONG * lb) { x = dx(a); y = dy(a); }
    else { x = dx(a) / la * lb + dx(b) / lb * la; y = dy(a) / la * lb + dy(b) / lb * la; }
    const d = Math.hypot(x, y) || 1;
    wx[i] = x / d; wy[i] = y / d;
  }
  // the first point: as round as the rest of the first stretch
  const l = Math.hypot(dx(0), dy(0));
  if (l > 1e-3 && l * LONG >= Math.hypot(dx(1), dy(1))) {
    const ux = dx(0) / l, uy = dy(0) / l, k = 2 * (wx[1] * ux + wy[1] * uy);
    wx[0] = k * ux - wx[1]; wy[0] = k * uy - wy[1];
  }
}

export class SideRoads {
  constructor() { this.all = new Map(); this.bar = new Curve(); this.barShow = 0; this.barOn = false; this.w = Array.from({ length: 4 }, () => new Float64Array(MAX_POINTS)); }
  clear() { this.all.clear(); this.barShow = 0; this.barOn = false; }
  lose() { this.barOn = false; for (const o of this.all.values()) o.on = false; }
  /** A new message's sides, seen from `pose` (EgoTrack.at): onto the ground. ends: our road ends there, and nothing else in the message
   * says where: the kerb across its end goes from one of them to the other. */
  observe(sides, pose, ends = false) {
    this.lose();
    this.barOn = ends;
    if (!Array.isArray(sides)) return;
    const c = Math.cos(pose.h), s = Math.sin(pose.h);
    for (const side of sides.slice(0, MAX_SIDES)) {
      const n = pointsOf(side);
      if (!n) continue;
      const key = `${side.id}|${n}`, old = this.all.get(key), inner = numbers(side.inner, 4) ? side.inner : null;
      if (old?.on) continue;
      const pts = new Float64Array(4 * n + 4);      // near, far, inner
      [side.near, side.far, inner || []].forEach((list, k) => {
        for (let i = 0; i + 1 < list.length; i += 2) { const j = 2 * n * k + i, x = list[i], y = list[i + 1]; pts[j] = pose.x + x * c + y * s; pts[j + 1] = pose.y - x * s + y * c; }
      });
      const o = old || { n, off: new Float64Array(4 * n + 4), here: new Float64Array(4 * n + 4), alpha: 0, vis: 0, line: side.centerLine === true ? 1 : 0, near: new Curve(), far: new Curve(), middle: new Curve() };
      if (old) for (let i = 0; i < pts.length; i++) o.off[i] = i >= 4 * n && !(inner && old.inner) ? 0 : o.pts[i] + o.off[i] - pts[i];
      else o.alpha = Math.max(0, Math.min(1, side.alpha ?? 1));
      o.pts = pts; o.inner = !!inner; o.target = Math.max(0, Math.min(1, side.alpha ?? 1)); o.centerLine = side.centerLine === true; o.on = true;
      this.all.set(key, o);
    }
  }
  /** Those to draw now: [{ alpha, near, far, middle (Curves), line, inner: [x0, y0, x1, y1] or null, at, to }], at: how far ahead their
   * middle is where they leave our road, to: their far kerb there. */
  update(ego, dt) {
    const out = [], keep = 1 - ease(dt, FOLLOW_S), e = ease(dt, FADE_S), c = Math.cos(ego.h), s = Math.sin(ego.h);
    for (const [key, o] of this.all) {
      o.alpha += (o.target - o.alpha) * e;
      o.vis = approach(o.vis, o.on ? 1 : 0, dt, FADE_S);
      o.line = approach(o.line, o.centerLine ? 1 : 0, dt, FADE_S);
      if (!o.on && o.vis <= 0) { this.all.delete(key); continue; }
      const { n, pts, off, here } = o;
      let x0 = Infinity, x1 = -Infinity;
      for (let i = 0; i < pts.length; i += 2) {
        off[i] *= keep; off[i + 1] *= keep;
        const dx = pts[i] + off[i] - ego.x, dy = pts[i + 1] + off[i + 1] - ego.y;
        here[i] = dx * c - dy * s; here[i + 1] = dx * s + dy * c;
        if (i < 4 * n) { x0 = Math.min(x0, here[i]); x1 = Math.max(x1, here[i]); }
      }
      const alpha = o.alpha * o.vis;
      if (alpha < 0.01 || x1 < BEHIND_M || x0 > SCENE_FAR_M) continue;
      this.shape(o);
      out.push({ alpha, near: o.near, far: o.far, middle: o.middle, line: o.line, inner: o.inner ? here.subarray(4 * n, 4 * n + 4) : null, at: (here[0] + here[2 * n]) / 2, to: Math.max(here[0], here[2 * n]) });
    }
    return out;
  }
  /** The message says where our kerbs are and where theirs begin, each measured for itself and up to half a metre apart: theirs are led
   * to the very ends of ours over the first metres. list: what update() returned; lines: our road (RoadLines) or null. */
  join(list, lines) {
    for (const o of list) for (const curve of [o.near, o.far]) {
      const end = lines?.kerbEnd(curve.x[0], curve.y[0], curve === o.near) ?? null;
      curve.met = end ? end.w * lines.show : 0;
      if (!end) continue;
      const { x, y, s, c, m } = curve, dx = end.x - x[0], dy = end.y - y[0], w = lines.show * (1 - smooth(Math.hypot(dx, dy), JOIN_M, 2 * JOIN_M));
      if (w <= 0) continue;
      for (let k = 0, d = 0, px = x[0], py = y[0]; k < m; k++) {
        d += Math.hypot(x[k] - px, y[k] - py); px = x[k]; py = y[k];
        const f = w * (1 - smooth(d, 0, JOIN_LONG_M));
        if (f <= 0) break;
        x[k] += dx * f; y[k] += dy * f;
      }
      curve.finish(curve.out);
      const cos = c[0] + (end.cos - c[0]) * w, sin = s[0] + (end.sin - s[0]) * w, l = Math.hypot(cos, sin) || 1;
      c[0] = cos / l; s[0] = sin / l;
    }
  }
  /** The kerb between the far corners of the two that meet us at the end of our road, while there is no middle of it (we turn):
   * { curve, alpha, show } or null, show: how much of it is there. list: what update() returned. */
  wall(list, dt) {
    this.barShow = approach(this.barShow, this.barOn && list.length > 1 ? 1 : 0, dt, FADE_S);
    if (this.barShow <= 0 || list.length < 2) return null;
    let best = Infinity, pair = null;
    for (let i = 0; i < list.length; i++) for (let k = i + 1; k < list.length; k++) {
      const a = list[i].far, b = list[k].far, d = Math.hypot(a.x[0] - b.x[0], a.y[0] - b.y[0]);
      if (d < best) { best = d; pair = [list[i], list[k]]; }
    }
    if (best < 0.05 || best > BAR_MAX_M) return null;
    const [a, b] = pair, curve = across(this.bar, [a.far.x[0], a.far.y[0]], [b.far.x[0], b.far.y[0]]), dx = curve.x[1] - curve.x[0], dy = curve.y[1] - curve.y[0];
    curve.finish(dx * (a.near.y[0] - curve.y[0]) - dy * (a.near.x[0] - curve.x[0]) > 0 ? -1 : 1);     // outside is away from where we came
    return { curve, alpha: this.barShow * Math.min(a.alpha, b.alpha), show: this.barShow };
  }
  /** Its two kerbs with the corners round, as many points on both so that the ground lies between them step by step, and the line between. */
  shape({ n, here, near, far, middle }) {
    const [nx, ny, fx, fy] = this.w, cuts = [];
    ways(here, n, 0, nx, ny); ways(here, n, 2 * n, fx, fy);
    let m = 1;
    for (let i = 0; i < n - 1; i++) {
      let round = false;
      for (const [from, wx, wy] of [[0, nx, ny], [2 * n, fx, fy]]) {
        const dx = here[from + 2 * i + 2] - here[from + 2 * i], dy = here[from + 2 * i + 3] - here[from + 2 * i + 1], l = Math.hypot(dx, dy) || 1;
        if ((wx[i] * dx + wy[i] * dy) / l < STRAIGHT || (wx[i + 1] * dx + wy[i + 1] * dy) / l < STRAIGHT) round = true;
      }
      cuts.push(round ? STEPS : 2); m += cuts[i];
    }
    near.hold(m); far.hold(m);
    let tail = 0;
    [[near, 0, nx, ny], [far, 2 * n, fx, fy]].forEach(([curve, from, wx, wy]) => {
      let k = 0;
      for (let i = 0; i < n - 1; i++) {
        const x0 = here[from + 2 * i], y0 = here[from + 2 * i + 1], x1 = here[from + 2 * i + 2], y1 = here[from + 2 * i + 3], l = Math.hypot(x1 - x0, y1 - y0);
        const ux = (x1 - x0) / (l || 1), uy = (y1 - y0) / (l || 1), last = i === n - 2;
        // a sharp corner stays one
        const a = wx[i] * ux + wy[i] * uy > CORNER ? l : 0, b = wx[i + 1] * ux + wy[i + 1] * uy > CORNER ? l : 0;
        if (last) tail = k;
        for (let j = 0; j < cuts[i] + (last ? 1 : 0); j++, k++) {
          const u = j / cuts[i], v = 1 - u, p = v * v * (1 + 2 * u), q = u * u * (3 - 2 * u), g = u * v * v, h = -u * u * v;
          const ax = a ? wx[i] : ux, ay = a ? wy[i] : uy, bx = b ? wx[i + 1] : ux, by = b ? wy[i + 1] : uy;
          curve.x[k] = x0 * p + x1 * q + l * (ax * g + bx * h); curve.y[k] = y0 * p + y1 * q + l * (ay * g + by * h);
          curve.part[k] = last ? v : 1;
        }
      }
      curve.tail = tail;
    });
    // outside is away from the other kerb, where the road has left ours
    const t = tail, away = (one, other) => { const b = Math.min(m - 1, t + 1), dx = one.x[b] - one.x[t], dy = one.y[b] - one.y[t]; return dx * (other.y[t] - one.y[t]) - dy * (other.x[t] - one.x[t]) > 0 ? -1 : 1; };
    near.finish(away(near, far)); far.finish(away(far, near));
    // the yellow line begins where the corners are done: at the last but two of its points
    const begin = Math.max(0, tail - cuts[n - 3]);
    middle.hold(m - begin);
    for (let k = begin; k < m; k++) { const j = k - begin; middle.x[j] = (near.x[k] + far.x[k]) / 2; middle.y[j] = (near.y[k] + far.y[k]) / 2; middle.part[j] = near.part[k]; }
    middle.tail = tail - begin; middle.finish(1);
  }
}

/** Where a side road's ground begins: a little on ours, so that no gap is left between them. put(x, y) twice: beside its near kerb, its far one. */
export function mouth(near, far, put) {
  const dx = far.x[0] - near.x[0], dy = far.y[0] - near.y[0], d = Math.hypot(dx, dy) || 1, k = Math.min(near.m, far.m) - 1;
  const ahead = (near.x[k] + far.x[k] - near.x[0] - far.x[0]) * -dy + (near.y[k] + far.y[k] - near.y[0] - far.y[0]) * dx, w = (ahead > 0 ? -MOUTH_M : MOUTH_M) / d;
  put(near.x[0] - dy * w, near.y[0] + dx * w); put(far.x[0] - dy * w, far.y[0] + dx * w);
}
/** With no other kerb where it begins (met 0) a side road's begins softly: into head[k] how much of it there is at k; returns the last k of that. */
export function softly(curve, met, head) {
  let d = 0, k = 0;
  for (; k < curve.m && k < head.length; k++) {
    if (k) d += Math.hypot(curve.x[k] - curve.x[k - 1], curve.y[k] - curve.y[k - 1]);
    head[k] = met + (1 - met) * smooth(d, 0, HEAD_M);
    if (d >= HEAD_M) return k;
  }
  return k - 1;
}
/** The kerb across the end of our road, from its left kerb [x, y] to its right one. */
export function across(curve, left, right) {
  curve.hold(2);
  curve.x[0] = left[0]; curve.y[0] = left[1]; curve.x[1] = right[0]; curve.y[1] = right[1]; curve.part[0] = curve.part[1] = 1; curve.tail = 1;
  curve.finish(-1);        // it runs to the right: ahead of it is on its left
  return curve;
}
