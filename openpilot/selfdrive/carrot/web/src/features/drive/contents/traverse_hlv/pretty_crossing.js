// Pretty mode's flat drawing of a junction: the ground of our road and of those that meet it is one, without seams where they
// lie over each other; the kerbs go round the corners as one line with ours, and the soft band outside goes with them. What is
// where comes from pretty_sides.js; ffsd_road3d.js draws the same in 3D. Used only while another road is there.
import { mouth, softly } from './pretty_sides.js';
import { EDGE_OUT_M, Z_NEAR, css, roadSurface, sceneDepth } from './pretty_model.js';

const NEAR_X = 1.2 - Z_NEAR;             // nothing is drawn from further back: it is far below the picture
const LINE_MIN_PX = 0.5;

/** [x, y, ...] on the ground, cut off behind us. */
function clipped(pts) {
  const out = [], n = pts.length;
  for (let i = 0; i < n; i += 2) {
    const j = (i + n - 2) % n, a = pts[j] >= NEAR_X, b = pts[i] >= NEAR_X;
    if (a !== b) { const f = (NEAR_X - pts[j]) / (pts[i] - pts[j]); out.push(NEAR_X, pts[j + 1] + (pts[i + 1] - pts[j + 1]) * f); }
    if (b) out.push(pts[i], pts[i + 1]);
  }
  return out;
}
const spot = (vp, x, y) => { const k = vp.focal / Math.max(1.2, sceneDepth(x)); return [vp.cx + k * y, vp.horizon + k * vp.camH]; };
function outline(ctx, vp, pts) {
  const p = clipped(pts);
  if (p.length < 6) return;
  for (let i = 0; i < p.length; i += 2) { const [x, y] = spot(vp, p[i], p[i + 1]); if (i) ctx.lineTo(x, y); else ctx.moveTo(x, y); }
  ctx.closePath();
}
/** The ground between two curves, d0 and d1 metres outside of them, from one of their points to another. */
function between(one, other, d0 = 0, d1 = 0, from = 0, to = one.m - 1) {
  const pts = [], put = (x, y) => pts.push(x, y);
  for (let k = from; k <= to; k++) one.beside(k, d0, put);
  for (let k = to; k >= from; k--) other.beside(k, d1, put);
  return pts;
}
/** A side road's ground, d metres past its kerbs, with its mouth on ours. */
function ground(near, far, d) {
  const pts = [], put = (x, y) => pts.push(x, y);
  mouth(near, far, put);
  const [nx, ny, fx, fy] = pts.splice(0, 4);
  return [nx, ny, near.x[0], near.y[0], ...between(near, far, d, d), far.x[0], far.y[0], fx, fy];
}
/** A colour that is whole up to where the road leaves the picture and gone at its end. */
function tailed(ctx, vp, one, other, color) {
  const mid = (k) => [(one.x[k] + other.x[k]) / 2, (one.y[k] + other.y[k]) / 2], a = mid(one.tail), b = mid(one.m - 1);
  let from = 1, to = 0;
  if (one.part[one.m - 1] > 0 || (a[0] < NEAR_X && b[0] < NEAR_X)) return css(color);
  if (a[0] < NEAR_X || b[0] < NEAR_X) {
    const f = (NEAR_X - a[0]) / (b[0] - a[0]), c = [NEAR_X, a[1] + (b[1] - a[1]) * f];
    if (a[0] < NEAR_X) { a[0] = c[0]; a[1] = c[1]; from = 1 - f; } else { b[0] = c[0]; b[1] = c[1]; to = 1 - f; }
  }
  const p = spot(vp, ...a), q = spot(vp, ...b);
  if (Math.hypot(q[0] - p[0], q[1] - p[1]) < 1) return css(color);
  const g = ctx.createLinearGradient(p[0], p[1], q[0], q[1]);
  g.addColorStop(0, css(color, from)); g.addColorStop(1, css(color, to));
  return g;
}
const head = new Float64Array(64);
/** The pieces a kerb is painted in: [from, to, fillStyle]; without another one where it begins (met 0) its beginning is one of its own, that grows. */
function pieces(ctx, vp, curve, color, met = 1) {
  const h = met < 0.999 ? softly(curve, met, head) : 0, rest = tailed(ctx, vp, curve, curve, color);
  if (h < 1 || h >= curve.tail) return [[0, curve.m - 1, rest]];
  let k0 = 0; while (k0 < h && curve.x[k0] < NEAR_X) k0++;
  const p = spot(vp, curve.x[k0], curve.y[k0]), q = spot(vp, curve.x[h], curve.y[h]);
  if (curve.x[h] < NEAR_X || Math.hypot(q[0] - p[0], q[1] - p[1]) < 1) return [[h, curve.m - 1, rest]];
  const g = ctx.createLinearGradient(p[0], p[1], q[0], q[1]);
  g.addColorStop(0, css(color, head[k0])); g.addColorStop(0.5, css(color, (head[k0] + 1) / 2)); g.addColorStop(1, css(color));
  return [[0, h, g], [h, curve.m - 1, rest]];
}
/** A line on the ground, `half` a metre wide to each side and on the screen at least `least` pixels, whichever way it runs. */
function thread(ctx, vp, curve, half, least, from = 0, to = curve.m - 1) {
  let run = [];
  const flush = () => {
    const n = run.length;
    if (n > 1) {
      const edge = run.map(([p, w], k) => {
        const a = run[Math.max(0, k - 1)][0], b = run[Math.min(n - 1, k + 1)][0], d = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, nx = -(b[1] - a[1]) / d, ny = (b[0] - a[0]) / d;
        const wide = Math.max(least, Math.abs((w[0] - p[0]) * nx + (w[1] - p[1]) * ny));
        return [p[0] + nx * wide, p[1] + ny * wide, p[0] - nx * wide, p[1] - ny * wide];
      });
      ctx.moveTo(edge[0][0], edge[0][1]);
      for (let k = 1; k < n; k++) ctx.lineTo(edge[k][0], edge[k][1]);
      for (let k = n - 1; k >= 0; k--) ctx.lineTo(edge[k][2], edge[k][3]);
      ctx.closePath();
    }
    run = [];
  };
  const { x, y, s, c } = curve, put = (px, py, k) => run.push([spot(vp, px, py), spot(vp, px - s[k] * half, py + c[k] * half)]);
  for (let k = from; k <= to; k++) {
    if (k > from && (x[k] >= NEAR_X) !== (x[k - 1] >= NEAR_X)) {
      const f = (NEAR_X - x[k - 1]) / (x[k] - x[k - 1]);
      put(NEAR_X, y[k - 1] + (y[k] - y[k - 1]) * f, k);
      if (x[k] < NEAR_X) flush();
    }
    if (x[k] >= NEAR_X) put(x[k], y[k], k);
  }
  flush();
}

/** Between the bands beside our road and the way it fades with the distance. r: the renderer; on its layer the bands are being added up. */
export function drawCrossing(r, { view, look, plain, told, lines, sides, wall, box }) {
  const ctx = r.lctx, { shape } = r, vp = r.layout.scene, runs = lines?.runs || [], cuts = lines?.cuts || 0, solid = [...look.road.slice(0, 3), 1], [left, right] = lines?.rims || [];
  const cross = told > 0 ? lines.crossKerb() : null;
  const kerbs = sides.flatMap((o) => [[o.near, o.alpha, o.near.met], [o.far, o.alpha, Math.max(o.far.met, wall?.show || 0)]]);
  if (cross) kerbs.push([cross, told * lines.end.w]);
  if (wall) kerbs.push([wall.curve, wall.alpha]);
  // the soft bands outside of their kerbs, added up as ours
  for (const [curve, alpha, there] of kerbs) {
    for (const [k0, k1, style] of pieces(ctx, vp, curve, [...look.edge.slice(0, 3), 1], there)) {
      ctx.fillStyle = style;
      for (const { from, to, light } of shape.bands) { ctx.globalAlpha = look.edge[3] * alpha * light; ctx.beginPath(); outline(ctx, vp, between(curve, curve, from, to, k0, k1)); ctx.fill(); }
    }
  }
  // none of them lies on another road
  ctx.globalCompositeOperation = 'destination-out';
  if (told > 0) for (let i = 0; i < cuts; i += 3) {
    ctx.fillStyle = '#000'; ctx.globalAlpha = told * runs[i + 2]; ctx.beginPath();
    lines.betweenRun(ctx, vp, (j) => EDGE_OUT_M * left.shut[j] - left.out[j], (j) => right.out[j] - EDGE_OUT_M * right.shut[j], runs[i], runs[i + 1]); ctx.fill();
  }
  for (const { near, far, alpha } of sides) { ctx.fillStyle = tailed(ctx, vp, near, far, [0, 0, 0, 1]); ctx.globalAlpha = alpha; ctx.beginPath(); outline(ctx, vp, ground(near, far, 0)); ctx.fill(); }
  // the ground: all of it opaque on a picture of its own, and that under the bands, as thin as our road is
  let floor = r.floor;
  if (!floor) { const canvas = r.doc.createElement('canvas'); floor = r.floor = { canvas, ctx: canvas.getContext('2d') }; }
  if (floor.canvas.width !== r.layer.width || floor.canvas.height !== r.layer.height) { floor.canvas.width = r.layer.width; floor.canvas.height = r.layer.height; }
  const f = floor.ctx, [x0, y0, w, h] = box;
  f.setTransform(1, 0, 0, 1, 0, 0); f.globalAlpha = 1; f.clearRect(x0, y0, w, h); r.base(f);
  f.fillStyle = css(solid);
  if (plain > 0) {
    const ends = roadSurface(vp, view.leftEdge, view.rightEdge, view.path, view.lanes);
    f.globalAlpha = plain; f.beginPath();
    ends.forEach(({ l }, i) => (i ? f.lineTo(l[0], l[1]) : f.moveTo(l[0], l[1])));
    for (let i = ends.length - 1; i >= 0; i--) f.lineTo(ends[i].r[0], ends[i].r[1]);
    f.closePath(); f.fill();
  }
  if (told > 0) for (let i = 0; i < cuts; i += 3) { f.globalAlpha = told * runs[i + 2]; f.beginPath(); lines.betweenRun(f, vp, (j) => -left.out[j], (j) => right.out[j], runs[i], runs[i + 1]); f.fill(); }
  for (const { near, far, alpha, inner } of sides) {
    f.globalAlpha = alpha; f.fillStyle = tailed(f, vp, near, far, solid);
    f.beginPath(); outline(f, vp, ground(near, far, EDGE_OUT_M)); f.fill();
    if (!inner || told >= 1) continue;
    f.globalAlpha = alpha * (1 - told); f.fillStyle = css(solid);
    f.beginPath(); outline(f, vp, [near.x[0], near.y[0], inner[0], inner[1], inner[2], inner[3], far.x[0], far.y[0]]); f.fill();
  }
  ctx.save();
  ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalCompositeOperation = 'destination-over'; ctx.globalAlpha = look.road[3];
  ctx.drawImage(floor.canvas, x0, y0, w, h, x0, y0, w, h);
  ctx.restore();
  // their kerbs and yellow lines: they fade with the distance together with the ground
  ctx.globalCompositeOperation = 'source-over';
  for (const [curve, alpha, there] of kerbs) {
    for (const [k0, k1, style] of pieces(ctx, vp, curve, [...look.kerb.slice(0, 3), 1], there)) {
      ctx.fillStyle = style;
      for (const [half, part] of shape.kerb) { ctx.globalAlpha = look.kerb[3] * part * alpha; ctx.beginPath(); thread(ctx, vp, curve, half, 0.5 * vp.scale * shape.least, k0, k1); ctx.fill(); }
    }
  }
  for (const { middle, line, alpha } of sides) {
    if (line < 0.01) continue;
    const yellow = look.line.yellow;
    ctx.fillStyle = tailed(ctx, vp, middle, middle, [...yellow.slice(0, 3), 1]); ctx.globalAlpha = yellow[3] * alpha * line;
    ctx.beginPath(); thread(ctx, vp, middle, shape.width.solid / 2, LINE_MIN_PX * vp.scale * shape.least); ctx.fill();
  }
  ctx.globalAlpha = 1;
}
