// FFSD mode's motion blur: what lies on the road is drawn as a camera would see it whose shutter is open for a moment. A dash becomes a
// brush stroke that is whole only in its middle and thins out toward both ends; it goes by without a flicker. Plain calculation.
import { smooth } from './pretty_model.js';

export const SHUTTER_S = 1 / 12;
const STILL_M = 0.9, MOST_M = 2.4, EDGE_M = 0.25, EDGE_SHARE = 0.6, EDGE_MOST_M = 1.2, HAIR = 0.35;
const TAIL_S = 1 / 24, TAIL_MOST_M = 1.5, TAIL_FROM = 6, TAIL_FULL = 16;

/** Metres from nothing to whole at either end of a dash, going so fast (m/s). */
export const dashSoft = (speed) => Math.min(MOST_M, Math.hypot(speed * SHUTTER_S, STILL_M));
/** The same where a crosswalk, an arrow or a stop line begins and ends, and where a line does. */
export const edgeSoft = (speed) => Math.min(EDGE_MOST_M, EDGE_M + EDGE_SHARE * Math.abs(speed) * SHUTTER_S);
/** The trail of a car that goes by, as fast as that from us (m/s): { long (m), alpha }. */
export const tailOf = (rush) => ({ long: Math.min(TAIL_MOST_M, Math.abs(rush) * TAIL_S), alpha: 0.25 * smooth(Math.abs(rush), TAIL_FROM, TAIL_FULL) });

/** Dashes of `length` metres, one every `period`, twice through a box of half `soft`: how much of one there is s metres after the beginning of one. */
export function dashAlpha(s, soft, length, period) {
  const h = soft / 2;
  // the paint up to there, and that added up once more
  const twice = (x) => { const n = Math.floor(x / period), r = x - n * period; return length * period * n * (n - 1) / 2 + n * length * (period - length / 2) + n * length * r + (r < length ? r * r / 2 : length * (r - length / 2)); };
  return Math.max(0, Math.min(1, (twice(s + h) - 2 * twice(s) + twice(s - h)) / (h * h)));
}
/** How wide a dash is there, as a share of its width. */
export const dashWide = (alpha) => HAIR + (1 - HAIR) * alpha;
/** The same two for a shader: float dashAlpha(s, soft), float dashWide(alpha). */
export const DASH_GLSL = (length, period) => {
  const f = (v) => v.toFixed(4);
  return `
float twice(float x) {
  float n = floor(x / ${f(period)}), r = x - n * ${f(period)};
  return ${f(length * period / 2)} * n * (n - 1.0) + n * ${f(length * (period - length / 2))} + n * ${f(length)} * r + (r < ${f(length)} ? 0.5 * r * r : ${f(length)} * (r - ${f(length / 2)}));
}
float dashAlpha(float s, float soft_) {
  float h = 0.5 * soft_;
  s = mod(s, ${f(period)});
  return clamp((twice(s + h) - 2.0 * twice(s) + twice(s - h)) / (h * h), 0.0, 1.0);
}
float dashWide(float a) { return ${f(HAIR)} + ${f(1 - HAIR)} * a; }
`;
};

/** An outline [x ahead, y to the right, ...] through a box `soft` metres long along the way we go, as strips along it: four times
 * put(x at the strip's left side, x at its right side, left, right, how much there is at either, whether the strip begins). */
export function sweep(pts, soft, put) {
  const n = pts.length >> 1, sides = [];
  for (let i = 0; i < n; i++) sides.push(pts[2 * i + 1]);
  sides.sort((a, b) => a - b);
  for (let i = 1; i < n; i++) {
    const y0 = sides[i - 1], y1 = sides[i], wide = y1 - y0;
    if (wide < 1e-3) continue;
    // where the outline is crossed a little inside of either side of the strip: the same edges on both
    const at = [];
    for (let a = 0, b = n - 1; a < n; b = a++) {
      const ya = pts[2 * a + 1], yb = pts[2 * b + 1];
      if (Math.min(ya, yb) > y0 + wide * 0.25 || Math.max(ya, yb) < y1 - wide * 0.25 || Math.abs(yb - ya) < 1e-6) continue;
      const x = (y) => pts[2 * a] + (pts[2 * b] - pts[2 * a]) * (y - ya) / (yb - ya), p = x(y0), q = x(y1);
      at.push([p, q, p + q]);
    }
    at.sort((a, b) => a[2] - b[2]);
    for (let k = 0; k + 1 < at.length; k += 2) {
      // (toward a tip it is whole until it is no longer than the shutter's way, and only then less and less)
      const [p0, q0] = at[k], [p1, q1] = at[k + 1], h = soft / 2, long0 = p1 - p0, long1 = q1 - q0, turn = (long0 - soft) * (long1 - soft) < 0 ? (soft - long0) / (long1 - long0) : 0;
      const side = (f) => { const a = p0 + (q0 - p0) * f, b = p1 + (q1 - p1) * f; return [a - h, Math.min(a + h, b - h), Math.max(a + h, b - h), b + h, Math.max(0, Math.min(1, (b - a) / soft)), y0 + wide * f]; };
      const cuts = turn > 0.02 && turn < 0.98 ? [0, turn, 1] : [0, 1];
      for (let c = 1; c < cuts.length; c++) { const l = side(cuts[c - 1]), r = side(cuts[c]); for (let n = 0; n < 4; n++) put(l[n], r[n], l[5], r[5], n % 3 ? l[4] : 0, n % 3 ? r[4] : 0, n === 0); }
    }
  }
}
