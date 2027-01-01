// Where a lane begins or ends beside ours (both modes; the external HUD's clusters have the same rule): a line that is only there from so far
// ahead or up to there, and one that runs over into another place (roadMarks' lines: begin, end, bends). All of it lies on the ground, by
// metres along the road, and how far aside in lanes, so that it meets the line of the place it comes from. Plain calculation.
import { settle } from './ffsd_clock.js';
import { smooth } from './pretty_model.js';

const ENDLESS_M = 900, PLACE_MOST = 1000, ASIDE_MOST_M = 60;
const ROUND_M = 1.25, SHORT_M = 4, FADE_M = 1;           // its corners are so round to either side; it goes over in no less than this; its ends are that soft
const JUMP_M = 6, JUMP_LANES = 0.4, GLIDE = 4, GLIDE_MOST = 8;      // told further away than this it is another shape, which comes over the old one; nearer it glides there, no faster than so many m/s
export const BENDS_MOST = 8;

/** { from, to: metres ahead, bends: [[x0, x1, y0, y1], ...] } of one line of a message's; null: it is all along in its place, as it is when
 * what is said there cannot be. */
export function laneEnds({ begin = 0, end = 0, bends = null } = {}) {
  if (bends !== null && typeof bends !== 'object') return null;
  const list = Array.from(bends || []), all = !begin && !end;
  if ((all && !list.length) || list.length % 4 || list.length > 4 * BENDS_MOST || ![begin, end, ...list].every((v) => Number.isFinite(v) && Math.abs(v) <= PLACE_MOST) || !(all || begin < end)) return null;
  const out = { from: all || begin <= -ENDLESS_M ? -Infinity : begin, to: all || end >= ENDLESS_M ? Infinity : end, bends: [] };
  for (let i = 0; i < list.length; i += 4) {
    const [x0, x1, y0, y1] = list.slice(i, i + 4);
    if (x0 > x1 || (i && x0 < list[i - 3]) || Math.max(Math.abs(y0), Math.abs(y1)) > ASIDE_MOST_M) return null;
    out.bends.push([x0, x1, y0, y1]);
  }
  return out.bends.length || out.from > -Infinity || out.to < Infinity ? out : null;
}
/** The same on the ground: along(x): metres along the road of what is x metres ahead; wide: metres to a lane. */
export const grounded = (ends, along, wide) => ends && { from: Number.isFinite(ends.from) ? along(ends.from) : ends.from, to: Number.isFinite(ends.to) ? along(ends.to) : ends.to,
  bends: ends.bends.map(([x0, x1, y0, y1]) => [along(x0), along(x1), y0 / wide, y1 / wide]) };

/** How far a round corner has gone aside d metres past its middle, from level to one metre for each metre; and how steep it is there. */
const round = (d) => (d <= -ROUND_M ? 0 : d >= ROUND_M ? d : (d + ROUND_M) ** 2 / (4 * ROUND_M)), turned = (d) => Math.max(0, Math.min(1, (d + ROUND_M) / (2 * ROUND_M)));

/** What one line has of that, gliding to where it was told last. */
export class LaneEnds {
  constructor(told) { this.to = LaneEnds.flat(told); this.at = this.to.slice(); this.left = new Float64Array(this.to.length); this.going = new Float64Array(this.to.length); }
  /** from, to, then x0, x1, y0, y1 of every bend. */
  static flat({ from, to, bends }) { return Float64Array.from([from, to, ...bends.flat()]); }
  /** Whether it is this shape, only told a little better. */
  like(told) {
    const now = this.to, next = told && LaneEnds.flat(told);
    return !!next && next.length === now.length && next.every((v, i) => v === now[i] || Math.abs(v - now[i]) < (i > 1 && (i - 2) % 4 > 1 ? JUMP_LANES : JUMP_M));
  }
  hear(told) { this.to = LaneEnds.flat(told); }
  step(dt) {
    const { at, to, left, going } = this;
    for (let i = 0; i < to.length; i++) if (at[i] !== to[i]) { left[i] = at[i] - to[i]; settle(left, going, i, GLIDE, dt, GLIDE_MOST); at[i] = to[i] + left[i]; }
  }
  /** Lanes to the right of its place, `mark` metres along the road; slope: how fast that changes there (lanes to a metre). */
  aside(mark) { return this.sum(mark, round, this.at.length > 2 ? this.at[4] : 0); }
  slope(mark) { return this.sum(mark, turned, 0); }
  sum(mark, curve, value) {
    const { at } = this;
    for (let i = 2; i < at.length; i += 4) {
      const long = Math.max(SHORT_M, at[i + 1] - at[i]), a = (at[i] + at[i + 1] - long) / 2;
      value += (at[i + 3] - at[i + 2]) * (curve(mark - a) - curve(mark - a - long)) / long;
    }
    return value;
  }
  /** How much of it is there; soft: metres it takes to come and to go. */
  part(mark, soft = FADE_M) { const [from, to] = this.at, wide = Math.max(FADE_M, soft); return (from > -Infinity ? smooth(mark, from, from + wide) : 1) * (to < Infinity ? 1 - smooth(mark, to - wide, to) : 1); }
  /** Whether it begins or ends anywhere. */
  get cut() { return this.at[0] > -Infinity || this.at[1] < Infinity; }
  /** The places where it has to be looked at closely to be drawn. */
  corners(soft = FADE_M) {
    const { at } = this, wide = Math.max(FADE_M, soft), out = [];
    for (const f of [0, 0.25, 0.5, 0.75, 1]) { if (at[0] > -Infinity) out.push(at[0] + f * wide); if (at[1] < Infinity) out.push(at[1] - f * wide); }
    for (let i = 2; i < at.length; i += 4) {
      const long = Math.max(SHORT_M, at[i + 1] - at[i]), a = (at[i] + at[i + 1] - long) / 2;
      for (const f of [-1, -0.5, 0, 0.5, 1]) out.push(a + f * ROUND_M, a + long + f * ROUND_M);
    }
    return out;
  }
}
/** Whether a line told so goes on as it is (null: all along in its place). */
export const sameEnds = (now, told) => (now ? now.like(told) : !told);

/** The line itself through the places of S (SteadyLines.stations): off metres beside the middle, `wide` metres to a lane. */
export function alongEnds({ m, x, y, s, c, mark }, off, ends, wide) {
  const out = { m, x: new Float64Array(m), y: new Float64Array(m), s: new Float64Array(m), c: new Float64Array(m) };
  for (let k = 0; k < m; k++) {
    const d = off + ends.aside(mark[k]) * wide, turn = Math.atan(ends.slope(mark[k]) * wide), a = Math.sin(turn), b = Math.cos(turn);
    out.x[k] = x[k] - s[k] * d; out.y[k] = y[k] + c[k] * d; out.s[k] = s[k] * b + c[k] * a; out.c[k] = c[k] * b - s[k] * a;
  }
  return out;
}
