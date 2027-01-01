// Pretty mode's lines while only the model tells them and we may be changing lanes: they stay where they lie, by the rule FFSD mode and the
// external HUD's cluster have (lane_change.js), and the smoother draws them on from there. At any other time the model's own go through.
import { CommaTime, EgoClock } from './ffsd_clock.js';
import { ModelRoad, SteadyLines } from './ffsd_lines.js';
import { LaneChange } from './lane_change.js';
import { lateralAt, offRoad } from './pretty_model.js';

const LATE_S = 0.09, SPEED_LATE_S = 0.015, SURE_S = 1.5, MODEL_LIVE_S = 1.5, TO_M = 110;
/** Where a line of the model's is 10 m ahead, or where it ends before that. */
const tenAhead = ([xs, ys]) => lateralAt(xs.map((x, i) => [x, ys[i]]), 10);

export class LaneKeeper {
  constructor() { this.reset(); }
  reset() { this.time = new CommaTime(); this.clock = new EgoClock(); this.road = new SteadyLines(); this.model = new ModelRoad(); this.change = new LaneChange(); this.heard = { cs: 0, md: 0 }; this.t = null; this.sureAt = -99; this.kept = false; this.seen = []; }
  /** Once per drawn frame, before the smoother. input: prettyInput's; its lanes become the ones on the ground, and held says so. */
  update(input, st, t, types = null) {
    if (this.t !== null && (t < this.t || t - this.t > 1)) this.reset();
    this.t = t;
    const { time, clock, road, heard } = this, { told, md } = st, moved = told.cs.n !== heard.cs, live = md && t - st.rx.model < MODEL_LIVE_S, pictured = live && told.md.n !== heard.md;
    if (moved) { heard.cs = told.cs.n; time.hear(told.cs.made, told.cs.at); const at = time.ours(told.cs.made, told.cs.at - SPEED_LATE_S); clock.hearSpeed(at, st.cs.v, st.cs.a); clock.hearWheel(at, st.cs.sa); }
    if (pictured) {
      heard.md = told.md.n; time.hear(told.md.made, told.md.at); this.at = time.ours(md.eof, told.md.at - LATE_S);
      if (md.turn) clock.hearTurn(this.at, md.turn.rates, md.turn.times);
    }
    clock.advance(t);
    if (!live) { road.reset(); this.change.reset(); this.kept = false; return input; }
    if (pictured) {
      const pose = { ...clock.at(this.at), t: this.at }, seen = this.model.read(md, types, road.width || 3.4);
      this.seen = md.ll.map(tenAhead).filter((_, i) => this.model.lines[i]);      // (what it is not sure of is none)
      if (seen) seen.lines = seen.lines.filter((l) => !offRoad(input.leftEdge, input.rightEdge, tenAhead(md.ll[l.place + 1])));
      const was = this.kept; this.kept = road.keep(this.change, md, pose, { signal: +!!st.cs.rb - +!!st.cs.lb, speed: clock.v }, seen);
      if (this.kept && !was) for (const o of road.tracks) o.astray = NaN;
      if (this.kept) { if (!this.change.unseen) this.sureAt = t; road.width = road.wide; }
      else if (seen?.sure) { this.sureAt = t; if (!road.hear(seen, pose)) { road.reset(); road.hear(seen, pose); } road.width = road.wide; } else if (t - this.sureAt > SURE_S) road.reset();
    }
    if (this.kept) { input.held = true; input.lanes = this.lanes(input.leftEdge, input.rightEdge); }
    return input;
  }
  /** Where the model has the line o that lies at `side` metres to the right, 10 m ahead: where it has one near there, as far from it as when it had
   * one last, or as far aside as our own ones. */
  theirs(o, side) {
    const by = side + this.change.aside;
    let best = NaN, least = this.road.width / 2;
    for (const l of this.seen) { const off = Math.min(Math.abs(l - by), Math.abs(l - side)); if (off < least) { best = l; least = off; } }
    if (!Number.isFinite(best)) return Number.isFinite(o.astray) ? side + o.astray : by;
    o.astray = Number.isFinite(o.astray) ? o.astray + (best - side - o.astray) * 0.1 : best - side;      // (not what it was for a moment only)
    return best;
  }
  /** The lines as our car sees them now: [{ points: [[ahead, to the right], ...], style }]. None beyond the road's edges, where the lines lie and as
   * the model has them just then. */
  lanes(left, right) {
    const { road, clock: { x, y, cos: c, sin: s } } = this, out = [];
    for (const o of road.tracks) {
      if (!o.on || !(o.target > 0)) continue;
      const off = (o.place - 0.5) * road.width, points = [];
      for (let i = 0; i < road.total; i++) {
        const dx = road.bx[i] + road.nx[i] * off - x, dy = road.by[i] + road.ny[i] * off - y, on = dx * c - dy * s;
        if (points.length && on < points[points.length - 1][0] + 0.05) { if (on > 0) break; points.length = 0; }
        points.push([on, dx * s + dy * c]);
        if (on > TO_M) break;
      }
      const side = lateralAt(points, 10), there = this.theirs(o, side);
      if (points.length > 1 && !(offRoad(left, right, side) && offRoad(left, right, there))) out.push({ points, style: (o.next || o.looks.at(-1))?.style === 'solid' ? 'solid' : 'dashed' });
    }
    return out;
  }
}
