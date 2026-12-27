// What FFSD mode shows besides pretty mode's data, all of it from messages that come anyway: the way to go (the navigation's own
// points), how much of it is done, its traffic, and the words.

// ---------- words ----------
/** Every word on the screen: its translation key (js/translations) and what is written without one. */
export const FFSD_WORDS = Object.freeze({
  both: ['traverse_ffsd_state_both', 'Auto steer · Gap hold'], steer: ['traverse_ffsd_state_steer', 'Auto steer'],
  hold: ['traverse_ffsd_state_hold', 'Gap hold'], manual: ['traverse_ffsd_state_manual', 'Manual driving'],
  set: ['traverse_ffsd_set', 'Set {speed}'], gap: ['traverse_ffsd_gap', 'Gap {level}'],
  drive: ['traverse_ffsd_this_drive', 'This drive'], share: ['traverse_ffsd_auto_share', 'Assisted {percent}%'],
  arrival: ['traverse_ffsd_arrival', 'arrival'], hours: ['traverse_ffsd_hours', 'h'], minutes: ['traverse_ffsd_minutes', 'min'],
  turn1: ['traverse_ffsd_turn_left', 'Turn left'], turn2: ['traverse_ffsd_turn_right', 'Turn right'],
  turn3: ['traverse_ffsd_keep_left', 'Keep left'], turn4: ['traverse_ffsd_keep_right', 'Keep right'],
  turn5: ['traverse_ffsd_roundabout', 'Roundabout'], turn7: ['traverse_ffsd_uturn', 'U-turn'],
  autoView: ['traverse_ffsd_auto_view', 'Auto view'], turn8: ['traverse_ffsd_arrive', 'Destination'], straight: ['traverse_ffsd_straight', 'Straight on'],
});
/** say(name, values): that word in the page's language. */
export function ffsdWords(target) {
  return (name, values = {}) => {
    const [key, plain] = FFSD_WORDS[name];
    let text = '';
    try { text = target?.getUIText?.(key, plain); } catch (_) { /* the page's texts are not there */ }
    return String(text || plain).replace(/\{(\w+)\}/g, (all, k) => (k in values ? String(values[k]) : all));
  };
}
export const stateWord = (long, lat) => (long && lat ? 'both' : lat ? 'steer' : long ? 'hold' : 'manual');
export const turnWord = (info) => (`turn${info}` in FFSD_WORDS ? `turn${info}` : 'straight');
/** Seconds as [[value, unit], ...]: [['1', 'h'], ['23', 'min']]. */
export function timeParts(seconds, say) {
  const minutes = Math.floor(Math.max(0, Number(seconds) || 0) / 60 + 0.5), hours = Math.floor(minutes / 60);
  return hours ? [[String(hours), say('hours')], [String(minutes % 60), say('minutes')]] : [[String(minutes), say('minutes')]];
}

// ---------- how much of the way is done, and its traffic ----------
const LEVELS = { G: 'free', O: 'slow', R: 'jam', U: 'unknown' };
/** The route's traffic as carrotMan has it, read as the external HUD does (cluster_layout2 route_traffic_from_carrot_man):
 * [{ from, to: metres to go to the destination, level }], or null when there is none or it does not hold together. Its total is
 * mostly what was left when the phone sent it, not the whole way: only the metres to go say where a section is. */
export function routeTraffic(cm) {
  const total = Number(cm?.routeTrafficTotalMeters) || 0, sections = [];
  let before = 0;
  for (const item of cm?.routeTrafficSegments || []) {
    const end = Number(item?.endM) || 0, level = LEVELS[item?.status];
    if (!(before < end && end <= total) || !level) return null;
    sections.push({ from: total - before, to: total - end, level });
    before = end;
  }
  return total > 0 && sections.some((s) => s.level !== 'unknown') ? sections : null;
}
const WAY_FORGOTTEN_S = 60, LONGER_M = 1500, NEARER_M = 500, FASTEST_MPS = 45;
/** The whole way's length: the navigation's own where it tells, else what was left when it was first seen here. */
export class WayDone {
  constructor() { this.first = 0; this.last = 0; this.whole = 0; this.t = this.moved = -1e9; }
  /** left: metres to go; whole: the whole way if known. Returns the share done, 0..1. */
  update(left, whole, t) {
    if (!(left > 0)) return 0;
    // much further than before, or nearer than we can have driven (a tunnel holds the number for a while): another destination
    const more = left - this.last;
    if (t - this.t > WAY_FORGOTTEN_S || left > this.first || more > Math.max(LONGER_M, this.first * 0.3) || -more > NEARER_M + FASTEST_MPS * (t - this.moved)) this.first = left;
    if (more) this.moved = t;
    this.last = left; this.t = t;
    this.whole = Math.max(this.first, Number(whole) || 0);
    return this.at(left);
  }
  /** Where on the line, 0..1, that many metres to go are. */
  at(left) { return this.whole > 0 ? Math.max(0, Math.min(1, 1 - left / this.whole)) : 0; }
}

// ---------- the way ahead as a line ----------
const EARTH_M = 6371008.8, RAD = Math.PI / 180, POSE_EASE_S = 0.35, POSE_JUMP_M = 60, SEEK_M = 400, OFF_WAY_M = 250, BEHIND_M = 60;
const turnTo = (from, to) => from + ((to - from + 540) % 360 - 180);
/** The navigation's route seen from our car, our heading up: [[right, ahead], ...] in metres, some way behind us to `ahead` metres on.
 * A position comes once a second: in between it is driven on with our own speed, and a new one is reached gently. */
export class WayAhead {
  constructor() { this.message = null; this.pose = null; }
  read(cn) {
    const car = cn?.connected ? cn.vehicle : null, points = cn?.route?.present ? cn.route.polyline : null;
    if (!(points?.length > 1) || !car || !Number.isFinite(car.latitude) || !Number.isFinite(car.longitude) || !(Math.abs(car.latitude) + Math.abs(car.longitude) > 0)) return false;
    const first = points[0], last = points[points.length - 1];
    const same = this.first && first.latitude === this.first.latitude && first.longitude === this.first.longitude
      && last.latitude === this.last.latitude && last.longitude === this.last.longitude && points.length === this.line.length;
    if (!same) {      // the way is kept in metres from its own beginning
      this.first = first; this.last = last;
      const k = RAD * EARTH_M, c = Math.cos(first.latitude * RAD);
      this.metres = (p) => [(p.longitude - first.longitude) * k * c, (p.latitude - first.latitude) * k];
      this.line = points.map(this.metres);
      this.pose = null; this.at = null;
    }
    const [e, n] = this.metres(car);
    this.target = { e, n, h: Number(car.headingDeg) || 0 };
    return true;
  }
  update(cn, speed, t, ahead = 1000) {
    if (!cn) { this.message = null; this.pose = null; this.first = null; return null; }
    if (cn !== this.message) { this.message = cn; this.known = this.read(cn); }
    if (!this.known) return null;
    const dt = Math.max(0, Math.min(0.5, t - (this.t ?? t))), go = Math.max(0, speed || 0) * dt, to = this.target;
    this.t = t;
    to.e += Math.sin(to.h * RAD) * go; to.n += Math.cos(to.h * RAD) * go;
    let p = this.pose;
    if (!p || Math.hypot(to.e - p.e, to.n - p.n) > POSE_JUMP_M) p = this.pose = { ...to };
    else {
      const a = 1 - Math.exp(-dt / POSE_EASE_S);
      p.e += (to.e - p.e) * a; p.n += (to.n - p.n) * a; p.h += (turnTo(p.h, to.h) - p.h) * a;
    }
    // from the stretch we are on; looked for around the last one first, so that a way crossing itself does not jump
    let at = this.at === null ? null : this.near(p, this.at);
    if (at === null) at = this.near(p);
    if (at === null) return null;
    this.at = at;
    const sin = Math.sin(p.h * RAD), cos = Math.cos(p.h * RAD), out = [];
    const put = ([e, n], last = false) => { const x = e - p.e, y = n - p.n; out[last ? 'push' : 'unshift']([x * cos - y * sin, x * sin + y * cos]); };
    const away = (q) => Math.hypot(q[0] - p.e, q[1] - p.n), step = (i) => Math.hypot(this.line[i + 1][0] - this.line[i][0], this.line[i + 1][1] - this.line[i][1]);
    for (let i = at + 1, far = away(this.line[i]); i < this.line.length; i++) {
      put(this.line[i], true);
      if (far > ahead || i + 1 >= this.line.length) break;
      far += step(i);
    }
    for (let i = at, back = away(this.line[i]); i >= 0; i--) {
      put(this.line[i]);
      if (back > BEHIND_M || !i) break;
      back += step(i - 1);
    }
    return out;
  }
  /** The stretch (the index of its first point) nearest to p, within SEEK_M of the way on either side of `from` (all of it without
   * one); null: we are not on the way. */
  near(p, from = null) {
    let best = null, d2 = Infinity;
    const count = this.line.length - 1;
    const look = (i) => {      // returns its length
      const [ax, ay] = this.line[i], dx = this.line[i + 1][0] - ax, dy = this.line[i + 1][1] - ay, l2 = dx * dx + dy * dy;
      const u = l2 > 0 ? Math.max(0, Math.min(1, ((p.e - ax) * dx + (p.n - ay) * dy) / l2)) : 0;
      const d = (ax + dx * u - p.e) ** 2 + (ay + dy * u - p.n) ** 2;
      if (d < d2) { d2 = d; best = i; }
      return Math.sqrt(l2);
    };
    if (from === null) for (let i = 0; i < count; i++) look(i);
    else for (const step of [1, -1]) for (let i = Math.min(from, count - 1), far = 0; i >= 0 && i < count && far < SEEK_M; i += step) far += look(i);
    return d2 < OFF_WAY_M ** 2 ? best : null;
  }
}

const SPEED_STALE_S = 1.5;
/** For each frame: what FFSD mode adds to pretty mode's data. cn: the network navigation in use (pretty_view.js networkNavi). */
export function ffsdFeeds(target) {
  const say = ffsdWords(target), done = new WayDone(), way = new WayAhead();
  return ({ st, input, cn, live, t }) => {
    const g = input.guidance, network = g?.source === 'carrotnavi', known = live && t - st.rx.raw < SPEED_STALE_S;
    const sections = g?.goalDistance > 0 && !network ? routeTraffic(st.cm) : null;
    const share = g ? done.update(g.goalDistance, network ? cn?.route?.totalDistanceM : sections?.[0].from, t) : 0;
    const traffic = sections && sections.map((s) => ({ from: done.at(s.from), to: done.at(s.to), level: s.level }));
    return { say, live, ...(known ? {} : { speedKph: null, gear: '', cruiseKph: null, gap: 0 }), traffic, done: share, route: way.update(cn, known ? st.cs.v : 0, t) };
  };
}
