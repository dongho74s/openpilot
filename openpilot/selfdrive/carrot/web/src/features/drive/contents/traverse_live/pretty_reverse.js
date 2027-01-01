// Pretty mode while reversing: our car from above, front up, the way its rear will go at the steering wheel's angle and
// one line around its rear from the parking sensors (the external monitor's screen, cluster/hlv/cluster_reverse.py,
// whose numbers these are): faint and wide where nothing is near, bent in and coloured where something is. The nearest
// distance is under it. The sensors are on the low-speed CAN only: they come from the B1 board, sent by viz_can.py as
// "rearPark" { cm | null, zones: [4] }. Without them the car and its way are drawn alone. Display only.
import * as M from './pretty_model.js';

export const REAR_FRESH_S = 1, REVERSE_AFTER_S = 0.25;       // from P to D the lever only passes through R
const REVERSE_S = 0.4, FADE_S = 0.2, LINE_FOLLOW_S = 0.08, STEER_FOLLOW_S = 0.06, STEER_MOST = 620;
// metres: our Trailblazer's (rear overhang and steering ratio estimated, as on the monitor)
const CAR = { length: 4.41, half: 0.91, wheelbase: 2.64, overhang: 0.92, ratio: 16.3 };
// px of the monitor's drawing, x from the car's middle and y from its nose
export const BOX = { half: 216, high: 462 };
const CAR_LEN = 256, LINE_CY = CAR_LEN - 44, NEAR = [68, 58], FAR = [178, 160], VALUE_CY = 424;
const ZONES = [[3, 2], [1], [0]];                            // left to right; the car counts them from the right
const LEVEL_CM = [22, 45, 80, 130], CLEAR_CM = 200, REACH_POWER = 0.7;
const FROM = 176, TO = 4, ZONE_DEG = 57, ZONE_HOLD = 0.15, END_DEG = 22, POINTS = 44, SMOOTH = 3, LINE_W = 7;
const GLOW = [[58, 0.035], [46, 0.045], [34, 0.06], [24, 0.08], [15, 0.12]];
const GUIDE_M = 2.6, GUIDE_POINTS = 13, GUIDE = { dark: [140, 184, 255, 1], light: [47, 110, 214, 1] };
const TONES = [[30, [239, 68, 68, 1]], [45, [255, 159, 10, 1]], [80, [255, 196, 0, 1]], [125, null], [180, null], [CLEAR_CM, null, 60 / 255]];

const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v)), ease = (t) => t * t * (3 - 2 * t);
const toward = (at, to, step) => (at < to ? Math.min(to, at + step) : Math.max(to, at - step));
const follow = (at, to, dt, tau, snap) => { const next = at + (to - at) * (1 - Math.exp(-dt / tau)); return Math.abs(to - next) < snap ? to : next; };

/** One "rearPark" message, or null. */
export function readRear(d) {
  const cm = d?.cm;
  if (!d || !Array.isArray(d.zones) || d.zones.length !== 4 || !(cm === null || (Number.isFinite(cm) && cm >= 0 && cm < 1000))) return null;
  return { cm, zones: d.zones.map((z) => (z >= 1 && z <= 4 ? Math.floor(z) : 0)) };
}
/** How far out from the bumper a distance is drawn, 0..1. */
export const reach = (cm) => clamp(cm / CLEAR_CM, 0, 1) ** REACH_POWER;
/** Each zone's, left to right: the distance is the nearest object's, the others are drawn at the middle of their level. */
export function zoneReach(rear) {
  if (!rear) return ZONES.map(() => 1);
  const levels = ZONES.map((places) => places.map((i) => rear.zones[i]).filter(Boolean).reduce((a, b) => Math.min(a, b), 9));
  const nearest = Math.min(...levels);
  return levels.map((z) => reach(z > 4 ? CLEAR_CM : rear.cm !== null && z === nearest ? rear.cm : LEVEL_CM[z - 1]));
}
/** The colour of the line there; `plain`: where nothing is near. */
export function lineColor(at, plain) {
  const tone = ([, c, a = 1]) => c || [plain[0], plain[1], plain[2], a];
  if (at <= reach(TONES[0][0])) return tone(TONES[0]);
  for (let i = 1; i < TONES.length; i++) {
    const r0 = reach(TONES[i - 1][0]), r1 = reach(TONES[i][0]), a = tone(TONES[i - 1]), b = tone(TONES[i]);
    if (at <= r1) return a.map((v, k) => { const x = v + (b[k] - v) * (at - r0) / (r1 - r0); return k < 3 ? Math.round(x) : x; });
  }
  return tone(TONES[TONES.length - 1]);
}
const averaged = (v) => v.map((_, i) => { let s = 0; for (let k = i - SMOOTH; k <= i + SMOOTH; k++) s += v[clamp(k, 0, v.length - 1)]; return s / (2 * SMOOTH + 1); });
/** The line from left to right: [{ x, y, color }]. */
export function sensorLine(zones, plain) {
  const first = 90 + ZONE_DEG * (zones.length - 1) / 2, turns = Array.from({ length: POINTS + 1 }, (_, i) => FROM + (TO - FROM) * i / POINTS);
  const outs = turns.map((turn) => {
    const at = clamp((first - turn) / ZONE_DEG, 0, zones.length - 1), l = Math.min(Math.floor(at), zones.length - 2);
    return zones[l] + (zones[l + 1] - zones[l]) * ease(clamp((at - l - ZONE_HOLD) / (1 - 2 * ZONE_HOLD), 0, 1));
  });
  const smooth = averaged(averaged(outs));
  return turns.map((turn, i) => {
    const c = Math.cos(turn * Math.PI / 180), s = Math.sin(turn * Math.PI / 180), color = lineColor(Math.min(outs[i], smooth[i]), plain);
    const end = ease(clamp(Math.min((FROM - turn) / END_DEG, (turn - TO) / END_DEG), 0, 1));
    return { x: (NEAR[0] + (FAR[0] - NEAR[0]) * smooth[i]) * c, y: LINE_CY + (NEAR[1] + (FAR[1] - NEAR[1]) * smooth[i]) * s, color: [color[0], color[1], color[2], color[3] * end] };
  });
}
/** The paths of the rear bumper's left and right corner over the next metres with the wheel held at `deg` (left +). */
export function guideLines(deg) {
  const k = CAR_LEN / CAR.length, axle = CAR_LEN - CAR.overhang * k, curve = Math.tan(deg / CAR.ratio * Math.PI / 180) / CAR.wheelbase;
  return [1, -1].map((side) => Array.from({ length: GUIDE_POINTS + 1 }, (_, i) => {
    const s = GUIDE_M * i / GUIDE_POINTS, yaw = -curve * s, straight = Math.abs(curve) < 1e-5;      // backwards with the wheel to the left the nose swings right
    const back = straight ? s : -Math.sin(yaw) / curve, left = straight ? 0 : (1 - Math.cos(yaw)) / curve, px = -CAR.overhang, py = side * CAR.half;
    return [-(left + px * Math.sin(yaw) + py * Math.cos(yaw)) * k, axle - (-back + px * Math.cos(yaw) - py * Math.sin(yaw)) * k];
  }));
}

/** When the screen is there and what it says; update() once a drawn frame. */
export class ReverseMotion {
  constructor() { this.last = null; this.progress = 0; this.since = null; this.rear = null; this.rearAlpha = 0; this.zones = zoneReach(null); this.steer = null; }
  /** now: { gear, rear (readRear's, null: none or too old), steer (degrees, left +, null: not known) } */
  update({ gear, rear = null, steer = null }, t) {
    const dt = this.last === null ? 0 : clamp(t - this.last, 0, 0.1); this.last = t;
    if (gear !== 'R') this.since = null; else if (this.since === null) this.since = t;
    const shown = this.since !== null && t - this.since >= REVERSE_AFTER_S;
    this.progress = toward(this.progress, shown ? 1 : 0, dt / REVERSE_S);
    if (rear) this.rear = rear;
    this.rearAlpha = toward(this.rearAlpha, rear ? 1 : 0, dt / FADE_S);
    if (this.rearAlpha <= 0) this.rear = null;
    const to = zoneReach(this.rear);
    this.zones = this.zones.map((z, i) => follow(z, to[i], dt, LINE_FOLLOW_S, 0.002));
    if (Number.isFinite(steer)) { const deg = clamp(steer, -STEER_MOST, STEER_MOST); this.steer = this.steer === null ? deg : follow(this.steer, deg, dt, STEER_FOLLOW_S, 0.2); } else this.steer = null;
    return this.progress > 0 ? { driving: 1 - ease(Math.min(1, this.progress / 0.55)), alpha: ease(Math.max(0, (this.progress - 0.35) / 0.65)),
      rear: this.rear, rearAlpha: this.rearAlpha, zones: this.zones, steer: this.steer } : null;
  }
}

/** Where it is on this screen: the car's nose, and how large one px of the drawing is. */
export function reverseBox(L) {
  // clear of the words at the top and the bottom of it
  const S = L.scene, [over, under] = L.kind === 'wide' ? [62, 82] : L.kind === 'row' ? [76, 10] : [14, 10], top = S.y + over, bottom = S.y + S.h - under;
  const k = Math.min((bottom - top) / BOX.high, S.w * 0.94 / (2 * BOX.half));
  return { cx: S.cx, top: top + (bottom - top - BOX.high * k) / 2, k };
}

/** rv: ReverseMotion's; image: the car from above, or null while it loads; r: the PrettyRenderer. */
export function drawReverse(r, rv, view, pal, image) {
  const { ctx, p } = r, a = rv.alpha, { cx, top, k } = reverseBox(r.layout), plain = pal.dark ? [255, 255, 255] : pal.fg;
  if (!(a > 0)) return;
  ctx.save(); ctx.translate(cx, top); ctx.scale(k, k);
  ctx.globalAlpha = a;
  p.ellipseGradient(0, 220, 300, 270, M.css(pal.road, 0.95), M.css(pal.road, 0));
  if (rv.steer !== null) {
    const [left, right] = guideLines(rv.steer), tone = pal.dark ? GUIDE.dark : GUIDE.light, fade = ctx.createLinearGradient(0, CAR_LEN, 0, Math.max(left[GUIDE_POINTS][1], right[GUIDE_POINTS][1], CAR_LEN + 40));
    fade.addColorStop(0, M.css(tone)); fade.addColorStop(1, M.css(tone, 0));
    ctx.fillStyle = ctx.strokeStyle = fade; ctx.lineWidth = 3; ctx.lineCap = ctx.lineJoin = 'round';
    ctx.globalAlpha = a * 0.13; ctx.beginPath();
    [...left, ...[...right].reverse()].forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.fill();
    ctx.globalAlpha = a * 0.75;
    for (const line of [left, right]) { ctx.beginPath(); line.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.stroke(); }
    ctx.globalAlpha = a;
  }
  (view.bsm || []).forEach((on, i) => { if (on > 0.01) { const x = i ? 50 : -50; ctx.save(); ctx.beginPath(); ctx.rect(i ? x : x - 160, 40, 160, 260); ctx.clip(); p.ellipseGradient(x, 170, 150, 118, M.css(pal.bsm, 0.75 * on), M.css(pal.bsm, 0)); ctx.restore(); } });
  const w = 2 * CAR.half * CAR_LEN / CAR.length;
  if (image) { const wide = CAR_LEN * (image.naturalWidth || image.width) / (image.naturalHeight || image.height); ctx.drawImage(image, -wide / 2, 0, wide, CAR_LEN); }
  else p.rounded(-w / 2, 0, w, CAR_LEN, w * 0.3, M.css(pal.ego));
  if (rv.rear && rv.rearAlpha > 0) {
    ctx.globalAlpha = a * rv.rearAlpha;
    const line = sensorLine(rv.zones, plain);
    ctx.lineCap = 'butt';
    const ends = ctx.createLinearGradient(line[0].x, 0, line[line.length - 1].x, 0), from = line[0].x, span = line[line.length - 1].x - from;
    line.forEach((o) => ends.addColorStop(clamp((o.x - from) / span, 0, 1), M.css(o.color)));
    ctx.strokeStyle = ends; ctx.lineJoin = 'round'; ctx.beginPath(); line.forEach((o, i) => (i ? ctx.lineTo(o.x, o.y) : ctx.moveTo(o.x, o.y)));
    for (const [wide, much] of GLOW) { ctx.lineWidth = wide; ctx.globalAlpha = a * rv.rearAlpha * much; ctx.stroke(); }      // the light around it, then the line itself
    ctx.lineWidth = LINE_W; ctx.globalAlpha = a * rv.rearAlpha; ctx.stroke();
    if (rv.rear.cm !== null) {
      const c = lineColor(reach(Math.min(180, rv.rear.cm)), plain);
      p.runs([[String(Math.round(rv.rear.cm)), 70, [c[0], c[1], c[2], 1], 'semibold'], ['cm', 32, [c[0], c[1], c[2], 1], 'medium']], 0, VALUE_CY, 'center', 8);
    }
  }
  ctx.restore();
  ctx.save(); ctx.globalAlpha = a;
  const at = (x, y) => [cx + x * k, top + y * k];
  r.drawSignals(view, pal, { left: at(-118, 60), right: at(118, 60), hazard: at(0, 128), r: Math.max(14, 24 * k) });
  ctx.restore();
}
