// Pretty mode (이쁘니 모드): the external HUD's layout 2 drawn by the viewing device. Pure geometry, smoothing and text,
// ported from openpilot/selfdrive/carrot/cluster/cluster_layout2.py (2026-11-30); keep the two in step, except the road
// picture: since 2026-12-28 it is the one of cluster_road.py (camera, widths, fades, colours), by day in light colours.
//
// Units follow the HUD: lateral metres right-positive, forward metres from the comma camera. The web's live state
// keeps y left-positive (state.js), so callers negate y before it gets here. Screen positions are design pixels of the
// scene viewport (see sceneViewport): the HUD's own panel is the 880 x 480 viewport at x 520.

// ---------- palettes ----------
const rgba = (hex, a = 1) => [(hex >> 16) & 255, (hex >> 8) & 255, hex & 255, a];
export const DARK = Object.freeze({
  dark: true,
  bg0: rgba(0x07090D), bg1: rgba(0x0D1219), fg: rgba(0xF3F6F9), fg2: rgba(0x97A2B0), fg3: rgba(0x5B6575),
  line: rgba(0xFFFFFF, 0.07), card: rgba(0xFFFFFF, 0.035), cardLine: rgba(0xFFFFFF, 0.08), pill: rgba(0x07090D, 0.86),
  accent: rgba(0x36D7BF), accentSoft: rgba(0x7CF0DD), lead: rgba(0x58A8FF), warn: rgba(0xFFB547), bsm: rgba(0xFF9858),
  red: rgba(0xFF4D4F), road: rgba(0x141B25), lane: rgba(0xC4D0DE, 0.62), car: rgba(0x5F6B7B), carTop: rgba(0x2A323D),
  ego: rgba(0xE9EEF3), egoTop: rgba(0x9AA6B3), shadowAlpha: 0.55, alertBg: rgba(0x111821, 0.94), alertIconText: rgba(0x07090D),
  signal: rgba(0x2BD66F),   // the turn-signal tell-tale's green (the external HUD's GREEN, a little brighter)
  // the road picture at night: cluster_road.py's own colours
  scene: Object.freeze({
    road: rgba(0x101114, 0.55), edge: rgba(0x807262, 0.42), kerb: rgba(0xA89E92, 0.5), beam: [255, 247, 232],
    line: { white: rgba(0xEEE8DE, 0.95), yellow: rgba(0xEEAC28, 0.95), blue: rgba(0x468CFF, 0.95) },
    mark: { white: rgba(0xEEE8DE, 0.92), yellow: rgba(0xEEAC28, 0.92), blue: rgba(0x468CFF, 0.92) },
    path: rgba(0x1470FF), pathFar: rgba(0x1A68EC), car: [190, 179, 164, 0], lead: [232, 222, 208, 0], shadow: 0.75,
    post: { red: rgba(0xE24824), band: rgba(0xFFFCF4), grey: rgba(0x8E8A84), shadow: 0.75 },
    strip: { back: rgba(0x06090F, 0.75), field: rgba(0x626872), words: rgba(0xE2E5EA) },
  }),
});
export const LIGHT = Object.freeze({
  dark: false,
  bg0: rgba(0xE9EDF2), bg1: rgba(0xF8F9FB), fg: rgba(0x0E141B), fg2: rgba(0x5D6876), fg3: rgba(0x9AA3AF),
  line: rgba(0x0A141E, 0.08), card: rgba(0xFFFFFF, 0.72), cardLine: rgba(0x0A141E, 0.08), pill: rgba(0xE9EDF2, 0.9),
  accent: rgba(0x10A892), accentSoft: rgba(0x7CF0DD), lead: rgba(0x2F7FE6), warn: rgba(0xE08A00), bsm: rgba(0xE8711E),
  red: rgba(0xE5383B), road: rgba(0xD9DEE5), lane: rgba(0x465262, 0.55), car: rgba(0x9AA4B1), carTop: rgba(0xC9D0D8),
  ego: rgba(0xFFFFFF), egoTop: rgba(0xB8C2CD), shadowAlpha: 0.2, alertBg: rgba(0xFFFFFF, 0.95), alertIconText: rgba(0xFFFFFF),
  signal: rgba(0x12A656),
  // by day: the same picture in light colours
  scene: Object.freeze({
    road: rgba(0xFFFFFF, 0.72), edge: rgba(0x868C96, 0.5), kerb: rgba(0x868C96, 0.5), beam: null,
    line: { white: rgba(0x8F97A3, 0.95), yellow: rgba(0xE29C0C, 0.95), blue: rgba(0x2F74F0, 0.95) },
    mark: { white: rgba(0x9CA3AE, 0.92), yellow: rgba(0xE29C0C, 0.92), blue: rgba(0x2F74F0, 0.92) },
    path: rgba(0x1F86F2), pathFar: rgba(0x2C8FF0), car: [226, 229, 234, 0.3], lead: [164, 170, 179, 0.08], shadow: 0.34,
    post: { red: rgba(0xE8502A), band: rgba(0xFFFFFF), grey: rgba(0xA7ABB0), shadow: 0.34 },
    strip: { back: rgba(0xFFFFFF, 0.8), field: rgba(0xC0C6CF), words: rgba(0x0E141B) },
  }),
});
export const palette = (dark) => (dark ? DARK : LIGHT);
export function css(c, alpha = 1) {
  const a = Math.max(0, Math.min(1, c[3] * alpha));
  return `rgba(${c[0]},${c[1]},${c[2]},${Math.round(a * 1000) / 1000})`;
}

// ---------- scene projection ----------
// The external HUD's drawn road (cluster_road.py): true perspective from 7 m over the road and 13.2 m behind our rear
// bumper. Distances ahead (`forward`) count from the camera in the car, `depth` from the eye.
export const EYE_M = 7;
export const EGO_DEPTH = 13.2;             // our rear bumper
export const REAR_M = -3.2, FRONT_M = 2;   // our bumpers from the camera in the car
export const Z_NEAR = EGO_DEPTH - REAR_M;
const HUD = { horizon: 112, ego: 370, h: 480, half: 356, fade: 118 };      // on its 480 px high panel
const HUD_FOCAL = (HUD.ego - HUD.horizon) * EGO_DEPTH / EYE_M;
export const ROAD_NEAR_M = -13;            // the road goes on behind our car, past the bottom of any picture
export const SCENE_FAR_M = 130;
export const FADE_FROM_M = 26;             // bright up to here, then softly gone toward the horizon
export const PATH_NEAR_M = 1.2;            // under our bonnet
export const PATH_MIN_END_M = 9;           // the path ends where the model means to be, or under the car we follow
export const PATH_FAR_M = 95;
export const PATH_HALF_WIDTH_M = 0.86;
export const CAR_WIDTH_M = 1.86;
export const CAR_HEIGHT_M = 1.44;
export const CAR_SCALE = 0.95, EGO_SCALE = 0.92;     // drawn at this share of their true size
export const LANE_DASH_PERIOD_M = 8.0;     // every dashed line alike: 3 m of paint, 5 m of gap
export const LANE_DASH_LENGTH_M = 3.0;
export const LINE_WIDTH_M = 0.11;
const LINE_MIN_PX = 1.15;                  // (of the HUD's) a far line does not get thinner, only fainter
export const FALLBACK_ROAD_HALF_WIDTH_M = 5.4;
export const EDGE_OUT_M = 0.42;            // the road goes on a little past its last line
export const KERB_PARTS = [[0.11, 0.4], [0.05, 0.65]];     // the kerb where the road ends, a soft thin line: [half its width (m), part of its strength]
export const OPEN_SIDE_M = 3;              // where its end is not known it is gone after this much more

/** The camera for any viewport. `scale`: design pixels to one of the HUD's. sky: how much of the HUD's 112 px over the
 * horizon to keep. The picture is as high as the viewport; a narrow one is cropped at its sides, and an upright one shows
 * more road behind our car. [left, right]: what is shown of the road, `fade` px at either side of it melting away. */
export function sceneViewport(x, y, w, h, sky = 62) {
  const high = HUD.h - HUD.horizon + sky, scale = Math.min(h / high, w / 445), extra = h - high * scale;
  const cx = x + w / 2, half = Math.min(w / 2, HUD.half * scale);
  return { x, y, w, h, cx, horizon: y + sky * scale + extra * 0.5, focal: HUD_FOCAL * scale, camH: EYE_M, scale,
    left: cx - half, right: cx + half, fade: HUD.fade / HUD.half * half };
}

const clamp01 = (v) => Math.max(0, Math.min(1, v));
export const smooth = (v, lo, hi) => { const t = clamp01((v - lo) / (hi - lo)); return t * t * (3 - 2 * t); };
export const sceneDepth = (forward) => Z_NEAR + forward;
/** How far ahead of the camera a road user's near end is drawn; forward is measured from our front bumper. In the next lane
 * a car the blind spot radar puts beside us goes on back to beside our rear end. */
export function carPlace(forward, lateral) {
  const straight = forward + FRONT_M;
  if (forward >= 7) return straight;
  const beside = forward <= 0.5 ? REAR_M - 5.2 * (1 - clamp01((forward + 4.5) / 5)) : REAR_M + (7 + FRONT_M - REAR_M) * (forward - 0.5) / 6.5;
  return straight + (beside - straight) * smooth(Math.abs(lateral), 1.7, 2.6);
}
export const carDepth = (forward, lateral) => sceneDepth(carPlace(forward, lateral));
export const projectDepth = (vp, lateral, depth) => [vp.cx + vp.focal * lateral / depth, vp.horizon + vp.focal * vp.camH / depth];
export const project = (vp, lateral, forward) => projectDepth(vp, lateral, sceneDepth(forward));
export const sideFade = (vp, x) => smooth(Math.min(x - vp.left, vp.right - x), 0, vp.fade);
/** Bright near the car, softly gone towards the horizon. */
export const farFade = (forward) => (1 - clamp01((forward - FADE_FROM_M) / (SCENE_FAR_M - FADE_FROM_M))) ** 1.7;
/** Forward distance seen at a screen y (the inverse of the projection), for the vertical fades. */
export const forwardAtY = (vp, y) => vp.focal * vp.camH / Math.max(1e-3, y - vp.horizon) - Z_NEAR;
/** Half the width across the screen of a painted line at `depth`: as wide as it is on the road, seen from its side, but
 * never thinner than a pixel or so. off: how far to the right of the eye's own track the line passes the eye (m). */
export function lineHalf(vp, depth, off, width = LINE_WIDTH_M, least = 1) {
  const lean = Math.min(8, Math.sqrt(1 + (off / vp.camH) ** 2)) * vp.scale * least, k = vp.focal / depth;
  return Math.max(width * k, (LINE_MIN_PX + Math.min(0.6, k / vp.scale / 60)) * lean) / 2 + 0.25 * lean;
}

// A model line is [[forward, lateral], ...] with forward ascending.
export function lateralAt(points, forward, shift = 0) {
  if (!points || !points.length) return null;
  if (forward <= points[0][0]) return points[0][1] + shift;
  for (let i = 1; i < points.length; i++) {
    const a = points[i - 1], b = points[i];
    if (b[0] >= forward) {
      const span = b[0] - a[0];
      const t = span <= 1e-6 ? 0 : (forward - a[0]) / span;
      return a[1] + (b[1] - a[1]) * t + shift;
    }
  }
  return points[points.length - 1][1] + shift;
}

export function forwardSamples(start, end, stepFloor = 0.5, stepScale = 0.04) {
  const xs = [];
  let x = start;
  while (x <= end + 1e-6) { xs.push(x); x += Math.max(stepFloor, (x + 2) * stepScale); }
  if (xs[xs.length - 1] < end) xs.push(end);
  return xs;
}

/** [{l:[x,y], r:[x,y], f}] of a constant-width ribbon along a model line. */
export function ribbon(vp, points, start, end, halfWidth, stepFloor = 0.3, stepScale = 0.03) {
  const out = [];
  for (const x of forwardSamples(start, end, stepFloor, stepScale)) {
    const lat = lateralAt(points, Math.max(0, x));
    if (lat === null) return [];
    const depth = sceneDepth(x);
    out.push({ l: projectDepth(vp, lat - halfWidth, depth), r: projectDepth(vp, lat + halfWidth, depth), f: x });
  }
  return out;
}

/** [{l, r, f}] of a painted line along a model line. */
export function paintedLine(vp, points, start, end, width = LINE_WIDTH_M, least = 1) {
  const out = [];
  for (const x of forwardSamples(start, end, 1.5, 0.08)) {
    const at = Math.max(0, x), lat = lateralAt(points, at), depth = sceneDepth(x);
    if (lat === null) return [];
    const slope = x > 0 ? (lateralAt(points, at + 1) - lateralAt(points, Math.max(0, at - 1))) / (at + 1 - Math.max(0, at - 1)) : 0;
    const [px, py] = projectDepth(vp, lat, depth), half = lineHalf(vp, depth, lat - slope * depth, width, least);
    out.push({ l: [px - half, py], r: [px + half, py], f: x });
  }
  return out;
}

/** Whether a line that is `lat` m to the right 10 m ahead lies beyond the road's edges ([[ahead, to the right], ...]). */
export function offRoad(leftEdge, rightEdge, lat) {
  const left = lateralAt(leftEdge, 10), right = lateralAt(rightEdge, 10);
  return left !== null && right !== null && right - left > 2 && (lat < left - 0.3 || lat > right + 0.3);
}

/** The road between its edges, wide enough for every lane line on it: [[forward, left, right], ...]. */
export function roadSides(leftEdge, rightEdge, center, lanes = [], samples = forwardSamples(ROAD_NEAR_M, SCENE_FAR_M)) {
  const out = [];
  for (const x of samples) {
    const fx = Math.max(0, x);
    let left = lateralAt(leftEdge, fx), right = lateralAt(rightEdge, fx);
    if (left === null || right === null || right - left < 2) {
      const mid = lateralAt(center, fx) ?? 0;
      left = mid - FALLBACK_ROAD_HALF_WIDTH_M; right = mid + FALLBACK_ROAD_HALF_WIDTH_M;
    }
    const l0 = left, r0 = right;
    for (const lane of lanes) {
      const lat = lateralAt(lane.points, fx), w = lane.opacity ?? 1;
      if (lat === null) continue;
      left = Math.min(left, l0 + (lat - 0.5 - l0) * w); right = Math.max(right, r0 + (lat + 0.5 - r0) * w);
    }
    out.push([x, left - 0.3, right + 0.3]);
  }
  return out;
}
export const roadSurface = (vp, leftEdge, rightEdge, center, lanes = []) => roadSides(leftEdge, rightEdge, center, lanes)
  .map(([f, left, right]) => ({ l: projectDepth(vp, left, sceneDepth(f)), r: projectDepth(vp, right, sceneDepth(f)), f }));

/** The painted stretches [[from, to]] (m ahead) of a plain lane line: a solid one whole, a dashed one in pieces,
 * fixed to the road and moved `travel` metres toward the car. */
export function laneSpans(style, travel = 0, near = ROAD_NEAR_M, { length, period } = SHAPE.dash) {
  if (style !== 'dashed') return [[near, SCENE_FAR_M]];
  const out = [];
  const phase = ((travel % period) + period) % period;
  let start = Math.floor((near + phase - length) / period) * period - phase;
  for (; start < SCENE_FAR_M; start += period) {
    const a = Math.max(start, near), b = Math.min(start + length, SCENE_FAR_M);
    if (b - a > 0.05) out.push([a, b]);
  }
  return out;
}

/** The blurred band just outside of the road's last lines, as cluster_road.py shades it: how light it is so many metres past
 * the line. Here it is strips side by side: { from, to } in metres outside the line and their part of its strength. (They are
 * added up on the empty layer: laid over each other so thinly, they would lose their colour to rounding.) */
const EDGE_LIGHT = [[0.07, 0], [0.47, 0.62], [0.87, 1], [1.22, 0.55], [1.92, 0]], EDGE_STRIPS = 23;
const edgeLight = (d) => {
  const i = EDGE_LIGHT.findIndex(([at]) => at > d), [a, la] = EDGE_LIGHT[i - 1], [b, lb] = EDGE_LIGHT[i];
  return la + (lb - la) * (d - a) / (b - a);
};
export const EDGE_BANDS = Array.from({ length: EDGE_STRIPS }, (_, i) => {
  const at = (k) => EDGE_LIGHT[0][0] + (EDGE_LIGHT[EDGE_LIGHT.length - 1][0] - EDGE_LIGHT[0][0]) * k / EDGE_STRIPS;
  return { from: at(i), to: at(i + 1), light: edgeLight(at(i + 0.5)) };
});
/** How the road is painted. FFSD mode has its own (ffsd_look.js). dash: metres of paint, how often, how much of either end is soft; width:
 * of the lines; least: how thick a far one stays; bands and kerb: where the road ends; path: half our way's width; fade: with the
 * distance; aside: how much is left of a line so far from the middle of our lane (null: all). */
export const SHAPE = Object.freeze({ dash: Object.freeze({ length: LANE_DASH_LENGTH_M, period: LANE_DASH_PERIOD_M }), width: Object.freeze({ solid: LINE_WIDTH_M, dashed: LINE_WIDTH_M }),
  least: 1, bands: EDGE_BANDS, kerb: KERB_PARTS, path: PATH_HALF_WIDTH_M, fade: farFade, aside: null });
/** The strips as ribbons along the model's road edge (side -1 left, +1 right), which is that line's outer side. */
export function roadEdgeSegments(vp, points, side = 1, bands = EDGE_BANDS) {
  return bands.map(({ from, to, light }) => ({ light, samples: ribbon(vp, points.map(([x, y]) => [x, y + side * (from + to) / 2 - side * EDGE_OUT_M]), ROAD_NEAR_M, SCENE_FAR_M, (to - from) / 2, 1.5, 0.08) }))
    .filter(({ samples }) => samples.length);
}

export function pathRibbon(vp, path, end = PATH_FAR_M, wide = PATH_HALF_WIDTH_M) {
  if (!path || path.length < 2) return [];
  const out = [];
  const add = (x) => {
    const [px, py] = projectDepth(vp, lateralAt(path, x), sceneDepth(x)), half = Math.max(wide * vp.focal / sceneDepth(x), 2.2 * vp.scale);
    out.push({ l: [px - half, py], r: [px + half, py], f: x });
  };
  for (let x = vp.pathNear ?? PATH_NEAR_M; x < end; x += Math.max(0.3, x * 0.04)) add(x);
  add(end);
  return out;
}
// Blind spot zone (as the 3D view's red patch beside the car): the neighbouring lane from behind us to a little ahead.
export const BSM_NEAR_M = ROAD_NEAR_M, BSM_FAR_M = 14, BSM_LANE_WIDTH_M = 3.4, BSM_DEFAULT_LINE_M = 1.8;
/** The points of our lane's line on one side (-1 left, +1 right): the lane line nearest ±1.8 m, or null. */
export function bsmLine(lanes, side) {
  let line = null, best = Infinity;
  for (const l of lanes || []) {
    const lat = lateralAt(l.points, 5);
    if (lat === null || Math.sign(lat) !== side) continue;
    const off = Math.abs(lat - side * BSM_DEFAULT_LINE_M);
    if (off < best && off < 1.2) { best = off; line = l.points; }
  }
  return line;
}
/** [[forward, inner, outer], ...] of the blind spot zone on one side (-1 left, +1 right): between our lane's line on that
 * side (±1.8 m without one) and one lane width further out. */
export function bsmSides(lanes, side) {
  const line = bsmLine(lanes, side), out = [];
  for (let x = BSM_NEAR_M; x <= BSM_FAR_M + 1e-6; x += 0.5) {
    const inner = line ? lateralAt(line, Math.max(0, x)) : side * BSM_DEFAULT_LINE_M, outer = inner + side * BSM_LANE_WIDTH_M;
    out.push([x, inner, outer]);
  }
  return out;
}
/** The same as ribbon samples ({l, r, f}) on the screen. */
export const bsmZone = (vp, lanes, side) => bsmSides(lanes, side).map(([f, inner, outer]) => {
  const depth = sceneDepth(f), a = projectDepth(vp, inner, depth), b = projectDepth(vp, outer, depth);
  return side < 0 ? { l: b, r: a, f } : { l: a, r: b, f };
});

/** The model's path up to where no car could follow it: when it means to stop, its last points jump metres to the side
 * within one. (Our tightest turn, 6 m, is 0.17 rad a metre, and there the camera, far before the rear axle, itself goes up
 * to 0.27 rad to the side.) */
export function steadyPath(points) {
  const out = [];
  let heading = 0;
  for (const p of points) {
    const last = out[out.length - 1];
    if (last) {
      const dx = p[0] - last[0], dy = p[1] - last[1], far = Math.hypot(dx, dy);
      if (far < 0.5) continue;
      const now = Math.atan2(dy, dx);
      if (Math.abs(now - heading) > (out.length > 1 ? 0.1 : 0.35) + 0.2 * far) break;
      heading = now;
    }
    out.push(p);
  }
  return out.length > 1 ? out : points.slice(0, 2);
}
const OFF_RAD = 0.7, OFF_LONG_M = 4, OFF_LEAST_M = 0.7, OFF_STANDING_M = 1;
/** Whether a path (steadyPath's) turns off to a side. How far ahead of us it ends says nothing of how long it is then: it may even come back.
 * (One that is short because we stop points up to 0.52 rad to a side on logs, standing.) */
export function turnsOff(points, standing = false) {
  let long = 0, off = 0;
  for (let i = 1; i < points.length; i++) {
    const dx = points[i][0] - points[i - 1][0], dy = points[i][1] - points[i - 1][1];
    const step = Math.hypot(dx, dy); long += step; if (Math.abs(Math.atan2(dy, dx)) > OFF_RAD) off += step;
  }
  return off >= (standing ? OFF_STANDING_M : OFF_LEAST_M) && long > OFF_LONG_M;
}
/** A path as far as it leads ahead: what comes back towards us, after more than a right angle, is left out, and what is `steep`er than that (metres
 * to a side for each one ahead). */
export function aheadOnly(points, steep = Infinity) {
  if (!turnsOff(points)) return points;
  let far = 1;
  for (let i = 2; i < points.length; i++) {
    const [x, y] = points[i], [x0, y0] = points[i - 1];
    if (Math.abs(y - y0) > steep * Math.max(x - x0, 1e-6)) break;
    if (x > points[far][0]) far = i;
  }
  return points.slice(0, far + 1);
}
/** The path's strength along it: solid from the car, dissolving over its last part. */
export const pathAlpha = (forward, end = PATH_FAR_M, near = PATH_NEAR_M) => 0.96 * (1 - smooth((forward - near) / (end - near), 0.62, 1)) * smooth(forward, near - 0.1, near + 1);

/** What the camera says an object is, as the 3D view draws it (view.js vehicleModel): GM camera type 3 motorcycle,
 * 4 pedestrian, 2 truck when wider than 2.1 m (a narrower one is a pickup, drawn as a car); radar-only is a car. */
export function objectKind(type, width = 1.8) {
  if (type === 3) return 'moto';
  if (type === 4) return 'ped';
  if (type === 2 && width > 2.1) return 'truck';
  return 'car';
}
/** [width, height] in metres of each kind's sprite, for the shadow, the lead ring and the plain stand-in. */
export const KIND_SIZE_M = Object.freeze({ car: [CAR_WIDTH_M, CAR_HEIGHT_M], truck: [2.45, 3.3], moto: [0.8, 1.75], ped: [0.6, 1.75] });
const KIND_FAMILY = { car: 'vehicle', truck: 'vehicle', moto: 'moto', ped: 'ped' };

export function carBox(vp, lateral, depth, kind = 'car', size = CAR_SCALE) {
  const k = vp.focal / depth * size;
  const [x, y] = projectDepth(vp, lateral, depth);
  const [w, h] = KIND_SIZE_M[kind] || KIND_SIZE_M.car;
  return { cx: x, gy: y, w: w * k, h: h * k, scale: k };
}

// ---------- vehicle sprites (the Navdy HUD's car, assets/pretty/sprites.json) ----------
const SPRITE_EYE_DROP_M = 0.7;   // the car's mid-height below the camera: eye drop = camera height - 0.7 m
const SPRITE_MAX_YAW = 70 * Math.PI / 180;
/** [elevation, yaw] in degrees of the sprite to draw for a car at (lateral, depth) on a road heading `heading`
 * (scene radians, + to the right).
 * The sprites are flat (no perspective). In the scene's perspective a car keeps its rear bumper level and its body
 * upright, and only its long axis runs off toward the vanishing point (along the bend on a curve). spriteAffine
 * levels the bumper and keeps the body upright; with that, the long axis lands on the lane's screen direction only
 * for one yaw, which is this one. The old choice, the angle we see the car from, turned cars beside us so far they
 * looked lifted or cutting in, and ignored bends (2026-12-01). */
export function spriteAngles(vp, lateral, depth, heading = 0) {
  const drop = Math.max(0.5, vp.camH - SPRITE_EYE_DROP_M);
  const elev = Math.atan2(drop, depth);
  const [x0, y0] = projectDepth(vp, lateral, depth);
  const [x1, y1] = projectDepth(vp, lateral + Math.sin(heading) * 0.5, depth + Math.cos(heading) * 0.5);
  const rdx = x1 - x0, rdy = y1 - y0, lim = Math.sin(SPRITE_MAX_YAW);
  // after spriteAffine the long axis is (-tan yaw, -sin elev / cos yaw): parallel to (rdx, rdy) when
  // sin yaw = sin elev * rdx / rdy
  const s = rdy < -1e-9 ? Math.sin(elev) * rdx / rdy : Math.sign(rdx || lateral) * lim;
  return [elev * 180 / Math.PI, Math.asin(Math.max(-lim, Math.min(lim, s))) * 180 / Math.PI];
}
/** [a, b] of the canvas transform (x' = a x, y' = b x + y about the car's ground point) that draws a sprite frame
 * taken at (yaw, elevation) degrees with its rear bumper level and its body upright. */
export function spriteAffine(yawDeg, elevDeg) {
  const yaw = yawDeg * Math.PI / 180, elev = elevDeg * Math.PI / 180;
  return [1 / Math.cos(yaw), Math.tan(yaw) * Math.sin(elev)];
}

/** The road's slope (d lateral / d forward) around `forward`, from lines that run along it (lane lines; the path
 * when there are none); 0 without any. */
export function roadSlopeAt(lines, forward) {
  let sum = 0, n = 0;
  for (const pts of lines) {
    if (!pts || pts.length < 2) continue;
    const a = Math.max(pts[0][0], forward - 3), b = Math.min(pts[pts.length - 1][0], forward + 3);
    if (b - a < 2) continue;
    sum += (lateralAt(pts, b) - lateralAt(pts, a)) / (b - a); n += 1;
  }
  return n ? sum / n : 0;
}
/** The road's heading there: the scene is in true perspective. */
export const sceneHeading = (slope) => Math.atan(slope);


function indexKind(frames) {
  const elevs = [...new Set(frames.map((f) => f.elev))].sort((a, b) => a - b);
  const yaws = [...new Set(frames.map((f) => f.yaw))].sort((a, b) => a - b);
  const byAngle = new Map(frames.map((f) => [`${f.elev}|${f.yaw}`, f]));
  return { elevs, yaws, byAngle };
}
/** Frames by kind (car, truck, moto, ped; an atlas from before 2026-12-01 has cars only, with no `kind`); the car's
 * elevs, yaws and byAngle stay at the top for callers that only draw cars. */
export function indexSprites(meta) {
  const groups = new Map();
  for (const f of meta.frames) {
    const kind = f.kind || 'car';
    if (!groups.has(kind)) groups.set(kind, []);
    groups.get(kind).push(f);
    if (meta.mirror && f.yaw > 0) groups.get(kind).push({ ...f, yaw: -f.yaw, mirrored: true });   // seen from the other side
  }
  const kinds = {};
  for (const [kind, frames] of groups) kinds[kind] = indexKind(frames);
  return { meta, kinds, ...(kinds.car || indexKind(meta.frames)) };
}

function bracket(values, v) {
  if (v <= values[0]) return [0, 0, 0];
  for (let i = 0; i < values.length - 1; i++) if (v <= values[i + 1]) return [i, i + 1, (v - values[i]) / (values[i + 1] - values[i])];
  return [values.length - 1, values.length - 1, 0];
}

/** Up to four frames around the viewing angles with bilinear weights, heaviest first (summing to 1). */
export function spriteBlend(index, vp, lateral, depth, heading = 0, kind = 'car') {
  index = index.kinds?.[kind] || index;   // a kind the atlas lacks is drawn as a car
  const [elev, yaw] = spriteAngles(vp, lateral, depth, heading);
  const [e0, e1, fe] = bracket(index.elevs, elev);
  const [y0, y1, fy] = bracket(index.yaws, yaw);
  const weights = new Map();
  for (const [ei, we] of [[e0, 1 - fe], [e1, fe]]) {
    for (const [yi, wy] of [[y0, 1 - fy], [y1, fy]]) {
      const w = we * wy;
      if (w <= 1e-3) continue;
      const frame = index.byAngle.get(`${index.elevs[ei]}|${index.yaws[yi]}`);
      weights.set(frame, (weights.get(frame) || 0) + w);
    }
  }
  const out = [...weights.entries()].sort((a, b) => b[1] - a[1]);
  const total = out.reduce((s, [, w]) => s + w, 0) || 1;
  return out.map(([f, w]) => [f, w / total]);
}

/** [x, y, w, h]: the frame's rear ground point on the car's ground point, at the scene's scale for that depth. */
export function spriteRect(vp, frame, lateral, depth, size = CAR_SCALE) {
  const scale = vp.focal / depth / frame.ppm * size;
  const [gx, gy] = projectDepth(vp, lateral, depth);
  return [gx - (frame.mirrored ? frame.w - frame.ax : frame.ax) * scale, gy - frame.ay * scale, frame.w * scale, frame.h * scale];
}

export function crc32(text) {
  let c = ~0;
  for (const byte of new TextEncoder().encode(text)) {
    c ^= byte;
    for (let k = 0; k < 8; k++) c = (c >>> 1) ^ (0xEDB88320 & -(c & 1));
  }
  return (~c) >>> 0;
}
/** Matte clay only, so the path stays the one colour on the road. [r, g, b, how far it is lifted toward white] */
export const bodyTone = (lead, dark) => (lead ? palette(dark).scene.lead : palette(dark).scene.car);

// ---------- smoothing over time (cluster_layout2.Layout2Smoother) ----------
export const LINE_GRID_M = Object.freeze([...Array.from({ length: 20 }, (_, i) => i), ...Array.from({ length: 33 }, (_, i) => 20 + 2.5 * i)]);
const I5 = LINE_GRID_M.indexOf(5);
const LINE_TAU_NEAR_S = 0.20, LINE_TAU_FAR_S = 0.75, LINE_TAU_FAR_AT_M = 80, LINE_FADE_TAU_S = 0.4, LINE_SNAP_M = 1.2;
const CAR_TAU_FORWARD_S = 0.16, CAR_TAU_LATERAL_S = 0.28, CAR_TAU_SPEED_S = 0.3, CAR_FADE_IN_S = 0.5, CAR_FADE_OUT_S = 0.8;
const COAST_WINDOW_S = 0.6, LEAD_SNAP_FORWARD_M = 60, LEAD_SNAP_LATERAL_M = 4;
const MOVING_SHOW_MPS = 2.5, MOVING_HIDE_MPS = 1.2, ONCOMING_MPS = 1.0, ROUND_S = 0.5, GLOW_FADE_S = 0.35, ACCEL_TAU_S = 0.2;
const KIND_HOLD_S = 0.6;   // the camera's class must hold this long before a drawn object changes kind (tracker.js)
// A radar target the camera does not confirm is drawn only once it has been tracked this long without a break. Barriers,
// tunnel walls and median strips return radar points for 0.1-0.5 s that the radar may call moving, and each one flashed a
// car in (user report 2026-12-02). Traverse logs (4 drives, 125 minutes, ego > 8 m/s): of radar points within 60 m the
// camera never confirmed, half lasted 0.24 s; with this hold the ones drawn for under a second fell from 190 to 5,
// while every camera-confirmed car is still drawn at once.
export const RADAR_HOLD_S = 0.8;
const ALERT_FADE_IN_S = 0.18, ALERT_FADE_OUT_S = 0.3, RESET_GAP_S = 1.0;

export const ease = (dt, tau) => (dt <= 0 ? 0 : (tau <= 0 ? 1 : 1 - Math.exp(-dt / tau)));
export function approach(value, target, dt, seconds) {
  if (seconds <= 0) return target;
  const step = Math.max(0, dt) / seconds;
  return target > value ? Math.min(target, value + step) : Math.max(target, value - step);
}
const clampEnd = (end) => (Number.isFinite(end) ? Math.max(PATH_MIN_END_M, Math.min(PATH_FAR_M, end)) : PATH_FAR_M);
const lineOnGrid = (points) => (points && points.length ? LINE_GRID_M.map((x) => lateralAt(points, x)) : null);
export const gridPoints = (lateral) => LINE_GRID_M.map((x, i) => [x, lateral[i]]);

export function coastSpeed(hist) {
  if (!hist || hist.length < 4 || hist[hist.length - 1][0] - hist[0][0] < 0.25) return 0;
  const t0 = hist[0][0], n = hist.length;
  let st = 0, sx = 0, stt = 0, stx = 0;
  for (const [t, x] of hist) { const u = t - t0; st += u; sx += x; stt += u * u; stx += u * x; }
  const den = n * stt - st * st;
  if (Math.abs(den) < 1e-9) return 0;
  return Math.max(-35, Math.min(35, (n * stx - st * sx) / den));
}
const smoothstep = (v) => { v = Math.max(0, Math.min(1, v)); return v * v * (3 - 2 * v); };

// ---------- turn signals and hazards ----------
// carState.leftBlinker/rightBlinker follow the stalk, not the lamp: on the Traverse they stay on for as long as the
// signal does (2026-12-11, 00000285 drive: 2.3 s for a one-touch lane change, up to 14 s), and hazardLights is the BCM
// hazard switch (both blinkers stay off then). The flashing itself is not on the wire, so the view flashes on its own
// clock, from the moment a side comes on (both sides together for hazards), as the external HUD does.
export const SIGNAL_PERIOD_S = 0.75;    // 80 flashes a minute, the car's own flasher (obd_control BLINK_ON_S + BLINK_OFF_S)
export const SIGNAL_ON_S = 0.4;
export const SIGNAL_RISE_S = 0.04;      // up quickly, dimmed a little slower: a lamp, not a switch
export const SIGNAL_FALL_S = 0.16;
export const SIGNAL_SHOW_S = 0.12, SIGNAL_HIDE_S = 0.3;   // the tell-tale's place fading in and out
/** A lamp's brightness 0..1 `elapsed` seconds after it came on. */
export function signalLevel(elapsed) {
  if (!(elapsed >= 0)) return 0;
  const p = elapsed % SIGNAL_PERIOD_S;
  return p < SIGNAL_ON_S ? Math.min(1, p / SIGNAL_RISE_S) : Math.max(0, 1 - (p - SIGNAL_ON_S) / SIGNAL_FALL_S);
}
/** [left, right, hazard] from carState: hazards light both sides; so do both blinkers at once (cars that report
 * hazards that way). */
export function signalSides(s) {
  const hazard = !!s?.hazard || (!!s?.left && !!s?.right);
  return [hazard || !!s?.left, hazard || !!s?.right, hazard];
}

/** Lane lines keyed by their place around the car at 10 m: L1 nearest on the left, R1 on the right... */
export function laneKeys(lanes) {
  const placed = [];
  for (const lane of lanes) {
    if (!lane.points || !lane.points.length) continue;
    const lat = lateralAt(lane.points, 10);
    if (lat !== null) placed.push([lat, lane.points, lane.style, lane.index]);
  }
  const left = placed.filter((p) => p[0] < 0).sort((a, b) => b[0] - a[0]);
  const right = placed.filter((p) => p[0] >= 0).sort((a, b) => a[0] - b[0]);
  const out = {};
  left.forEach((p, i) => { out[`L${i + 1}`] = [p[1], p[2], p[3]]; });
  right.forEach((p, i) => { out[`R${i + 1}`] = [p[1], p[2], p[3]]; });
  return out;
}

/** Display-only easing; update() once per drawn frame with a monotonic time in seconds.
 * input: { speedKph, rollKph (how fast the road goes by, where that is another speed), engaged,
 *   lanes:[{points, style, index: its place in modelV2.laneLines}], leftEdge, rightEdge, path, cars:[{key, forward, lateral,
 *   speed, lead, blindspot, kind, confirmed}], leadRadar, accel, alert:{text1,text2,status,size}|null, guidance|null,
 *   bsm:[left, right], signals:{left, right, hazard}, held: the lanes stay where they lie on the ground (pretty_change.js) }; a car with confirmed false (a radar-only target) is drawn after
 *   RADAR_HOLD_S. */
export class PrettySmoother {
  constructor() {
    this.lastT = null; this.held = false; this.lines = new Map(); this.cars = new Map(); this.alias = new Map(); this.uid = 0; this.now = 0;
    this.accel = 0; this.alert = null; this.leadRadar = false; this.travel = 0;
    this.turnKey = null; this.turnStart = 0; this.turnProgress = 0;
    this.pathEnd = null;
    this.bsm = [0, 0];   // blind spot left, right: 0..1, faded like the side cars' glow
    // turn signals: when each side came on (null: off), how much of its tell-tale shows, its lamp now; hazards
    this.sigSince = [null, null]; this.sigShow = [0, 0]; this.sigLit = [0, 0]; this.hazardShow = 0; this.hazardOn = false;
  }

  update(input, now) {
    let dt = this.lastT === null ? 0 : now - this.lastT;
    const snap = this.lastT === null || dt < 0 || dt > RESET_GAP_S;
    if (snap) { this.lines.clear(); this.cars.clear(); this.alias.clear(); this.alert = null; dt = 0; }
    this.lastT = now; this.now = now;
    this.travel += Math.max(0, (input.rollKph ?? input.speedKph) || 0) / 3.6 * Math.min(dt, 0.2);
    const targets = new Map(Object.entries(laneKeys(input.lanes || [])));
    if (input.held || this.held) this.follow(targets);      // (and once more when the model's own come again)
    this.held = !!input.held;
    this.edgeStds = input.edgeStds ?? null;
    targets.set('EL', [input.leftEdge || [], 'solid']);
    targets.set('ER', [input.rightEdge || [], 'solid']);
    targets.set('P', [input.engaged && input.path && input.path.length >= 2 ? input.path : [], 'solid']);
    this.updateLines(targets, dt, snap);
    if (input.leadRadar !== undefined && input.cars?.some((c) => c.lead)) this.leadRadar = !!input.leadRadar;
    this.updateCars(input.cars || [], dt, snap);
    let end = clampEnd(input.pathEnd);
    for (const car of this.cars.values()) {      // it ends under the car we follow
      if (car.lead && car.present && Math.abs(car.lateral) < 1.8) end = Math.min(end, Math.max(PATH_MIN_END_M, car.forward + FRONT_M + 1));
    }
    this.pathEnd = snap || this.pathEnd === null ? end : this.pathEnd + (end - this.pathEnd) * ease(dt, 0.35);
    const bsm = input.bsm || [false, false];
    this.bsm = this.bsm.map((v, i) => (snap ? (bsm[i] ? 1 : 0) : approach(v, bsm[i] ? 1 : 0, dt, GLOW_FADE_S)));
    this.accel += ((input.accel || 0) - this.accel) * (snap ? 1 : ease(dt, ACCEL_TAU_S));
    this.updateAlert(input.alert, dt, snap);
    this.updateTurn(input.guidance, dt, snap);
    this.updateSignals(input.signals, dt, snap);
    return this.view();
  }

  updateSignals(signals, dt, snap) {
    const [left, right, hazard] = signalSides(signals), on = [left, right], now = this.now;
    // hazards (and a side joining them) flash both sides together, from the moment they came on
    if (hazard && !this.hazardOn) this.sigSince = [now, now];
    else if (!hazard && this.hazardOn) this.sigSince = [null, null];   // a turn signal after hazards starts afresh
    this.hazardOn = hazard;
    for (let i = 0; i < 2; i++) {
      if (on[i] && this.sigSince[i] === null) this.sigSince[i] = now;
      if (!on[i]) this.sigSince[i] = null;
      // let go mid-flash: the lamp dims as it would, not cut
      this.sigLit[i] = on[i] ? signalLevel(now - this.sigSince[i]) : (snap ? 0 : Math.max(0, this.sigLit[i] - dt / SIGNAL_FALL_S));
      this.sigShow[i] = snap ? (on[i] ? 1 : 0) : approach(this.sigShow[i], on[i] ? 1 : 0, dt, on[i] ? SIGNAL_SHOW_S : SIGNAL_HIDE_S);
    }
    this.hazardShow = snap ? (hazard ? 1 : 0) : approach(this.hazardShow, hazard ? 1 : 0, dt, hazard ? SIGNAL_SHOW_S : SIGNAL_HIDE_S);
  }

  updateTurn(g, dt, snap) {
    if (!g || !(g.turnDistance > 0)) { this.turnKey = null; return; }
    const key = `${g.turnInfo}|${g.mainText}`;
    if (key !== this.turnKey || g.turnDistance > this.turnStart + 50) {
      this.turnKey = key; this.turnStart = g.turnDistance; this.turnProgress = 0;
    }
    const target = Math.max(0, Math.min(1, 1 - g.turnDistance / Math.max(1, this.turnStart)));
    this.turnProgress += (target - this.turnProgress) * (snap ? 1 : ease(dt, 0.3));
  }

  /** We drive over a line that stays where it is (pretty_change.js): each keeps how it is drawn when its place beside us becomes another. */
  follow(targets) {
    const lane = (key) => key[0] === 'L' || key[0] === 'R', had = [...this.lines].filter(([key]) => lane(key)), pairs = [], to = new Map();
    for (const [key, [points]] of targets) if (lane(key)) for (const [old, line] of had) { const off = Math.abs(lateralAt(points, 5) - line.lateral[I5]); if (off <= LINE_SNAP_M) pairs.push([off, key, old]); }
    for (const [, key, old] of pairs.sort((a, b) => a[0] - b[0])) if (!to.has(old) && ![...to.values()].includes(key)) to.set(old, key);
    for (const [key] of had) this.lines.delete(key);
    for (const [key, line] of had) this.lines.set(to.get(key) ?? (targets.has(key) || this.lines.has(key) ? `${key[0]}-${this.gone = (this.gone || 0) + 1}` : key), line);
  }

  updateLines(targets, dt, snap) {
    for (const [key, [points, style, index]] of targets) {
      const grid = lineOnGrid(points);
      const line = this.lines.get(key);
      if (!grid) { if (line) line.present = false; continue; }
      if (!line || (!line.present && line.opacity <= 0) || Math.abs(grid[I5] - line.lateral[I5]) > LINE_SNAP_M) {
        // new, fully faded, or a different line taking this place (a lane change): start from the new line
        this.lines.set(key, { lateral: grid, opacity: snap ? 1 : (line && line.present ? line.opacity : 0), style, index, present: true });
        continue;
      }
      for (let i = 0; i < LINE_GRID_M.length; i++) {
        const tau = LINE_TAU_NEAR_S + (LINE_TAU_FAR_S - LINE_TAU_NEAR_S) * Math.min(1, Math.max(0, LINE_GRID_M[i]) / LINE_TAU_FAR_AT_M);
        line.lateral[i] += (grid[i] - line.lateral[i]) * ease(dt, tau);
      }
      line.style = style; line.index = index; line.present = true;
    }
    for (const [key, line] of [...this.lines]) {
      if (!targets.has(key)) line.present = false;
      line.opacity += ((line.present ? 1 : 0) - line.opacity) * ease(dt, LINE_FADE_TAU_S);
      if (!line.present && line.opacity < 0.02) this.lines.delete(key);
    }
  }

  updateCars(candidates, dt, snap) {
    const now = this.now, seen = new Set();
    for (const c of candidates) {
      let k = this.alias.get(c.key) ?? c.key;
      let car = this.cars.get(k);
      if (car) {
        const farX = c.lead ? LEAD_SNAP_FORWARD_M : Math.max(4, 0.15 * Math.abs(c.forward));
        const farY = c.lead ? LEAD_SNAP_LATERAL_M : 1.5 + 0.02 * Math.abs(c.forward);
        if (Math.abs(car.forward - c.forward) > farX || Math.abs(car.lateral - c.lateral) > farY) {
          // the sensor re-used this id for something else: the old car fades where it is, a new one starts
          this.cars.set(`old${car.uid}`, car); this.cars.delete(k);
          for (const [a, b] of [...this.alias]) if (b === k) this.alias.delete(a);
          k = c.key; car = null;
        }
      }
      if (!car) {
        // a car the sensor just gave a new id (or radar <-> camera): take over the nearby fading track
        let best = null;
        for (const [kk, o] of this.cars) {
          if (seen.has(kk) || o.lastT >= now || o.lead !== !!c.lead) continue;
          if (!c.lead && KIND_FAMILY[o.kind] !== KIND_FAMILY[c.kind || 'car']) continue;   // a pedestrian never takes over a car
          const dx = Math.abs(o.forward - c.forward), dy = Math.abs(o.lateral - c.lateral);
          if (dx < Math.max(3, 0.12 * Math.abs(c.forward)) && dy < 1.3 && (!best || dx + dy < best[0])) best = [dx + dy, kk];
        }
        if (best) { k = best[1]; this.alias.set(c.key, k); car = this.cars.get(k); car.hist = []; }
      }
      const fast = Math.abs(c.speed);
      if (!car) {
        this.uid += 1;
        const moving = !!c.lead || fast >= MOVING_SHOW_MPS;
        car = { forward: c.forward, lateral: c.lateral, speed: c.speed, vis: snap && moving ? 1 : 0, moving,
          oncoming: c.speed < -ONCOMING_MPS && !c.lead, glow: c.blindspot ? 1 : 0, lead: !!c.lead, uid: this.uid,
          present: true, lastT: now, coast: null, hist: [], kind: c.kind || 'car', kindCand: c.kind || 'car', kindSince: now,
          born: now, confirmed: c.confirmed !== false || !!c.lead };
        if (!car.confirmed) car.vis = 0;
      } else {
        car.forward += (c.forward - car.forward) * ease(dt, CAR_TAU_FORWARD_S);
        car.lateral += (c.lateral - car.lateral) * ease(dt, CAR_TAU_LATERAL_S);
        car.speed += (c.speed - car.speed) * ease(dt, CAR_TAU_SPEED_S);
        car.moving = !!c.lead || fast >= (car.moving ? MOVING_HIDE_MPS : MOVING_SHOW_MPS);
        const toUs = c.speed < -ONCOMING_MPS ? !c.lead : c.speed > ONCOMING_MPS ? false : car.oncoming;
        // which way one goes whom only the Jetson sees is not known so surely: he is not turned round for a moment's sake
        if (toUs === car.oncoming) car.roundAt = null;
        else if (!c.guessed || now - (car.roundAt ??= now) >= ROUND_S) { car.oncoming = toUs; car.roundAt = null; }
        car.glow = approach(car.glow, c.blindspot ? 1 : 0, dt, GLOW_FADE_S);
        const kind = c.kind || 'car';
        if (kind !== car.kindCand) { car.kindCand = kind; car.kindSince = now; }
        if (car.kindCand !== car.kind && now - car.kindSince >= KIND_HOLD_S) car.kind = car.kindCand;
      }
      if (c.confirmed !== false || c.lead || now - (car.born ?? now) >= RADAR_HOLD_S) car.confirmed = true;
      car.lead = !!c.lead; car.present = true; car.lastT = now; car.coast = null;
      car.hist = (car.hist || []).filter((h) => now - h[0] <= COAST_WINDOW_S);
      car.hist.push([now, c.forward]);
      this.cars.set(k, car); seen.add(k);
    }
    for (const [key, car] of [...this.cars]) {
      if (seen.has(key) && car.moving) {
        if (car.confirmed !== false) car.vis = Math.min(1, car.vis + dt / CAR_FADE_IN_S);   // an unconfirmed radar target waits
        continue;
      }
      if (!seen.has(key)) {
        car.present = false;
        if (car.coast === null) car.coast = coastSpeed(car.hist);
        car.forward += car.coast * dt;   // keeps going the way it went; never sideways
      }
      car.vis = Math.max(0, car.vis - dt / CAR_FADE_OUT_S);
      if (!seen.has(key) && car.vis <= 0) this.cars.delete(key);
    }
    for (const [a, b] of [...this.alias]) if (!this.cars.has(b)) this.alias.delete(a);
  }

  updateAlert(alert, dt, snap) {
    const showing = !!alert && (alert.size || 0) > 0 && !!(alert.text1 || alert.text2);
    if (showing) {
      if (!this.alert) this.alert = { alert, opacity: snap ? 1 : 0, present: true };
      this.alert.alert = alert; this.alert.present = true;
    } else if (this.alert) this.alert.present = false;
    if (this.alert) {
      const target = this.alert.present ? 1 : 0;
      this.alert.opacity = approach(this.alert.opacity, target, dt, this.alert.present ? ALERT_FADE_IN_S : ALERT_FADE_OUT_S);
      if (!this.alert.present && this.alert.opacity <= 0) this.alert = null;
    }
  }

  view() {
    const lanes = [], edges = [];
    for (const [key, line] of this.lines) {
      if (line.opacity <= 0) continue;
      if (key[0] === 'L' || key[0] === 'R') lanes.push({ points: gridPoints(line.lateral), style: line.style, opacity: line.opacity, key, index: line.index });
    }
    for (const key of ['EL', 'ER']) {
      const line = this.lines.get(key);
      if (line && line.opacity > 0) edges.push({ points: gridPoints(line.lateral), opacity: line.opacity, side: key === 'EL' ? -1 : 1 });
    }
    const el = this.lines.get('EL'), er = this.lines.get('ER'), p = this.lines.get('P');
    const cars = [];
    let lead = null;
    // the road's direction comes from the lane lines (they run along it), else the path
    const along = lanes.length ? lanes.map((l) => l.points) : (p && p.opacity > 0 ? [gridPoints(p.lateral)] : []);
    for (const [key, car] of this.cars) {
      const opacity = smoothstep(car.vis);
      if (opacity <= 0) continue;
      cars.push({ key, lateral: car.lateral, forward: car.forward, depth: carDepth(car.forward, car.lateral), lead: car.lead,
        oncoming: car.oncoming, glow: car.glow, opacity, heading: sceneHeading(roadSlopeAt(along, car.forward + 2)),
        kind: car.kind || 'car' });
      if (car.lead) lead = { forward: car.forward, lateral: car.lateral, speedKph: car.speed * 3.6, radar: this.leadRadar, opacity };
    }
    cars.sort((a, b) => b.depth - a.depth);
    return {
      lanes, edges, edgeStds: this.edgeStds, leftEdge: el ? gridPoints(el.lateral) : [], rightEdge: er ? gridPoints(er.lateral) : [],
      path: p ? gridPoints(p.lateral) : [], pathOpacity: p ? p.opacity : 0, pathEnd: this.pathEnd ?? PATH_FAR_M, now: this.now, cars, lead, accel: this.accel,
      alert: this.alert ? this.alert.alert : null, alertOpacity: this.alert ? this.alert.opacity : 0,
      travel: this.travel, turnProgress: this.turnKey !== null ? this.turnProgress : null, bsm: [...this.bsm],
      // per side: show (the tell-tale's presence 0..1) and lit (the lamp now 0..1); hazard: the hazard sign's presence
      signals: { left: { show: this.sigShow[0], lit: this.sigLit[0] }, right: { show: this.sigShow[1], lit: this.sigLit[1] },
        hazard: this.hazardShow },
    };
  }
}

// ---------- trip report (cluster_trip_report.TripReportTracker, without corners) ----------
const TRIP_MOVING_MPS = 0.3, TRIP_MAX_DT_S = 0.5, TRIP_HARD_ACCEL = 2.5, TRIP_HARD_BRAKE = -3.0, TRIP_EVENT_GAP_S = 1.5;
export class TripTracker {
  constructor(saved = null) { this.reset(); if (saved && typeof saved === 'object') Object.assign(this.s, saved); }
  reset() {
    this.s = { duration: 0, moving: 0, distance: 0, auto: 0, maxKph: 0, hardAccel: 0, hardBrake: 0 };
    this.lastT = null; this.accelOn = false; this.brakeOn = false; this.lastAccelT = -1e9; this.lastBrakeT = -1e9;
  }
  update(t, speed, accel, enabled) {
    if (!Number.isFinite(t)) return;
    speed = Math.max(0, Number.isFinite(speed) ? speed : 0);
    accel = Number.isFinite(accel) ? accel : 0;
    if (this.lastT === null || t <= this.lastT) { this.lastT = t; return; }
    const dt = Math.min(t - this.lastT, TRIP_MAX_DT_S); this.lastT = t;
    const s = this.s;
    s.duration += dt;
    s.distance += speed * dt;
    if (speed >= TRIP_MOVING_MPS) { s.moving += dt; if (enabled) s.auto += speed * dt; }
    s.maxKph = Math.max(s.maxKph, speed * 3.6);
    // an event counts once when it starts, ends below 80 % of the threshold, and is at least 1.5 s after the last one
    if (!this.accelOn && accel >= TRIP_HARD_ACCEL && t - this.lastAccelT >= TRIP_EVENT_GAP_S) { s.hardAccel += 1; this.accelOn = true; this.lastAccelT = t; }
    else if (this.accelOn && accel < TRIP_HARD_ACCEL * 0.8) this.accelOn = false;
    if (!this.brakeOn && accel <= TRIP_HARD_BRAKE && t - this.lastBrakeT >= TRIP_EVENT_GAP_S) { s.hardBrake += 1; this.brakeOn = true; this.lastBrakeT = t; }
    else if (this.brakeOn && accel > TRIP_HARD_BRAKE * 0.8) this.brakeOn = false;
  }
  snapshot() {
    const s = this.s;
    return { ...s, avgKph: s.moving > 0 ? s.distance / s.moving * 3.6 : 0, autoRatio: s.distance > 1 ? s.auto / s.distance * 100 : 0 };
  }
}

// ---------- text ----------
const TURN_LEFT = [1, 3], TURN_RIGHT = [2, 4], TURN_UTURN = 7;
export const TURN_LABELS = { 1: '좌회전', 2: '우회전', 3: '왼쪽 방향', 4: '오른쪽 방향', 5: '회전교차로', 7: '유턴', 8: '도착' };
export const turnIcon = (info) => (TURN_LEFT.includes(info) ? 'left' : TURN_RIGHT.includes(info) ? 'right' : info === TURN_UTURN ? 'uturn' : 'straight');
export const turnLabel = (info) => TURN_LABELS[info] || '직진';
/** The SF Symbol for a turn (the icon atlas is drawn from SF Symbols). */
export const TURN_SYMBOLS = Object.freeze({ 1: 'arrow.turn.up.left', 2: 'arrow.turn.up.right', 3: 'arrow.up.left', 4: 'arrow.up.right',
  5: 'arrow.trianglehead.counterclockwise', 7: 'arrow.uturn.left', 8: 'flag.checkered' });
export const turnSymbol = (info) => TURN_SYMBOLS[info] || 'arrow.up';
/** TMAP turn types (what Carrot Navi carries) to the comma's turn codes (carrotMan.xTurnInfo), exactly as
 * carrot_serv._update_tbt maps them: 1 left, 2 right, 3 left side (exit, fork), 4 right side, 5 roundabout,
 * 6 toll gate, 7 U-turn, 8 arrival, 0 notice; anything else -1. */
const TMAP_TURN_GROUPS = [
  [1, [12, 16]], [2, [13, 19]],
  [3, [102, 105, 112, 115, 7, 44, 17, 75, 76, 118]], [4, [101, 104, 111, 114, 6, 43, 73, 74, 123, 124, 117]],
  [5, [131, 132, 140, 141, 133, 134, 135, 136, 137, 138, 139, 142]],
  [7, [14]], [8, [201]], [0, [51, 52, 53, 54, 55]], [6, [153, 154, 249]],
];
export const TMAP_TURN_INFO = Object.freeze(Object.fromEntries(TMAP_TURN_GROUPS.flatMap(([info, types]) => types.map((type) => [type, info]))));
export const tmapTurnInfo = (type) => TMAP_TURN_INFO[Math.trunc(Number(type))] ?? -1;

// The display can show a slight right for 18 (2 o'clock) even though carrot_serv has no control code for it.
const displayTurn = (type, info) => type === 18 && info <= 0 ? 4 : info;

export function guidanceFromCarrotMan(cm, phoneDistance) {
  if (!cm || !(cm.externalNavigationActive || Number(cm.activeCarrot) >= 2)) return null;
  const info = cm.xTurnInfo ?? -1, type = cm.nTBTTurnType ?? -1;
  // For straight, notices and unclassified turns xDistToTurn can belong to the previous maneuver.
  const turnDistance = info <= 0 && type >= 0 ? phoneDistance : Math.trunc(Number(cm.xDistToTurn));
  if (!Number.isFinite(turnDistance) || turnDistance <= 0) return null;
  return {
    turnDistance, turnInfo: displayTurn(type, info), mainText: String(cm.szTBTMainText || '').trim(),
    goalDistance: Math.max(0, Math.trunc(Number(cm.nGoPosDist) || 0)),
    goalTime: Math.max(0, Math.trunc(Number(cm.nGoPosTime) || 0)),
    source: String(cm.externalNavigationSource || '').trim().toLowerCase(),
  };
}

/** The next maneuver from a decoded carrotNavi state (the Carrot Navi receiver: navigation apps without Navdy, or
 * TMAP Bridge relaying Android Auto), in the same shape as the carrotMan one; null without an active route. */
export function guidanceFromCarrotNavi(cn) {
  if (!cn?.connected) return null;
  const g = cn.guidanceCurrent, status = cn.navigationStatus || {};
  if (!g?.present || !(status.guidanceActive || status.routePresent)) return null;
  const turnDistance = Math.trunc(Number(g.distanceM) || 0);
  if (turnDistance <= 0) return null;
  const route = cn.route?.present ? cn.route : null;
  return {
    turnDistance, turnInfo: displayTurn(g.turnType, tmapTurnInfo(g.turnType)),
    mainText: String(g.mainText || '').trim() || String(g.roadName || '').trim(),
    goalDistance: Math.max(0, Math.trunc(Number(route?.remainingDistanceM) || 0)),
    goalTime: Math.max(0, Math.trunc(Number(route?.remainingTimeSec) || 0)),
    source: 'carrotnavi',
  };
}
const validKph = (v) => { const n = Number(v); return n > 0 && n < 200 ? Math.round(n) : null; };
/** The speed of the camera (or average-speed section) ahead that a connected Carrot Navi reports, or null. */
export function cameraLimitFromCarrotNavi(cn) {
  const sp = cn?.connected ? cn.speed : null;
  if (!sp) return null;
  if (sp.sectionActive) { const v = validKph(sp.sectionSpeedLimitKph); if (v !== null) return v; }
  return sp.sdiPresent && Number(sp.sdiDistanceM) > 0 ? validKph(sp.sdiSpeedLimitKph) : null;
}
/** The camera speed carrotMan has ahead (navigation app or Navdy), or null. */
export const cameraLimitFromCarrotMan = (cm) => (cm && Number(cm.xSpdDist) > 0 ? validKph(cm.xSpdLimit) : null);
/** The big speed in red while it is above the camera speed ahead (2026-12-01), else the normal colour. */
export const speedColor = (data, pal) =>
  (data.camLimitKph && displaySpeed(data.speedKph) > data.camLimitKph ? pal.red : pal.fg);

/** The road speed limit a connected Carrot Navi reports, or null. */
export function roadLimitFromCarrotNavi(cn) {
  const speed = cn?.connected ? cn.speed : null, kph = Number(speed?.roadLimitKph);
  return speed?.roadLimitValid && kph > 0 && kph < 200 ? Math.round(kph) : null;
}
export const roundHalfUp = (v) => Math.floor(v + 0.5);
export const displaySpeed = (kph) => roundHalfUp(Math.max(0, Number(kph) || 0));

export function formatTurnDistance(m) {
  m = Math.max(0, Math.trunc(m));
  const meters = roundHalfUp(m / 10) * 10;
  return meters >= 1000 ? [(m / 1000).toFixed(1), 'km'] : [String(meters), 'm'];
}
/** 12-hour clock without AM/PM, like the HUD clock. */
export function clock12(date) {
  const h = date.getHours() % 12 || 12;
  return `${h}:${String(date.getMinutes()).padStart(2, '0')}`;
}
export function remainingMinutes(goalTimeS) {
  const minutes = roundHalfUp(Math.max(0, goalTimeS) / 60);
  return minutes >= 60 ? [`${Math.floor(minutes / 60)}시간 ${minutes % 60}`, '분'] : [String(minutes), '분'];
}
export const guidanceVisible = (g) => !!g && g.turnDistance > 0;

/** The top chip: what openpilot is doing right now, and whether it is engaged. */
export function statusChip(longActive, latActive) {
  if (longActive && latActive) return ['자동 조향 · 차간 유지', true];
  if (latActive) return ['자동 조향', true];
  if (longActive) return ['차간 유지', true];
  return ['수동 운전', false];
}

export function gearLetter(gear) {
  const g = String(gear || '').trim().toUpperCase();
  return g && g !== '-' ? g[0] : '';
}

/** [start offset, width] of the acceleration bar around its centre; +-2 m/s^2 fills each 196 px half. */
export function accelBar(accel) {
  const v = Number.isFinite(Number(accel)) ? Number(accel) : 0;
  const span = Math.max(-2, Math.min(2, v)) / 2 * 196;
  return span >= 0 ? [0, span] : [span, -span];
}

function durationText(seconds) {
  const minutes = Math.floor(Math.max(0, seconds) / 60);
  return minutes >= 60 ? [`${Math.floor(minutes / 60)}:${String(minutes % 60).padStart(2, '0')}`, ''] : [String(minutes), '분'];
}
export function tripHeadline(trip) {
  if (!trip) return [['주행 거리', '--', 'km'], ['주행 시간', '--', ''], ['평균 속도', '--', 'km/h']];
  const distance = trip.distance <= 0 ? '--' : (trip.distance / 1000).toFixed(1);
  const average = trip.moving > 0 && trip.avgKph > 0 ? String(displaySpeed(trip.avgKph)) : '--';
  const [tv, tu] = durationText(trip.duration);
  return [['주행 거리', distance, 'km'], ['주행 시간', tv, tu], ['평균 속도', average, 'km/h']];
}
export const tripAutoRatio = (trip) => (!trip || trip.moving <= 0 ? null : Math.max(0, Math.min(100, trip.autoRatio)));
export function tripExtras(trip) {
  if (!trip) return [];
  return [['최고 속도', trip.maxKph > 0 ? String(displaySpeed(trip.maxKph)) : '--', 'km/h'],
    ['급가속', String(trip.hardAccel | 0), '회'], ['급제동', String(trip.hardBrake | 0), '회']];
}

// ---------- vehicle card: the external HUD's ClusterHudVehicleSlot1..4 (cluster_layout2.vehicle_card_cells) ----------
export const VEHICLE_SLOT = Object.freeze({ AUTO: 0, EMPTY: 1, BATTERY: 2, COOLANT: 3, INTAKE: 4, GENERATOR: 5, FUEL: 6,
  OIL_LIFE: 7, OUTSIDE: 8, RPM: 9, TOP_SPEED: 10, HARD_ACCEL: 11, HARD_BRAKE: 12 });
export const VEHICLE_SLOT_PARAMS = Object.freeze(['ClusterHudVehicleSlot1', 'ClusterHudVehicleSlot2', 'ClusterHudVehicleSlot3', 'ClusterHudVehicleSlot4']);
export const VEHICLE_ICONS = Object.freeze({ 2: 'minus.plus.batteryblock.fill', 3: 'thermometer.variable', 4: 'wind', 5: 'bolt.car.fill',
  6: 'fuelpump.fill', 7: 'oilcan.fill', 8: 'thermometer.sun.fill', 9: 'gauge.with.needle.fill', 10: 'gauge.with.dots.needle.100percent',
  11: 'arrow.up.forward', 12: 'exclamationmark.brakesignal' });
const finite = (v) => (v === null || v === undefined || v === '' || !Number.isFinite(Number(v)) ? null : Number(v));

/** carState's display-only readings, as the HUD reads them (cluster_layout2.vehicle_info_from_car_state). cs is
 * LiveState.cs (care = vehicleCare, oat = outsideAirTemp, fuelGauge, rpm); canOutsideC fills a missing outside reading. */
export function vehicleInfo(cs, canOutsideC = null) {
  if (!cs) return null;
  const care = cs.care || {}, oat = cs.oat || {};
  let outside = oat.valid ? finite(oat.celsius) : null;
  if (outside === null) outside = finite(canOutsideC);
  let fuel = null, oil = null, battery = null, coolant = null, intake = null, generator = null;
  if (care.fuelLevelValid) { const l = finite(care.fuelLevel); fuel = l === null ? null : clampNum(l * 100, 0, 100); }
  if (care.engineValid) oil = finite(care.oilLifePercent);
  if (care.batteryValid) battery = finite(care.batteryVoltage);
  if (battery === null && care.systemVoltageValid) battery = finite(care.systemVoltage);
  if (care.engineTempValid) { coolant = finite(care.coolantTempC); intake = finite(care.intakeAirTempC); }
  if (care.generatorLoadValid) generator = finite(care.generatorLoadPercent);
  if (fuel === null) { const g = finite(cs.fuelGauge); if (g !== null && g > 0 && g <= 1) fuel = g * 100; }
  let rpm = finite(cs.rpm);
  if (rpm !== null && rpm <= 0) rpm = null;
  const info = { outside, fuel, oil, battery, coolant, intake, generator, rpm };
  return Object.values(info).every((v) => v === null) ? null : info;
}
const clampNum = (v, lo, hi) => Math.max(lo, Math.min(hi, v));
const gaugeOf = (g) => (g === null ? null : clampNum(g, 0, 1));

/** [label, value or null when the car does not report it, unit, gauge 0..1 or null] for one car item. */
export function carReading(item, info) {
  const v = (k) => (info ? info[k] ?? null : null), S = VEHICLE_SLOT;
  if (item === S.FUEL) { const x = v('fuel'); return ['연료', x === null ? null : String(roundHalfUp(x)), '%', x === null ? null : x / 100]; }
  if (item === S.OIL_LIFE) { const x = v('oil'); return ['오일 수명', x === null ? null : String(roundHalfUp(x)), '%', x === null ? null : x / 100]; }
  if (item === S.BATTERY) { const x = v('battery'); return ['배터리', x === null ? null : x.toFixed(1), 'V', x === null ? null : (x - 11.5) / (14.8 - 11.5)]; }
  if (item === S.COOLANT) { const x = v('coolant'); return ['냉각수', x === null ? null : String(roundHalfUp(x)), '°C', null]; }
  if (item === S.INTAKE) { const x = v('intake'); return ['흡기', x === null ? null : String(roundHalfUp(x)), '°C', null]; }
  if (item === S.GENERATOR) { const x = v('generator'); return ['발전기', x === null ? null : String(roundHalfUp(x)), '%', x === null ? null : x / 100]; }
  if (item === S.OUTSIDE) { const x = v('outside'); return ['바깥', x === null ? null : String(roundHalfUp(x)), '°C', null]; }
  if (item === S.RPM) { const x = v('rpm'); return ['엔진 회전', x === null ? null : roundHalfUp(x).toLocaleString('en-US'), 'rpm', null]; }
  throw new Error(`not a car reading: ${item}`);
}
// battery and the engine readings first (fuel also has its place in the status line), as on the external HUD
export const AUTO_READING_ORDER = Object.freeze([VEHICLE_SLOT.BATTERY, VEHICLE_SLOT.COOLANT, VEHICLE_SLOT.INTAKE,
  VEHICLE_SLOT.GENERATOR, VEHICLE_SLOT.FUEL, VEHICLE_SLOT.OIL_LIFE, VEHICLE_SLOT.RPM]);
const TRIP_ITEMS = [VEHICLE_SLOT.TOP_SPEED, VEHICLE_SLOT.HARD_ACCEL, VEHICLE_SLOT.HARD_BRAKE];
export function normalizeVehicleSlots(slots) {
  const values = Array.from({ length: 4 }, (_, i) => Number((slots || [])[i]));
  return values.map((v) => (Number.isInteger(v) && v >= 0 && v <= 12 ? v : VEHICLE_SLOT.AUTO));
}

/** { title, cells: [{ item, label, value, unit, gauge }], auto } under the four slots, by the HUD's rules (auto: every
 * slot is Auto, so the cells are the car's choice, not the driver's). All Auto: what
 * the car reports (battery first, up to four), or this drive's extremes when it reports nothing. Otherwise cell by cell:
 * a picked value ("--" when the car does not report it), Empty leaves the cell out, Auto takes the next reported
 * value no other cell picked. */
export function vehicleCardCells(info, trip, slots) {
  const S = VEHICLE_SLOT, picks = normalizeVehicleSlots(slots);
  const cell = (item, [label, value, unit, gauge]) => ({ item, label, value, unit, gauge: gaugeOf(gauge) });
  const tripCells = (() => {
    const extras = trip ? tripExtras(trip) : [['최고 속도', '--', 'km/h'], ['급가속', '--', '회'], ['급제동', '--', '회']];
    return Object.fromEntries(TRIP_ITEMS.map((item, i) => [item, cell(item, [...extras[i], null])]));
  })();
  if (picks.every((p) => p === S.AUTO)) {
    const readings = AUTO_READING_ORDER.map((item) => cell(item, carReading(item, info))).filter((c) => c.value !== null).slice(0, 4);
    if (readings.length) return { title: '차량', cells: readings, auto: true };
    return { title: '이번 주행 기록', cells: trip ? TRIP_ITEMS.map((item) => tripCells[item]) : [], auto: true };
  }
  const picked = new Set(picks);
  const pool = AUTO_READING_ORDER.filter((item) => !picked.has(item) && carReading(item, info)[1] !== null);
  const cells = [];
  let carCell = false;
  for (let slot of picks) {
    if (slot === S.EMPTY) continue;
    if (slot === S.AUTO) { if (!pool.length) continue; slot = pool.shift(); }
    if (tripCells[slot]) { cells.push(tripCells[slot]); continue; }
    const c = cell(slot, carReading(slot, info));
    cells.push({ ...c, value: c.value === null ? '--' : c.value });
    carCell = true;
  }
  return { title: carCell || !cells.length ? '차량' : '이번 주행 기록', cells, auto: false };
}

// ---------- layout ----------
// The HUD's own 1920 x 480 design is kept for very wide screens (the external HUD itself). Every other shape is a
// dashboard read in one order: left = this car (what openpilot does, speed and limit, set speed and gap, music at the
// bottom), middle = the road, right = the way (time, the next turn, the map, the remainder) or this drive.
// Zones carry no boxes; t scales the type.
export const COMPONENT_BOX = Object.freeze({
  speed: Object.freeze({ hud: { x: 90, y: 96, w: 420, h: 362 } }),
  card: Object.freeze({ hud: { x: 1412, y: 64, w: 488, h: 392 } }),
  music: Object.freeze({ compact: { x: 0, y: 0, w: 320, h: 84 } }),
});
export const SPEED_GROUP = COMPONENT_BOX.speed.hud;
export const CARD_GROUP = COMPONENT_BOX.card.hud;

/** Place a component box inside rect (x, y, w, h), scaled to fit (at most kMax) and aligned. */
export function fitBox(kind, variant, rect, { kMax = 1.25, alignX = 0.5, alignY = 0.5 } = {}) {
  const box = COMPONENT_BOX[kind][variant];
  const k = Math.max(0.05, Math.min(kMax, rect.w / box.w, rect.h / box.h));
  const tx = rect.x + (rect.w - box.w * k) * alignX - box.x * k;
  const ty = rect.y + (rect.h - box.h * k) * alignY - box.y * k;
  return { variant, box, tx, ty, k };
}

export const LAYOUT_BANDS = Object.freeze({ wide: 2.9, row: 1.5, tablet: 0.7 });
const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

/** Design canvas size and where each part goes, for a viewport of w x h CSS pixels. map: whether a navigation map
 * is showing (an upright phone then gives it a band above the music line). */
export function prettyLayout(w, h, { map = false } = {}) {
  w = Math.max(1, w); h = Math.max(1, h);
  const aspect = w / h;
  if (aspect >= LAYOUT_BANDS.wide) {
    // the HUD itself: 480 tall, the road widens or narrows between the two panels
    const H = 480, W = 480 * aspect, inner = Math.min(W, 2400), ox = (W - inner) / 2;
    return {
      kind: 'wide', W, H, scale: h / H, ui: 1,
      speed: { variant: 'hud', box: COMPONENT_BOX.speed.hud, tx: ox, ty: 0, k: 1 },
      card: { variant: 'hud', box: COMPONENT_BOX.card.hud, tx: ox + inner - 1920, ty: 0, k: 1 },
      music: fitBox('music', 'compact', { x: ox + 100, y: 12, w: 400, h: 68 }, { kMax: 0.8, alignX: 0 }),
      scene: sceneViewport(ox + 520, 0, inner - 1040, 480, 112),
      chip: { x: ox + inner / 2, y: 26, anchor: 'center' }, status: { x: ox + inner - 44, y: 44 }, info: { x: ox + inner / 2, y: 434 },
      alert: { cx: ox + inner / 2, top: null },
    };
  }
  if (aspect >= LAYOUT_BANDS.row) {
    // landscape (3:2 .. 2.9:1: head units such as 1920 x 1280, 16:9 screens, phones on their side): two panels, as
    // on a car's own screen. Left, driving: an instrument strip (state, speed and limit, set speed, gap, gears) over
    // a wide road. Right, the way: the clock, the map with the next turn laid over it, the remainder, the music.
    // A taller screen gets a taller drawing (480 on a phone on its side, up to 640 at 3:2), so type and cars stay
    // the size they are on a phone and the room goes to space.
    const H = Math.round(clamp(480 + (2.2 - aspect) * 230, 480, 640)), W = H * aspect;
    const m = clamp(0.035 * W, 24, 40), gap = clamp(0.03 * W, 20, 36), lw = Math.round(W * 0.48);
    const stripH = Math.round(clamp(0.37 * H, 180, 236));
    const a = { x: m, y: 0, w: lw - m - 12, h: stripH }, c = { x: lw + gap, y: 0, w: W - lw - gap - m, h: H - 8 };
    // the road's own sky starts under the speed, so its horizon sits just below the strip
    const scene = sceneViewport(0, stripH - 60, lw, H - stripH + 60);
    return { kind: 'row', W, H, scale: h / H, ui: 0.85, t: 1, a, c, scene, music: { x: c.x, y: H - 30, w: c.w },
      status: { x: W - m, y: 44 }, alert: { cx: lw / 2, top: stripH + 2 } };   // status: the HUD's clock corner
  }
  if (aspect >= LAYOUT_BANDS.tablet) {
    // squarish: this car and the way side by side on top, the road below, music along the bottom
    const W = 800, H = 800 / aspect, top = clamp(0.4 * H, 270, 340);
    const scene = sceneViewport(0, top - 8, W, H - top + 8 - 56);
    return { kind: 'tablet', W, H, scale: w / W, ui: 0.85, t: 1, a: { x: 32, y: 0, w: 340, h: top }, c: { x: 420, y: 0, w: 348, h: top },
      scene, music: { x: 32, y: H - 30, w: W - 64 }, alert: { cx: W / 2, top: top + 8 } };
  }
  // a phone held upright: this car and the next turn on top, the road, the map (when there is one) and music below
  const W = 600, H = 600 / aspect, top = 268;
  const mapH = map ? clamp(0.22 * H, 170, 320) : 0;
  const bottom = H - 50 - (mapH ? mapH + 14 : 0);
  const scene = sceneViewport(0, top - 8, W, bottom - top + 8);
  return { kind: 'portrait', W, H, scale: w / W, ui: 0.85, t: 1, a: { x: 24, y: 0, w: 290, h: top }, c: { x: 330, y: 0, w: 246, h: top },
    scene, mapRect: mapH ? { x: 24, y: bottom + 10, w: W - 48, h: mapH } : null, music: { x: 24, y: H - 28, w: W - 48 },
    alert: { cx: W / 2, top: top + 8 } };
}

// ---------- navigation map: where our car is in the picture ----------
// Navigation apps draw our position in the middle of the area they think is visible, and Android Auto keeps the
// left of the screen for its route card, so in the relayed picture the marker sits right of centre and low
// (Naver: about 67 % across, 87 % down). Naver's marker is a solid blue disc with a white arrow: find it, and
// crop the map around it. Without one (TMAP draws a small dim arrow near the picture's middle) the crop stays central.
export const MAP_ANCHOR_DEFAULT = Object.freeze({ x: 0.5, y: 0.62 });
export const MARKER_SAMPLE_W = 320;

const markerBlue = (r, g, b) => b >= 180 && r <= 120 && g >= 70 && g <= 175 && b - r >= 100 && b - g >= 50;

/** The position marker's centre as fractions of the frame, or null. rgba is a w x h RGBA byte array (a small copy
 * of the frame, about MARKER_SAMPLE_W wide). Shrunk that far the marker's white arrow and rim break its blue into
 * bits, so it is found as the square (7.5 % of the height) holding the most saturated blue: at least 15 % of it,
 * and alone (a wide blue area, such as a blue card, is not a marker). Pale blue (water) does not count. */
export function findPositionMarker(rgba, w, h) {
  const s = Math.max(5, Math.round(0.075 * h)), W = w + 1;
  const I = new Int32Array(W * (h + 1));
  for (let y = 0; y < h; y++) {
    let row = 0;
    for (let x = 0; x < w; x++) {
      const i = (y * w + x) * 4;
      if (markerBlue(rgba[i], rgba[i + 1], rgba[i + 2])) row += 1;
      I[(y + 1) * W + x + 1] = I[y * W + x + 1] + row;
    }
  }
  const sum = (x0, y0, x1, y1) => {
    x0 = clamp(Math.round(x0), 0, w); x1 = clamp(Math.round(x1), 0, w); y0 = clamp(Math.round(y0), 0, h); y1 = clamp(Math.round(y1), 0, h);
    return I[y1 * W + x1] - I[y0 * W + x1] - I[y1 * W + x0] + I[y0 * W + x0];
  };
  let best = 0, bx = 0, by = 0;
  const least = Math.max(1, 0.15 * s * s);
  for (let y = 0; y + s <= h; y++) for (let x = 0; x + s <= w; x++) {
    const c = sum(x, y, x + s, y + s);
    if (c >= least && c > best && sum(x - s / 2, y - s / 2, x + s * 1.5, y + s * 1.5) <= 1.6 * c) { best = c; bx = x; by = y; }
  }
  if (!best) return null;
  let cx = 0, cy = 0, n = 0;
  for (let y = by; y < by + s; y++) for (let x = bx; x < bx + s; x++) {
    const i = (y * w + x) * 4;
    if (markerBlue(rgba[i], rgba[i + 1], rgba[i + 2])) { cx += x + 0.5; cy += y + 0.5; n += 1; }
  }
  return { x: cx / n / w, y: cy / n / h };
}

/** The part of a vw x vh frame to draw into a rw x rh card: it covers the card, and the anchor (fractions of the
 * frame) is as close to the card's centre as the frame's edges allow. By default it never zooms past covering:
 * the phone's map (960x540 from TMAP Bridge, its labels and signs drawn for a car screen) already reads large, and
 * zooming in to centre our marker made it far too big (2026-11-30). With maxZoom > 1 a wide card zooms in until
 * the marker can sit in the middle across. Upward there is little room (apps draw our car near the bottom), so
 * the marker stays as high as it gets. Returns the source rectangle. */
export const MAP_MAX_ZOOM = 1;
export function mapCrop(vw, vh, rw, rh, anchor = MAP_ANCHOR_DEFAULT, maxZoom = MAP_MAX_ZOOM) {
  const k = Math.max(rw / vw, rh / vh), fw = Math.min(vw, rw / k), fh = Math.min(vh, rh / k);
  const room = 2 * Math.min(anchor.x, 1 - anchor.x) * vw;
  const z = clamp(room > 0 ? fw / room : maxZoom, 1, maxZoom), sw = fw / z, sh = fh / z;
  const sx = clamp(anchor.x * vw - sw / 2, 0, vw - sw), sy = clamp(anchor.y * vh - sh / 2, 0, vh - sh);
  return { sx, sy, sw, sh };
}
