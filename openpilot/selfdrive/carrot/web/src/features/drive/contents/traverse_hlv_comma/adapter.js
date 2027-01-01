// What HLV mode (../traverse_hlv, copied as it is) is told on a car without the sensors and the Jetson it was made for.
// - The cars around us: the comma places them from its own cameras' pictures (server/features/around_cars.py, the same
//   ones as on the external monitor) and sends them as "aroundCars" on /ws/viz?navi=1&cars=1.
// - The blind spot: carState.blindspotApproach, where no 0x142 reaches the comma (the Trailblazer: the B1 board).
// - The light ahead from the navigation over Bluetooth ("trafficLight").
// - Which light it is: the driving model's wish to stand (trafficState 1) is red there, also where it stands for the car ahead
//   and the light is green (a photo of 2027-01-01). Here whoever sees or is told of a green one is believed first.
// - Our car: it has models of a Traverse, a Bolt and an Elantra. A Trailblazer has one of its own here (tools/gen_ego_trailblazer.py),
//   and lamps like the Elantra's: what the comma reports, amber turn signals, braking beside them.
// This bundle has modules of its own, so nothing here reaches pretty mode or the 3D view.
import { approachFrame } from '../traverse_live/bsm_cars.js';
import { BSM_ADDR, BSM_BUS } from '../traverse_hlv/bsm_cars.js';
import { FfsdMotion } from '../traverse_hlv/ffsd_motion.js';
import { Road3d } from '../traverse_hlv/ffsd_road3d.js';
import { TraverseLiveLink } from '../traverse_hlv/link.js';
import { LiveState, soundOthers } from '../traverse_hlv/state.js';

export const AROUND_FRESH_S = 0.7;      // it comes 5 times a second
const LIGHT_FRESH_S = 3, LAMPS = new Set(['red', 'left', 'green', 'right', 'uturn']);
const OVER_S = 1;                       // its seconds are whole ones: so much later it is over for sure
const EARLY_S = 3, STANDS_MPS = 0.3, BEHIND_M = 15;
const RADAR_AHEAD_M = 1.6;              // ffsd_motion.js puts a lead so much further ahead, where the camera is
const text = new TextDecoder();

/** One message: { cars: [as roadMarks.others], lead: { x, y } | null }, or null. */
export function readAround(d) {
  if (!d || !Array.isArray(d.cars)) return null;
  const { x, y } = d.lead || {};
  return { cars: soundOthers(d.cars), lead: x > 0 && x < 200 && Math.abs(y) < 60 ? { x, y } : null };
}
/** A radar or camera of the car's own tells of the others: then it alone does. */
const sensed = (st, t) => !!st.frame(1, 0x420, t, 1);

const before = { raw: TraverseLiveLink.prototype.onRaw, path: TraverseLiveLink.prototype.path, car: LiveState.prototype.onCarState,
  frame: LiveState.prototype.frame, others: FfsdMotion.prototype.others, update: FfsdMotion.prototype.update };

/** The newest of each that is no cereal service; one view at a time is open. */
const extra = { around: null, aroundAt: -99, light: null, lightAt: -99 };
export function hear(name, data, t) {
  if (name === 'aroundCars') { const around = readAround(data); if (around) { extra.around = around; extra.aroundAt = t; } }
  else if (name === 'trafficLight' && LAMPS.has(data?.lamp)) { extra.light = data; extra.lightAt = t; }
}

TraverseLiveLink.prototype.path = function path(kind) { const at = before.path.call(this, kind); return kind === 'viz' && this.navi ? `${at}&cars=1` : at; };
TraverseLiveLink.prototype.onRaw = function onRaw(u8, t) {
  const n = u8[0], name = text.decode(u8.subarray(1, 1 + n));
  if (name !== 'aroundCars' && name !== 'trafficLight') { before.raw.call(this, u8, t); return; }
  try { hear(name, JSON.parse(text.decode(u8.subarray(1 + n))), t); } catch (_) { /* nothing to read */ }
};

LiveState.prototype.onCarState = function onCarState(c, t, made) {
  before.car.call(this, c, t, made);
  if (c) { this.approach = approachFrame(c.blindspotApproach); this.approachAt = t; }
};
LiveState.prototype.frame = function frame(bus, addr, t, maxAge) {
  const own = before.frame.call(this, bus, addr, t, maxAge);
  return own || bus !== BSM_BUS || addr !== BSM_ADDR || !this.approach || t - this.approachAt > 0.5 ? own : this.approach;
};

/** The navigation's light now, or null. left: its seconds when it was sent, ts: when the comma got it, by its own clock.
 * Over Bluetooth the distance is the one to the next turn, and a light nearer than that would be taken for one too far away to show. */
function toldLight(t) {
  const light = extra.light, since = t - extra.lightAt, left = Number(light?.left ?? light?.remain) || 0;
  if (!light || since >= LIGHT_FRESH_S || since > left + OVER_S) return null;
  return { lamp: light.lamp, seconds: Math.max(0, Math.round(left - since)), distance: light.source === 'navdy' ? 0 : Number(light.distance) || 0, at: extra.lightAt - (Number(light.age) || 0), made: Number(light.ts) || 0 };
}
/** What is known of the light, without what is not about it. */
export function roadLight(road, lead) {
  const { plan } = road, green = plan?.observed === 2;
  let { navi } = road;
  if (green && navi?.lamp === 'red' && navi.seconds > 0 && navi.seconds <= EARLY_S) navi = null;      // its clock is a little late
  if (plan?.traffic !== 1 || plan.observed === 1) return { ...road, navi };
  const behind = lead && lead.forward < BEHIND_M && Math.abs(road.speed) < STANDS_MPS;
  return green || navi?.lamp === 'green' || behind ? { ...road, navi, plan: { ...plan, traffic: 0 } } : { ...road, navi };
}

const ownModel = Road3d.prototype.own;
/** Which car we are, asked for once it is known to be none of its own three; again with its next question if nobody answers. */
const car = { trailblazer: false, state: '' };
export async function askCar(ask = globalThis.fetch) {
  if (car.state) return;
  car.state = 'asked';
  try {
    const r = await ask('/api/params_bulk?names=CarName', { cache: 'no-store' }), name = r.ok ? (await r.json())?.values?.CarName : null;
    car.state = name ? 'known' : ''; car.trailblazer = String(name || '').startsWith('CHEVROLET_TRAILBLAZER');
  } catch (_) { car.state = ''; }
}
Object.defineProperty(LiveState.prototype, 'egoModel', { configurable: true,
  get() { return this.egoModelTold === 'generic' && car.trailblazer ? 'elantra' : this.egoModelTold; },
  set(model) { this.egoModelTold = model; if (model === 'generic') askCar(); } });
Road3d.prototype.own = function own(state) { return car.trailblazer && state?.model === 'elantra' ? this.want('ego_trailblazer') : ownModel.call(this, state); };

FfsdMotion.prototype.update = function update(input, st, t, types) {
  const lead = input.lead;
  if (input.road) input.road = roadLight({ ...input.road, navi: input.road.navi || toldLight(t) }, lead);
  this.around = t - extra.aroundAt < AROUND_FRESH_S && !sensed(st, t) ? extra.around : null;
  // while we hardly move the driving model may put the car ahead where there is none: it is the one the picture shows
  if (this.around?.lead && lead && !lead.radar && !lead.held) input.lead = { ...lead, forward: Math.max(0.1, this.around.lead.x - RADAR_AHEAD_M), lateral: this.around.lead.y };
  return before.update.call(this, input, st, t, types);
};
FfsdMotion.prototype.others = function others(marks, t) {
  const seen = before.others.call(this, marks, t);
  if (seen || !this.around || this.aroundHeard === this.around) return seen;
  this.aroundHeard = this.around;
  return { at: Math.min(t, extra.aroundAt), all: this.around.cars };      // placed for the moment they were sent
};
