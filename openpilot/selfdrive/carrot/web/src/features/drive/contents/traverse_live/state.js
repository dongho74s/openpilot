// Ported from the Traverse Live phone app (~/Documents/traverse-viz-app/web/src/state.js, 2026-11-05); keep in sync.
// Live vehicle state fed by the comma streams, and the GM camera/radar CAN decoding (ported from drive_viz render.py / render2.py).
// World frame everywhere: x forward (m, from the comma camera), y left, z up.
import { readRear } from './pretty_reverse.js';

const GEAR = { park: 'P', drive: 'D', reverse: 'R', neutral: 'N', sport: 'D', low: 'D', manumatic: 'D', eco: 'D', brake: 'D' };

// The comma forwards CAN in 100 ms batches: a frame can be up to one batch older when it is drawn than on the car.
const CAN_BATCH_SLACK = 0.12;
export const NAVI_FRESH_S = 4; // local receive times, shared by the route and the phone's instruction

function modelLead(l) {
  // The live snapshot sends each lead's first sample as a scalar; replay
  // data carries the prediction arrays. Accept both shapes.
  const first = (value) => Number(Array.isArray(value) ? value[0] : value);
  const x = first(l?.x), y = first(l?.y), v = first(l?.v), prob = Number(l?.prob);
  return Number.isFinite(x) && Number.isFinite(y) && Number.isFinite(prob) ? { prob, x, y, v: Number.isFinite(v) ? v : null } : null;
}

export function signed(v, bits) { return (v & (1 << (bits - 1))) ? v - (1 << bits) : v; }

export class LiveState {
  constructor() {
    this.cs = {}; this.sd = {}; this.cc = {}; this.md = null; this.rs = {}; this.cm = null; this.cn = null;
    this.lp = null;                    // longitudinalPlan: { prepareKind } (signalPrepareKind, 0 none / 1 yellow / 2 red)
    this.ps = null;                    // peripheralState: { voltageV } (the panda's 12 V measurement, for the vehicle card battery)
    this.can = new Map();                 // (bus << 16 | addr) -> { t, d }
    this.turnSeen = [0, -99];             // [code, t] last 0x427 turn code >= 2
    this.dist = 0; this.lastT = null;
    this.maneuver = null;             // navInstructionCarrot: { raw, received, last, driven } (phone maneuver distance)
    this.rx = { raw: -99, can: -99, model: -99, carrotMan: -99, carrotNavi: -99, longitudinalPlan: -99, peripheralState: -99, vehicleClass: -99, trafficLight: -99, rearPark: -99, around: -99 };
    this.around = [];         // aroundCars: the cars the comma's own cameras see (server/features/around_cars.py)
    this.tl = null;  // Bluetooth/navdy traffic light {lamp, remain, distance, source, ageS} via /ws/viz
    this.vehicleClass = [];   // display-only kind shadow boxes {kind,cx,w,conf} (image fractions)
  }
  onCarState(c, t) {
    if (!c) return;
    this.cs = {
      v: c.vEgo ?? 0, a: c.aEgo ?? 0, lb: !!c.leftBlinker, rb: !!c.rightBlinker, hz: !!c.hazardLights,
      lbs: !!c.leftBlindspot, rbs: !!c.rightBlindspot, brake: !!c.brakePressed,
      gear: GEAR[String(c.gearShifter || '').toLowerCase()] || '-',
      gearStep: Number.isInteger(c.gearStep) && c.gearStep >= 1 && c.gearStep <= 9 ? c.gearStep : 0,
      cen: !!c.cruiseState?.enabled, cspdKph: Number(c.vCruiseCluster) || 0,
      // Carrot web 3D view extras
      sa: Number.isFinite(Number(c.steeringAngleDeg)) ? Number(c.steeringAngleDeg) : 0,
      gas: !!c.gasPressed, steerPressed: !!c.steeringPressed, standstill: !!c.standstill,
      // stock camera own-lane markings as card publishes them for Navdy: [left, right], -1 unknown / 0 dashed / 1 solid
      slm: c.stockLaneMarkings?.supported ? [c.stockLaneMarkings.left, c.stockLaneMarkings.right] : null,
      // pretty mode: the cluster speed and the car's own follow-gap setting (1..4, 0 unknown)
      vc: Number.isFinite(Number(c.vEgoCluster)) && Number(c.vEgoCluster) > 0 ? Number(c.vEgoCluster) : null,
      gap: Number(c.pcmCruiseGap) >= 1 && Number(c.pcmCruiseGap) <= 4 ? Number(c.pcmCruiseGap) : 0,
      // pretty mode's vehicle card: the display-only readings the HUD's vehicle card shows
      care: c.vehicleCare || null, oat: c.outsideAirTemp || null, fuelGauge: Number(c.fuelGauge), rpm: Number(c.engineRpm),
      // pretty mode's ego lamps (Bolt/Traverse): CAN readiness and the BCM brake-lamp state when it is known;
      // the hazard switch itself is hz above (Traverse BCM 0x140; both blinkers stay off then)
      canReady: c.canValid !== false && !c.canTimeout,
      brakeLamp: c.brakeLightsValid ? !!c.brakeLights : null,
      // blind-spot approach per side (Traverse 0x142 / Trailblazer B1 sniffer, via card.py): the
      // pretty mode's beside/behind cars; the 0x142 CAN frame itself never reaches a Trailblazer
      bsmApproach: c.blindspotApproach?.valid ? c.blindspotApproach : null,
    };
    this.rx.raw = t;
  }
  onSelfdrive(s) {
    if (!s) return;
    const personality = Number.isFinite(Number(s.personality)) ? Number(s.personality) : null;
    this.sd = { a1: s.alertText1 || '', a2: s.alertText2 || '', en: !!s.enabled, state: String(s.state || ''),
      exp: !!s.experimentalMode, personality, alertStatus: Number(s.alertStatus) || 0, alertSize: Number(s.alertSize) || 0 };
  }
  onCarControl(c) { if (c) this.cc = { lat: !!c.latActive, lon: !!c.longActive }; }
  // navigation (next turn, road speed limit, arrival); only the pretty mode draws it.
  // carrotNavi: the Carrot Navi receiver (navigation apps without Navdy, TMAP Bridge relaying Android Auto);
  // carrotMan: the fallback (Navdy, or an app posting to carrot_man with network input selected).
  // An explicitly invalid carrotNavi clears the last route at once (c null), like navInstructionCarrot.
  onCarrotNavi(c, t) { this.cn = c; this.rx.carrotNavi = c ? t : -99; }
  onTrafficLight(c, t) { this.tl = c; this.rx.trafficLight = c ? t : -99; }
  onRearPark(c, t) { this.rear = readRear(c); this.rx.rearPark = this.rear ? t : -99; }
  onCarrotMan(c, t) {
    if (!c) return;
    const prev = this.cm;
    if (prev && (prev.externalNavigationSource !== c.externalNavigationSource || prev.nTBTTurnType !== c.nTBTTurnType ||
        prev.szTBTMainText !== c.szTBTMainText || t - this.rx.carrotMan >= NAVI_FRESH_S ||
        !(c.externalNavigationActive || c.activeCarrot >= 2))) {
      this.maneuver = null;
    }
    this.cm = c; this.rx.carrotMan = t;
  }
  onNavInstructionCarrot(c, t) {
    const raw = c?.maneuverDistance;
    if (!Number.isFinite(raw) || raw <= 0) { this.maneuver = null; return; }
    const m = this.maneuver;
    // carrot_serv republishes a distance many times between phone updates. Repeats are heartbeats,
    // not a new starting distance. Match the external HUD's PhoneManeuverDistance.
    if (!m || m.raw !== raw || t - m.received >= NAVI_FRESH_S) {
      this.maneuver = { raw, received: t, last: t, driven: 0 };
    } else m.received = t;
  }
  phoneManeuverDistance(t) {
    const m = this.maneuver;
    if (!m || t - m.received >= NAVI_FRESH_S) return 0;
    if (t - this.rx.raw < 0.5 && Number.isFinite(this.cs.v)) {
      m.driven += Math.max(0, this.cs.v) * Math.min(0.5, Math.max(0, t - m.last));
    }
    m.last = t;
    return Math.max(0, Math.round(m.raw - m.driven));
  }
  // the planner's signal stop preparation colour, for the pretty mode's traffic-light HUD yellow lamp
  onLongitudinalPlan(lp, t) { if (lp) { this.lp = { prepareKind: Number(lp.signalPrepareKind) || 0 }; this.rx.longitudinalPlan = t; } }
  // the panda's 12 V measurement (mV), for the pretty mode's vehicle-card battery
  onPeripheralState(ps, t) {
    if (!ps) return;
    const mv = Number(ps.voltage);
    this.ps = { voltageV: Number.isFinite(mv) && mv > 0 ? mv / 1000 : null };
    this.rx.peripheralState = t;
  }
  onRadar(r) {
    const l = r?.leadOne;
    this.rs = l ? { st: !!l.status, d: l.dRel ?? 0, vr: l.vRel ?? 0, vl: Number.isFinite(l.vLead) ? l.vLead : null, radar: !!l.radar,
      y: Number.isFinite(l.yRel) ? l.yRel : 0 } : {};
    // every surrounding car radard tracks (the stock UI's lead groups), so pretty mode can draw
    // the cars ahead in the next lanes and the second car in ours, not only the lead. yRel is
    // left-positive here; prettyInput flips it. Empty on a radarless car (the Trailblazer).
    const surround = [];
    for (const group of ['leadsLeft', 'leadsCenter', 'leadsRight', 'leadsLeft2', 'leadsRight2', 'leadsCutIn']) {
      (Array.isArray(r?.[group]) ? r[group] : []).forEach((lead, i) => {
        if (!lead?.status || !Number.isFinite(lead.dRel) || !Number.isFinite(lead.yRel)) return;
        surround.push({ key: Number.isInteger(lead.radarTrackId) && lead.radarTrackId >= 0
            ? `R${lead.radarTrackId}` : `${group}${i}`,
          d: lead.dRel, y: lead.yRel,
          vl: Number.isFinite(lead.vLead) ? lead.vLead : null, vr: Number.isFinite(lead.vRel) ? lead.vRel : 0 });
      });
    }
    if (r?.leadTwo?.status && Number.isFinite(r.leadTwo.dRel) && Number.isFinite(r.leadTwo.yRel)) {
      surround.push({ key: 'L2', d: r.leadTwo.dRel, y: r.leadTwo.yRel,
        vl: Number.isFinite(r.leadTwo.vLead) ? r.leadTwo.vLead : null,
        vr: Number.isFinite(r.leadTwo.vRel) ? r.leadTwo.vRel : 0 });
    }
    this.rs.surround = surround;
  }
  onModel(m, t) {
    if (!m || !Array.isArray(m.laneLines) || m.laneLines.length !== 4) return;
    const xy = (l) => [Array.from(l?.x || []), Array.from(l?.y || [])];
    this.md = {
      ll: m.laneLines.map(xy), lp: Array.from(m.laneLineProbs || [0, 0, 0, 0]),
      re: (m.roadEdges || []).map(xy), path: xy(m.position),
      // planned acceleration per model point (same index as path), for the path's braking gradient
      accel: Array.from(m.acceleration?.x || []),
      // the model's own first lead (x from the camera, y right-positive), for cars without a radar lead
      lead: modelLead(m.leadsV3?.[0]),
      // every model lead, so adjacent-lane cars ahead can be drawn too
      leads: (Array.isArray(m.leadsV3) ? m.leadsV3 : []).map(modelLead),
    };
    this.rx.model = t;
  }
  onVehicleClass(dets, t) {
    this.vehicleClass = Array.isArray(dets) ? dets.filter((d) => d && d.kind in VEHICLE_CLASS_WIDTH_M
      && Number.isFinite(d.cx) && Number.isFinite(d.w)) : [];
    this.rx.vehicleClass = t;
  }
  // kind for a drawn car, or null when the shadow is stale/absent (draw a car); who is seen as a person at the place of
  // a vehicle this fast (m/s over the ground) rides a motorcycle
  kindFor(forward, lateral, t, speed = null) {
    const kind = t - this.rx.vehicleClass <= 1.5 ? vehicleClassKind(this.vehicleClass, forward, lateral) : null;
    return kind === 'ped' && speed !== null && Math.abs(speed) > RIDES_MPS ? 'moto' : kind;
  }
  onAroundCars(d, t) {
    this.around = (Array.isArray(d?.cars) ? d.cars : []).filter((c) => c && c.kind in VEHICLE_CLASS_WIDTH_M
      && Number.isFinite(c.x) && Number.isFinite(c.y) && Number.isFinite(c.speed));
    this.rx.around = t;
  }
  // the cars the comma's cameras place, where they are now; none when they are stale or the car has a front camera
  // of its own that tells of the others (the GM objects of a Traverse)
  aroundCars(t) {
    const age = t - this.rx.around;
    if (!(age < AROUND_FRESH_S) || this.frame(1, 0x420, t, 1)) return [];
    return this.around.map((c) => ({ ...c, x: c.x + (c.speed - (this.cs.v || 0)) * Math.max(0, age) }));
  }
  onCanFrames(frames, t) {
    for (const f of frames) {
      const ft = t - f.age;
      this.can.set((f.bus << 16) | f.addr, { t: ft, d: f.d });
      if (f.bus === 1 && f.addr === 0x427 && f.d.length === 8) {
        const code = ((f.d[3] & 3) << 1) | (f.d[4] >> 7);
        if (code >= 2) this.turnSeen = [code, ft];
      }
    }
    this.rx.can = t;
  }
  advance(t) {
    if (this.lastT !== null) this.dist += (this.cs.v || 0) * Math.max(0, Math.min(0.2, t - this.lastT));
    this.lastT = t;
  }
  frame(bus, addr, t, maxAge = 0.3) {
    const x = this.can.get((bus << 16) | addr);
    return x && t - x.t <= maxAge + CAN_BATCH_SLACK ? x.d : null;
  }
}

// ---------- GM front camera objects (F_Vision_Obj_Track, bus 1) ----------
export function visionObjects(st, t) {
  const objs = []; let cipv = 0;
  const h = st.frame(1, 0x420, t);
  if (h) cipv = (h[3] >> 1) & 0x3F;
  const addrs = [0x421, 0x422, 0x423, 0x424, 0x425, 0x426, 0x441, 0x442, 0x443, 0x444, 0x445, 0x446];
  for (const a of addrs) {
    const d = st.frame(1, a, t, 0.15);
    if (!d || d.length !== 8) continue;
    const oid = d[0] >> 2;
    if (oid === 0) continue;
    const typ = (d[1] >> 3) & 0xF;
    const az = signed(((d[1] & 7) << 7) | (d[2] >> 1), 10) * 0.1 * Math.PI / 180;
    const rng = (((d[2] & 1) << 11) | (d[3] << 3) | (d[4] >> 5)) * 0.1;
    if (rng < 1) continue;
    objs.push({ id: oid, type: [1, 2, 3, 4].includes(typ) ? typ : 1, x: rng * Math.cos(az), y: rng * Math.sin(az),
      w: (d[7] & 0x3F) * 0.25, cipv: oid === cipv && a === 0x421, oncoming: (d[1] >> 7) === 0 });
  }
  return objs;
}

// camera objects + moving radar targets that the camera does not already cover
export function detections(st, t) {
  const vis = visionObjects(st, t);
  const dets = vis.map((o) => ({ key: 'v' + o.id, src: 'v', type: o.type, x: o.x, y: o.y, w: o.w, cipv: o.cipv, oncoming: o.oncoming }));
  for (let a = 0x461; a < 0x475; a++) {
    const d = st.frame(1, a, t, 0.25);
    if (!d || d.length !== 8) continue;
    const meas = d[0] >> 6, oid = d[7] & 0x3F;
    if (meas === 0 || oid === 0) continue;
    const rng = (((d[0] & 0x3F) << 5) | (d[1] >> 3)) * 0.125;
    const dyn = (d[4] >> 4) & 7, conf = d[6] & 3;
    const az = signed(((d[4] & 0xF) << 8) | d[5], 12) * 0.125 * Math.PI / 180;
    if (rng > 140 || conf < 2 || ![2, 3, 4].includes(dyn)) continue;
    const x = rng * Math.cos(az) + 1.6, y = rng * Math.sin(az);
    if (vis.some((o) => Math.abs(o.x - x) < 5 && Math.abs(o.y - y) < 1.8)) continue;
    dets.push({ key: 'r' + oid, src: 'r', type: 0, x, y, w: 1.8, cipv: false, oncoming: dyn === 4 });
  }
  return dets;
}

// stock camera lane marking types for [left-left, left, right, right-right] (0x352/0x350/0x354/0x355)
export function laneTypes(st, t) {
  const d352 = st.frame(1, 0x352, t), d350 = st.frame(1, 0x350, t);
  let lt = d352 ? (d352[6] >> 3) & 7 : 0, rt = d352 ? d352[6] & 7 : 0;
  if (d350) { if ((d350[0] >> 2) & 1) lt = 0; if (d350[0] & 1) rt = 0; }
  // own lane: same source as Navdy (carState.stockLaneMarkings) when it knows; CAN code otherwise (also keeps other codes)
  const slm = st.cs.slm, fromCs = (v, raw) => (v === 1 ? 1 : v === 0 ? 2 : raw);
  if (slm) { lt = fromCs(slm[0], lt); rt = fromCs(slm[1], rt); }
  const d354 = st.frame(1, 0x354, t), d355 = st.frame(1, 0x355, t);
  return [d354 ? (d354[0] >> 2) & 7 : 0, lt, rt, d355 ? (d355[0] >> 2) & 7 : 0];
}

export function leadLights(st, t) {
  const d427 = st.frame(1, 0x427, t);
  const brake = d427 ? ((d427[4] >> 5) & 3) === 2 : false;
  const [code, last] = st.turnSeen;
  return { brake, turn: t - last < 1.2 ? code : 0 };
}

// ---------- vehicle-kind shadow (comma camera detector, display only) ----------
// Mirror of vehicle_class_shadow.match_kind: bearing + plausible width at range.
// Road camera focal 2648 px on 1928 width; lateral is right-positive here.
export const VEHICLE_CLASS_FOCAL_FRAC = 2648 / 1928;
const RIDES_MPS = 4, AROUND_FRESH_S = 0.7;   // aroundCars comes 5 times a second
const VEHICLE_CLASS_WIDTH_M = { car: 1.8, truck: 2.45, moto: 0.8, ped: 0.6 };
export function vehicleClassKind(dets, forward, lateral) {
  if (!(forward > 1 && forward <= 90) || !Array.isArray(dets)) return null;
  const u = 0.5 + VEHICLE_CLASS_FOCAL_FRAC * lateral / forward;
  let best = null, bestErr = 0.06;
  for (const d of dets) {
    if (!d || !(d.kind in VEHICLE_CLASS_WIDTH_M)) continue;
    const err = Math.abs(d.cx - u);
    if (err >= bestErr) continue;
    const widthM = d.w * forward / VEHICLE_CLASS_FOCAL_FRAC;
    if (!(widthM >= VEHICLE_CLASS_WIDTH_M[d.kind] / 2.2 && widthM <= VEHICLE_CLASS_WIDTH_M[d.kind] * 2.2)) continue;
    best = d.kind; bestErr = err;
  }
  return best;
}
