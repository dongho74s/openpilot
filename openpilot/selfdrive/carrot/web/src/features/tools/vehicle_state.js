// Vehicle state page (tools tab): live GM readings decoded in the browser from the /ws/viz_can CAN batch.
// Display plus comfort buttons (seat heat/vent, front/rear defrost via rx14 B1, 2026-12-25); nothing else is sent to the car. Every formula mirrors an existing decoder or the DBC
// (gm_global_a_powertrain_volt.dbc, big-endian signals), and each was checked against route 00000118
// bus-0 frames (parked seg0, driving seg5/15) on 2026-12-22:
//   0x3E9 ECMVehicleSpeed: VehicleSpeed bits15-0 x0.01 mph (seg5 max 38.2 mph = 61 km/h, wheel speeds agree)
//   0xC9  ECMEngineStatus: EngineRPM bytes1-2 BE x0.25, EngineTPS byte4 x100/255 %, CruiseMainOn bit29,
//         BrakePressed bit40, Standstill bit2, CruiseActive bits31-30
//   0x1C4 AcceleratorPedal2: byte5 / 254 (carstate ret.gas), CruiseState bits15-13
//   0xF1  EBCMBrakePedalPosition: byte1 / 0xD0 (carstate ret.brake), BrakePressed bit1
//   0xBE  ECMAcceleratorPos: BrakePedalPos byte1 raw (carstate brake threshold 10)
//   0x1E5 PSCMSteeringAngle: SteeringWheelAngle bits15-0 signed x0.0625 deg (seg0 -12.6 deg parked),
//         SteeringWheelRate bits27-16 signed deg/s
//   0x184 PSCMStatus: LKADriverAppldTrq bits50-40 signed x0.01 Nm, LKATotalTorqueDelivered bits2.. signed
//         x0.01 Nm, HandsOffSWDetectionStatus bit21
//   0x1E9 EBCMVehicleDynamic: LateralAcceleration bits3.. signed x0.161 m/s2, YawRate bits35-24 signed
//         x0.625 deg/s (sharp low-speed turn in seg5 reaches -286 deg/s with -299 deg steering: plausible)
//   0x348/0x34A EBCMWheelSpdFront/Rear: 16-bit BE x0.0311 km/h each (carstate wheelSpeeds), rear dir bits
//   0x12A BCMDoorBeltStatus: door bits 9/10/8/23, belt bits 12/53, byte3 system voltage x0.125 V
//         (vehicle_care.decode_system_voltage; seg0 13.5 V, seg15 14.0 V)
//   0x140 BCMTurnSignals: TurnSignals bits19-18 (1 left, 2 right), HighBeamsActive bit7, Intellibeam bit13
//   0x17D ESPStatus: TractionControlOn bit5
//   0x230 EPBStatus: EPBClosed bit12; 0x1E1 ASCMSteeringButton: ParkBrakeEngaged bit18
//   0x1F1 BCMGeneralPlatformStatus: SystemPowerMode bits1-0 (2 = run in all segments), ParkBrakeSwActive bit36
//   0x1F4 SportMode: SportMode bit15, AutoStopOff bit17
//   0x1F5 ECMPRDNL2: PRNDL2 byte3 low nibble (1=P 2=R 3=N 4=D 6=L), ManualMode bit41.
//         TransmissionState byte6 low nibble is 8 in P and 9 in D: not a gear step, not shown.
//         Gear step is byte0 low nibble (not in the DBC; routes 000001c7/1c8, 2026-12-23): 13=N 14=R 15=P
//         and 1-8 in D, with rpm/km/h medians stepping 93/85/63/49/36/25/19 for gears 2-8 (gear 1 is
//         mostly standstill creep). Byte0 bits5/6 and byte1 carry shift/lockup state (byte1 = gear,
//         gear+1 with bit4, gear-1 with bit5), so only the byte0 low nibble is shown. 9th was not
//         reached in those routes (max 85 km/h in 8th); 9 is accepted but unverified.
//   0x370 ASCMActiveCruiseControlStatus: ACCGapLevel byte2 bits5-4, ACCLeadCar bit44, FCWAlert bits41-40
//   0x510 bus2 ACC time gap byte2 low 5 bits x0.1 s (traverse_live hud.js)
//   0x3D1 ECMCruiseControl: CruiseSetSpeed bits19-8 x0.0625 km/h, CruiseActive bit39
//   0x3FC outside air temperature byte4 x0.5 - 40 C (traverse_live hud.js)
//   0x4C1 vehicle_care.decode_engine_temps: coolant byte2 - 40, intake byte3 - 40 (raw 0 = not ready)
//   0x4D1 vehicle_care.decode_fuel_level: byte5 / 255 of a full tank; byte1 engine oil temperature - 40
//         (vehicle_care notes it as likely; seg0 29 C, seg15 70 C warm: plausible, labelled as read)
//   0x3F9 vehicle_care.decode_engine: oil life byte6 x100/255 %, fuel-used counter bytes1-2 BE,
//         byte7 generator load % (vehicle_care.decode_generator_load)
//   0x120 vehicle_care.decode_odometer: bytes1-3 BE / 64 km (byte0 and byte4 always 0)
//   0x3F3 vehicle_care.decode_battery: bytes4-5 BE mV, bytes1-3 low 22 bits current mA offset 0x200000
//   0x4EF vehicle_care.decode_battery_soc: byte1 x100/255 %
// Derived in the store: longitudinal G from the speed slope, fuel rate from the fuel-used counter slope
// (33.6 uL/count is the Traverse fit in vehicle_care; on this car it is an estimate and labelled so),
// instant economy from speed / fuel rate, and peak G per direction since the page opened.
// Low-speed CAN via the B1 board (r5-expand firmware forwards raw frames to POST /api/b1/frames;
// the page polls GET /api/b1/frames). Decodes follow gm_global_a_lowspeed_1818125.dbc; the wire id
// is the DBC id with the top byte 0x80 -> 0x10 (cross-checked with Side_Blind_Zone 0x8072C000 in
// the DBC vs the real LeftRadar 0x1072C0B9), last byte = sender module and is masked out:
//   0x102E00xx Analog_Values_Slow: TrnOilTmp 31|8 -40, BarPrsAbs 23|8 x0.5 kPa, EngOilPrs 15|8 x4 kPa
//   0x108140xx Climate_Control_Basic_Status: AirCndActIO bit5, front/rear blower % bytes1/3 x0.392
//   0x107340xx Climate_Control_General_Status: ACCompNormLd byte1 x0.1 l/min, target temp 17|10
//   0x102CE0xx Engine_Information_3: ACRfHiSdFldPrs byte2 x14 kPaG, driver requested torque 51|12
//   0x107220xx Front_Seat_Heat_Cool_Control: mode 2 bits + level lamp bits per seat
//   0x107080xx Humidity_Sensor_Status: cabin temp 17|10, relative humidity byte4 x0.392 %
//   0x106C60xx Amp_Settings_Sink_Lvl_Ctrl: volume byte0 x0.5-127.5 dB, tone/fader/balance 6-bit signed
//   0x106E00xx Audio_Source_Status: source type/status raw codes (no value table in the DBC: 확인 필요)
//   0x102D40xx Engine_Information_5: AutoStpInhbtRsnInd byte2 raw (bit meanings 확인 필요)
//   0x103D40xx TPMS: 6 bytes, byte0 MSB = invalid, bytes2-5 = FL/RL/FR/RR x4 kPa (b1_remote.FIELDS;
//              Trailblazer 2026-12-25: 24 24 3e 3d 3e 3f -> 248/244/248/252 kPa, every 1.5-2.5 min)
//   0x104480xx distance-to-empty: low 17 bits / 64 km, bit17 = invalid (b1_remote.FIELDS)
// Trailblazer capture 2026-12-25 (multipack-signals-1225): cluster turn 0x1020C0xx byte0
//   bit5 left / bit6 right / bit2 hazard; windows 0x1064A0xx 3-bit fields (0 closed, 6 open,
//   rear closed baseline unconfirmed); rear defrost 0x103800xx [1]=on; seat byte 12=heat
//   9=cool, level byte 60/44/36 = 3/2/1; drive-mode switch 0x102540xx byte0 bit4/bit0 pulses
//   (which is 4WD vs sport is a candidate, labelled as such). Display only, no control.
import { decodeVizCan } from "../drive/contents/traverse_live/link.js";

function uiText(key, fallback) {
  return typeof globalThis.getUIText === "function" ? globalThis.getUIText(key, fallback) : fallback;
}

const GEAR = { 1: "P", 2: "R", 3: "N", 4: "D", 6: "L" };
export const VEHICLE_STATE_STALE_MS = 3000;
// Tire pressures arrive every 1.5-2.5 min (and distance-to-empty slowly), so they
// stay good far longer than the 3 s live readings; 10 min and 12 h match the cluster (cluster_b1_car.py).
export const VEHICLE_STATE_SLOW_STALE_MS = 600_000;
export const VEHICLE_STATE_TIRE_STALE_MS = 12 * 3600_000;
const TIRE_KEYS = new Set(["tireFlKpa", "tireFrKpa", "tireRlKpa", "tireRrKpa"]);
const SLOW_KEYS = new Set(["rangeKm"]);
const MPH_TO_KMH = 1.609344;
const FUEL_ML_PER_COUNT = 0.0336;

// Big-endian (Motorola) DBC signal: start is the MSB in DBC bit numbering.
export function beSignal(d, start, length, signed = false) {
  let v = 0;
  let p = start;
  for (let i = 0; i < length; i++) {
    const byte = p >> 3;
    if (byte >= d.length) return null;
    v = (v << 1) | ((d[byte] >> (p & 7)) & 1);
    p = (p & 7) ? p - 1 : p + 15;
  }
  if (signed && v >= (1 << (length - 1))) v -= (1 << length);
  return v;
}

// One CAN frame -> partial readings, or null for frames this page does not decode.
export function decodeVehicleFrame(bus, addr, d) {
  if (!d) return null;
  if (bus === 2 && addr === 0x510) {
    if (d.length < 3) return null;
    const raw = d[2] & 0x1f;
    return raw ? { accGapSec: raw * 0.1 } : null;
  }
  if (bus !== 0) return null;
  switch (addr) {
    case 0x3e9: {
      if (d.length < 6) return null;
      return { speedKmh: beSignal(d, 7, 16) * 0.01 * MPH_TO_KMH,
               speedLeftKmh: beSignal(d, 39, 16) * 0.01 * MPH_TO_KMH };
    }
    case 0xc9:
      if (d.length < 6) return null;
      return { rpm: ((d[1] << 8) | d[2]) * 0.25, throttlePct: (d[4] * 100) / 255,
               cruiseMain: beSignal(d, 29, 1), brakeSwitch: beSignal(d, 40, 1),
               standstill: beSignal(d, 2, 1), cruiseActive: beSignal(d, 31, 2) };
    case 0x1c4:
      if (d.length < 6) return null;
      return { gasPedalPct: (d[5] / 254) * 100, cruiseState: beSignal(d, 15, 3) };
    case 0xf1:
      if (d.length < 2) return null;
      return { brakePedalPct: Math.min(100, (d[1] / 0xd0) * 100), brakePressed: beSignal(d, 1, 1) };
    case 0xbe:
      if (d.length < 2) return null;
      return { brakePedalRaw: d[1] };
    case 0x1e5:
      if (d.length < 5) return null;
      return { steerAngleDeg: beSignal(d, 15, 16, true) * 0.0625,
               steerRateDegS: beSignal(d, 27, 12, true) };
    case 0x184:
      if (d.length < 7) return null;
      return { driverTorqueNm: beSignal(d, 50, 11, true) * 0.01,
               totalTorqueNm: beSignal(d, 2, 11, true) * 0.01,
               handsOff: beSignal(d, 21, 1) };
    case 0x1e9:
      if (d.length < 6) return null;
      return { latAccelMs2: beSignal(d, 3, 10, true) * 0.161,
               yawRateDegS: beSignal(d, 35, 12, true) * 0.625 };
    case 0x348:
      if (d.length < 5) return null;
      return { wheelFlKmh: beSignal(d, 7, 16) * 0.0311, wheelFrKmh: beSignal(d, 23, 16) * 0.0311 };
    case 0x34a: {
      if (d.length < 5) return null;
      const rlSign = beSignal(d, 37, 3) === 2 ? -1 : 1;
      const rrSign = beSignal(d, 34, 3) === 2 ? -1 : 1;
      return { wheelRlKmh: rlSign * beSignal(d, 7, 16) * 0.0311,
               wheelRrKmh: rrSign * beSignal(d, 23, 16) * 0.0311 };
    }
    case 0x12a: {
      if (d.length < 7) return null;
      const voltage = d[3] * 0.125;
      return { doorFl: beSignal(d, 9, 1), doorFr: beSignal(d, 10, 1),
               doorRl: beSignal(d, 8, 1), doorRr: beSignal(d, 23, 1),
               beltDriver: beSignal(d, 12, 1), beltPassenger: beSignal(d, 53, 1),
               systemVoltage: voltage >= 6 && voltage <= 18 ? voltage : null };
    }
    case 0x140:
      if (d.length < 3) return null;
      return { turnSignal: beSignal(d, 19, 2), highBeam: beSignal(d, 7, 1),
               intellibeam: beSignal(d, 13, 1) };
    case 0x17d:
      if (d.length < 1) return null;
      return { tractionOn: beSignal(d, 5, 1) };
    case 0x230:
      if (d.length < 2) return null;
      return { epbClosed: beSignal(d, 12, 1) };
    case 0x1e1:
      if (d.length < 3) return null;
      return { parkBrakeEngaged: beSignal(d, 18, 1) };
    case 0x1f1:
      if (d.length < 5) return null;
      return { powerMode: beSignal(d, 1, 2), parkBrakeSwitch: beSignal(d, 36, 1) };
    case 0x1f4:
      if (d.length < 3) return null;
      return { sportMode: beSignal(d, 15, 1), autoStopOff: beSignal(d, 17, 1) };
    case 0x1f5: {
      if (d.length < 6) return null;
      const gear = GEAR[d[3] & 0x0f];
      const step = d[0] & 0x0f;
      return { ...(gear ? { gear } : {}),
               ...((gear === "D" || gear === "L") && step >= 1 && step <= 9 ? { gearStep: step } : {}),
               manualMode: beSignal(d, 41, 1) };
    }
    case 0x370:
      if (d.length < 6) return null;
      return { accGapLevel: (d[2] >> 4) & 0x03, accLeadCar: beSignal(d, 44, 1),
               fcwAlert: beSignal(d, 41, 2) };
    case 0x3d1:
      if (d.length < 5) return null;
      return { cruiseSetSpeedKmh: beSignal(d, 19, 12) * 0.0625, cruiseActiveEcm: beSignal(d, 39, 1) };
    case 0x3fc:
      if (d.length < 5) return null;
      return { outsideTempC: d[4] * 0.5 - 40 };
    case 0x4c1:
      if (d.length < 4 || !(d[2] > 0 && d[2] <= 180) || !(d[3] > 0 && d[3] <= 180)) return null;
      return { coolantTempC: d[2] - 40, intakeTempC: d[3] - 40 };
    case 0x4d1:
      if (d.length !== 8) return null;
      return { fuelPct: (d[5] / 255) * 100, oilTempC: d[1] > 0 && d[1] <= 200 ? d[1] - 40 : null };
    case 0x3f9:
      if (d.length !== 8) return null;
      return { oilLifePct: (d[6] * 100) / 255, fuelCounter: (d[1] << 8) | d[2],
               generatorLoadPct: d[7] <= 100 ? d[7] : null };
    case 0x120: {
      if (d.length !== 5 || d[0] !== 0 || d[4] !== 0) return null;
      const raw = (d[1] << 16) | (d[2] << 8) | d[3];
      return raw > 0 ? { odometerKm: raw / 64 } : null;
    }
    case 0x3f3: {
      if (d.length !== 6 || (d[0] & 0xc0) !== 0xc0) return null;
      const currentA = ((((d[1] & 0x3f) << 16) | (d[2] << 8) | d[3]) - 0x200000) / 1000;
      const voltage = ((d[4] << 8) | d[5]) / 1000;
      if (!(voltage >= 6 && voltage <= 18) || Math.abs(currentA) > 1000) return null;
      return { batteryVoltage: voltage, batteryCurrentA: currentA };
    }
    case 0x4ef:
      if (d.length !== 4) return null;
      return { batterySocPct: (d[1] * 100) / 255 };
    default:
      return null;
  }
}

// One B1-forwarded low-CAN frame -> partial readings (id masked, module byte ignored).
export function decodeB1Frame(id, d) {
  if (!d) return null;
  switch (id & ~0xff) {
    case 0x102e0000: {
      if (d.length < 8) return null;
      return { transOilTempC: beSignal(d, 5, 1) ? beSignal(d, 31, 8) - 40 : null,
               baroKpa: beSignal(d, 6, 1) ? beSignal(d, 23, 8) * 0.5 : null,
               oilPressureKpa: beSignal(d, 7, 1) ? beSignal(d, 15, 8) * 4 : null };
    }
    case 0x10814000:
      if (d.length < 4) return null;
      return { acOn: beSignal(d, 5, 1), defrostOn: beSignal(d, 6, 1),
               blowerFrontPct: beSignal(d, 15, 8) * 0.392157,
               acLoadEstPct: beSignal(d, 23, 8) * 0.392157,
               blowerRearPct: beSignal(d, 31, 8) * 0.392157 };
    case 0x10734000:
      if (d.length < 6) return null;
      return { acCompLoadLmin: beSignal(d, 0, 1) ? beSignal(d, 15, 8) * 0.1 : null,
               acCompModeReq: beSignal(d, 5, 2),
               climateTargetTempC: beSignal(d, 17, 10) * 0.1 - 10 };
    case 0x102ce000:
      if (d.length < 8) return null;
      return { acRefrigerantKpa: beSignal(d, 3, 1) ? beSignal(d, 23, 8) * 14 : null,
               acCompCommand: beSignal(d, 4, 1),
               engineReqTorqueNm: beSignal(d, 52, 1) ? beSignal(d, 51, 12) * 0.5 - 848 : null,
               targetGearRaw: beSignal(d, 14, 4) };
    case 0x10722000: {
      if (d.length < 4) return null;
      const mode = (b) => b === 12 ? 1 : b === 9 ? 2 : 0;   // 1 heat, 2 cool (capture 2026-12-25)
      const level = (b) => ({ 60: 3, 44: 2, 36: 1 })[b] ?? 0;
      return { seatDriverMode: mode(d[0]), seatDriverLevel: level(d[2]),
               seatPassengerMode: mode(d[1]), seatPassengerLevel: level(d[3]) };
    }
    case 0x1020c000:
      if (d.length < 5) return null;
      return { clusterTurnLeft: (d[0] >> 5) & 1, clusterTurnRight: (d[0] >> 6) & 1,
               clusterHazard: (d[0] >> 2) & 1 };
    case 0x1064a000:
      if (d.length < 2) return null;
      return { windowFl: d[0] & 7, windowFr: d[1] & 7,
               windowRl: (d[0] >> 3) & 7, windowRr: (d[1] >> 3) & 7 };
    case 0x10380000:
      if (d.length < 1) return null;
      return { rearDefrostOn: d[0] ? 1 : 0 };
    case 0x10254000:
      if (d.length < 1) return null;
      return { driveModeBit4: (d[0] >> 4) & 1, driveModeBit0: d[0] & 1 };
    case 0x10708000:
      if (d.length < 5) return null;
      return { cabinTempC: beSignal(d, 17, 10) * 0.146628 - 50,
               glassTempC: beSignal(d, 1, 10) * 0.146628 - 50,
               cabinHumidityPct: beSignal(d, 39, 8) * 0.392157 };
    case 0x106c6000:
      if (d.length < 8) return null;
      return { volumeDb: beSignal(d, 7, 8) * 0.5 - 127.5,
               audioFader: beSignal(d, 33, 6, true), audioBalance: beSignal(d, 39, 6, true),
               audioBass: beSignal(d, 43, 6, true), audioMid: beSignal(d, 53, 6, true),
               audioTreble: beSignal(d, 63, 6, true) };
    case 0x106e0000:
      if (d.length < 2) return null;
      return { audioSourceType: beSignal(d, 3, 5), audioSourceStatus: beSignal(d, 11, 4) };
    case 0x102d4000:
      if (d.length < 4) return null;
      return { autoStopInhibitRaw: beSignal(d, 23, 8) };
    case 0x103d4000: {
      if (d.length !== 6 || (d[0] & 0x80) || !d.some((b) => b)) return null;
      return { tireFlKpa: d[2] * 4, tireRlKpa: d[3] * 4, tireFrKpa: d[4] * 4, tireRrKpa: d[5] * 4 };
    }
    case 0x10448000: {
      if (d.length < 3 || !d.some((b) => b)) return null;
      const n = d.length;
      if (d[n - 3] & 0x02) return null;   // invalid bit17
      return { rangeKm: (((d[n - 3] & 0x01) << 16) | (d[n - 2] << 8) | d[n - 1]) / 64 };
    }
    default:
      return null;
  }
}

// Latest value + receive time per reading key, plus derived longitudinal G / fuel rate / peak G.
export class VehicleStateStore {
  constructor() {
    this.values = new Map();
    this.peaks = { accel: 0, decel: 0, left: 0, right: 0 };
    this._speedHist = [];   // [atMs, kmh]
    this._fuelHist = [];    // [atMs, counter]
  }
  _set(key, value, at) {
    if (value == null || Number.isNaN(value)) return false;
    this.values.set(key, { value, at });
    return true;
  }
  applyFrames(frames, nowMs) {
    let changed = false;
    for (const f of frames || []) {
      const partial = decodeVehicleFrame(f.bus, f.addr, f.d);
      if (!partial) continue;
      const at = nowMs - (f.age || 0) * 1000;
      for (const [key, value] of Object.entries(partial)) {
        if (this._set(key, value, at)) changed = true;
      }
      if (partial.speedKmh != null) changed = this._deriveLongG(partial.speedKmh, at) || changed;
      if (partial.latAccelMs2 != null) {
        const g = partial.latAccelMs2 / 9.81;
        this._set("latG", g, at);
        if (g > 0) this.peaks.right = Math.max(this.peaks.right, g);
        else this.peaks.left = Math.max(this.peaks.left, -g);
      }
      if (partial.fuelCounter != null) changed = this._deriveFuelRate(partial.fuelCounter, at) || changed;
    }
    return changed;
  }
  applyB1Frames(frames, nowMs) {
    let changed = false;
    for (const f of frames || []) {
      const partial = decodeB1Frame(f.id, f.data);
      if (!partial) continue;
      const at = nowMs - (f.age || 0) * 1000;
      for (const [key, value] of Object.entries(partial)) {
        if (this._set(key, value, at)) changed = true;
      }
    }
    return changed;
  }
  _deriveLongG(kmh, at) {
    const hist = this._speedHist;
    hist.push([at, kmh]);
    while (hist.length > 2 && at - hist[0][0] > 1200) hist.shift();
    const [t0, v0] = hist[0];
    if (at - t0 < 400) return false;
    const g = ((kmh - v0) / 3.6) / ((at - t0) / 1000) / 9.81;
    if (Math.abs(g) > 1.5) return false;   // slope glitch, not a real stop
    this._set("longG", g, at);
    if (g > 0) this.peaks.accel = Math.max(this.peaks.accel, g);
    else this.peaks.decel = Math.max(this.peaks.decel, -g);
    return true;
  }
  _deriveFuelRate(counter, at) {
    const hist = this._fuelHist;
    hist.push([at, counter]);
    while (hist.length > 2 && at - hist[0][0] > 15000) hist.shift();
    const [t0, c0] = hist[0];
    if (at - t0 < 3000) return false;
    const counts = (counter - c0 + 65536) % 65536;
    if (counts > 20000) return false;      // counter restarted (ECM sleep), not consumption
    const litersPerHour = (counts * FUEL_ML_PER_COUNT / 1000) / ((at - t0) / 3600000);
    this._set("fuelRateLh", litersPerHour, at);
    return true;
  }
  get(key, nowMs) {
    const entry = this.values.get(key);
    const staleMs = TIRE_KEYS.has(key) ? VEHICLE_STATE_TIRE_STALE_MS : SLOW_KEYS.has(key) ? VEHICLE_STATE_SLOW_STALE_MS : VEHICLE_STATE_STALE_MS;
    return entry && nowMs - entry.at <= staleMs ? entry.value : null;
  }
  anyFresh(nowMs) {
    for (const [key, entry] of this.values) {
      if (!SLOW_KEYS.has(key) && !TIRE_KEYS.has(key) && nowMs - entry.at <= VEHICLE_STATE_STALE_MS) return true;
    }
    return false;
  }
}

const fmt = {
  int: (v) => String(Math.round(v)),
  temp: (v) => `${Math.round(v)}°C`,
  pct: (v) => `${Math.round(v)}%`,
  one: (v) => v.toFixed(1),
};

function esc(s) { return String(s).replace(/&/g, "&amp;").replace(/</g, "&lt;"); }

function bar(label, pct, valueText) {
  const w = pct == null ? 0 : Math.max(0, Math.min(100, pct));
  return `<div class="vs-bar"><div class="vs-bar__head"><span>${esc(label)}</span><b>${valueText ?? "-"}</b></div>` +
    `<div class="vs-bar__track"><div class="vs-bar__fill" style="width:${w.toFixed(1)}%"></div></div></div>`;
}

function badge(text, on, warn = false) {
  return `<span class="vs-badge${on ? (warn ? " vs-badge--warn" : " vs-badge--on") : ""}">${esc(text)}</span>`;
}

function card(title, body, cls = "") {
  return `<section class="vs-card ${cls}"><h3 class="vs-card__title">${esc(title)}</h3>${body}</section>`;
}

function kv(label, value) {
  return `<div class="vs-kv"><span>${esc(label)}</span><b>${value ?? "-"}</b></div>`;
}

function bigCard(label, value, unit, sub = "") {
  return `<section class="vs-card vs-big"><div class="vs-big__label">${esc(label)}</div>` +
    `<div class="vs-big__value">${value ?? "-"}<small>${value == null ? "" : esc(unit)}</small></div>` +
    (sub ? `<div class="vs-big__sub">${esc(sub)}</div>` : "") + `</section>`;
}

// status: "connecting" | "live" | "no-signal" | "closed"
// 열선·통풍·앞뒤 열선 버튼. 누르면 콤마가 rx14 보드로 캡처 확정값을 보낸다(주차 시험 전).
export const COMFORT_BUTTONS = [
  ["운전석 열선", ["DRIVER_HEAT_1", "DRIVER_HEAT_2", "DRIVER_HEAT_3"]],
  ["운전석 통풍", ["DRIVER_VENT_1", "DRIVER_VENT_2", "DRIVER_VENT_3"]],
  ["조수석 열선", ["PASSENGER_HEAT_1", "PASSENGER_HEAT_2", "PASSENGER_HEAT_3"]],
  ["조수석 통풍", ["PASSENGER_VENT_1", "PASSENGER_VENT_2", "PASSENGER_VENT_3"]],
];
function comfortButtons() {
  const btn = (cmd, label) => `<button type="button" data-comfort="${cmd}">${label}</button>`;
  const rows = COMFORT_BUTTONS.map(([name, cmds]) =>
    `<div class="vs-comfort-row"><span>${name}</span>${cmds.map((c, i) => btn(c, `${i + 1}단`)).join("")}</div>`).join("");
  return `<div class="vs-comfort">${rows}
    <div class="vs-comfort-row"><span>시트 끄기</span>${btn("DRIVER_SEAT_OFF", "운전석")}${btn("PASSENGER_SEAT_OFF", "조수석")}</div>
    <div class="vs-comfort-row"><span>앞유리 송풍</span>${btn("FRONT_DEFROST_ON", "켜기")}${btn("FRONT_DEFROST_OFF", "끄기")}</div>
    <div class="vs-comfort-row"><span>뒤 열선</span>${btn("REAR_DEFROST_ON", "켜기")}${btn("REAR_DEFROST_OFF", "끄기")}</div>
    <p class="vs-comfort-result" data-comfort-result></p></div>`;
}

export function buildVehicleStateHtml(store, nowMs, status = "live") {
  const get = (key) => store.get(key, nowMs);
  const show = (key, format) => {
    const v = get(key);
    return v == null ? null : format(v);
  };
  const onOff = (key) => {
    const v = get(key);
    return v == null ? null : (v ? uiText("vehicle_state_on", "켜짐") : uiText("vehicle_state_off", "꺼짐"));
  };
  const statusText = {
    connecting: uiText("vehicle_state_connecting", "연결 중…"),
    live: uiText("vehicle_state_live", "실시간 수신 중"),
    "no-signal": uiText("vehicle_state_no_signal", "차량 신호 없음 — 시동이 켜져 있는지 확인하세요"),
    closed: uiText("vehicle_state_closed", "연결 끊김 — 다시 연결 중…"),
  }[status] || "";

  // ECMVehicleSpeed reads ~5 % above wheel speed (cluster_speed.py); the hero shows the wheel average.
  const wheelSpeeds = ["wheelFlKmh", "wheelFrKmh", "wheelRlKmh", "wheelRrKmh"].map(get).filter((v) => v != null);
  const speed = wheelSpeeds.length ? wheelSpeeds.reduce((a, b) => a + Math.abs(b), 0) / wheelSpeeds.length
                                   : get("speedKmh");
  const rpm = get("rpm");
  const gearLetter = get("gear");
  const gearStep = get("gearStep");
  const gearText = gearLetter == null ? "-"
    : (gearLetter === "D" || gearLetter === "L") && gearStep != null ? `${gearLetter}${gearStep}` : gearLetter;
  const parkBrake = get("epbClosed") || get("parkBrakeEngaged");
  const hero = `<section class="vs-card vs-hero">
    <div class="vs-hero__top"><div class="vs-hero__speed">${speed == null ? "-" : Math.round(speed)}<small>km/h</small></div>
    <div class="vs-hero__gear">${esc(gearText)}</div></div>
    ${bar(uiText("vehicle_state_rpm", "엔진 회전수"), rpm == null ? null : rpm / 60, show("rpm", (v) => `${fmt.int(v)} rpm`))}
    ${bar(uiText("vehicle_state_gas_pedal", "가속 페달"), get("gasPedalPct"), show("gasPedalPct", fmt.pct))}
    ${bar(uiText("vehicle_state_brake_pedal", "브레이크 페달"), get("brakePedalPct"), show("brakePedalPct", fmt.pct))}
    <div class="vs-badges">
      ${badge(get("tractionOn") ? uiText("vehicle_state_traction_on", "ABS·미끄럼 제어 켜짐")
                                : uiText("vehicle_state_traction_off", "ABS·미끄럼 제어 개입 없음"), !!get("tractionOn"))}
      ${badge(parkBrake ? uiText("vehicle_state_park_brake_on", "주차 브레이크 걸림")
                         : uiText("vehicle_state_park_brake_off", "주차 브레이크 풀림"), !!parkBrake, !!parkBrake)}
      ${badge(uiText("vehicle_state_turn_left", "왼쪽 깜빡이"), get("turnSignal") === 1)}
      ${badge(uiText("vehicle_state_turn_right", "오른쪽 깜빡이"), get("turnSignal") === 2)}
      ${badge(uiText("vehicle_state_high_beam", "상향등"), !!get("highBeam"))}
    </div></section>`;

  const latG = get("latG") ?? 0;
  const longG = get("longG") ?? 0;
  const totalG = Math.hypot(latG, longG);
  const dotX = 50 + Math.max(-1, Math.min(1, latG / 0.8)) * 46;
  const dotY = 50 - Math.max(-1, Math.min(1, longG / 0.8)) * 46;
  const p = store.peaks;
  const gCard = card(uiText("vehicle_state_g", "G값"),
    `<div class="vs-g__total">${totalG.toFixed(2)} G</div>
     <svg class="vs-g__plot" viewBox="0 0 100 100" role="img">
       <circle cx="50" cy="50" r="46"/><circle cx="50" cy="50" r="34.5"/><circle cx="50" cy="50" r="23"/><circle cx="50" cy="50" r="11.5"/>
       <line x1="50" y1="2" x2="50" y2="98"/><line x1="2" y1="50" x2="98" y2="50"/>
       <circle class="vs-g__dot" cx="${dotX.toFixed(1)}" cy="${dotY.toFixed(1)}" r="4"/>
     </svg>
     <div class="vs-g__peaks">
       <span>${esc(uiText("vehicle_state_peak_accel", "최고 가속"))}<b>${p.accel.toFixed(2)}</b></span>
       <span>${esc(uiText("vehicle_state_peak_decel", "최고 감속"))}<b>${p.decel.toFixed(2)}</b></span>
       <span>${esc(uiText("vehicle_state_peak_left", "최고 좌"))}<b>${p.left.toFixed(2)}</b></span>
       <span>${esc(uiText("vehicle_state_peak_right", "최고 우"))}<b>${p.right.toFixed(2)}</b></span>
     </div>
     ${kv(uiText("vehicle_state_yaw", "요레이트"), show("yawRateDegS", (v) => `${fmt.one(v)} °/초`))}`, "vs-g");

  const angle = get("steerAngleDeg");
  const angleText = angle == null ? "-"
    : `${angle > 0.5 ? uiText("vehicle_state_left", "왼쪽") : angle < -0.5 ? uiText("vehicle_state_right", "오른쪽") : ""} ${Math.abs(Math.round(angle))}°`.trim();
  const steerCard = card(uiText("vehicle_state_steering", "핸들"),
    `<svg class="vs-wheel" viewBox="0 0 100 100" role="img" style="transform:rotate(${angle == null ? 0 : -angle}deg)">
       <circle cx="50" cy="50" r="42"/><circle cx="50" cy="50" r="11"/>
       <path d="M8 50h31M61 50h31M50 61v31"/>
     </svg>
     <div class="vs-steer__angle">${esc(angleText)}</div>
     ${kv(uiText("vehicle_state_steer_rate", "도는 빠르기"), show("steerRateDegS", (v) => `${fmt.int(Math.abs(v))} °/초`))}
     ${kv(uiText("vehicle_state_driver_torque", "운전자 토크"), show("driverTorqueNm", (v) => `${v.toFixed(2)} Nm`))}
     ${kv(uiText("vehicle_state_total_torque", "조향 토크 합계"), show("totalTorqueNm", (v) => `${v.toFixed(2)} Nm`))}
     ${kv(uiText("vehicle_state_throttle", "스로틀"), show("throttlePct", fmt.pct))}`, "vs-steer");

  const wheels = [
    bigCard(uiText("vehicle_state_wheel_fl", "앞 왼쪽 바퀴"), show("wheelFlKmh", fmt.one), " km/h"),
    bigCard(uiText("vehicle_state_wheel_fr", "앞 오른쪽 바퀴"), show("wheelFrKmh", fmt.one), " km/h"),
    bigCard(uiText("vehicle_state_wheel_rl", "뒤 왼쪽 바퀴"), show("wheelRlKmh", fmt.one), " km/h"),
    bigCard(uiText("vehicle_state_wheel_rr", "뒤 오른쪽 바퀴"), show("wheelRrKmh", fmt.one), " km/h"),
  ].join("");

  const temps = [
    bigCard(uiText("vehicle_state_coolant", "냉각수"), show("coolantTempC", fmt.int), " °C"),
    bigCard(uiText("vehicle_state_oil_temp", "엔진 오일"), show("oilTempC", fmt.int), " °C",
            show("oilLifePct", (v) => `${uiText("vehicle_state_oil_life", "오일 수명")} ${fmt.pct(v)}`) ?? ""),
    bigCard(uiText("vehicle_state_intake", "흡기"), show("intakeTempC", fmt.int), " °C"),
    bigCard(uiText("vehicle_state_outside", "바깥"), show("outsideTempC", fmt.int), " °C"),
    bigCard(uiText("vehicle_state_trans_oil", "미션 오일 (B1)"), show("transOilTempC", fmt.int), " °C"),
  ].join("");

  const fuelRate = get("fuelRateLh");
  const economy = speed != null && fuelRate != null && speed > 5 && fuelRate > 0.1 ? speed / fuelRate : null;
  const gapLevel = get("accGapLevel");
  const gapSec = get("accGapSec");
  const gap = gapLevel == null && gapSec == null ? null
    : [gapLevel ? `${gapLevel}${uiText("vehicle_state_gap_step", "단계")}` : null,
       gapSec != null ? `${gapSec.toFixed(1)}${uiText("vehicle_state_seconds", "초")}` : null]
      .filter(Boolean).join(" · ") || uiText("vehicle_state_gap_off", "꺼짐");
  const current = get("batteryCurrentA");
  const driveCard = card(uiText("vehicle_state_section_drive", "주행"),
    kv(uiText("vehicle_state_odometer", "누적 주행거리"),
       show("odometerKm", (v) => `${Math.round(v).toLocaleString("ko-KR")} km`)) +
    kv(uiText("vehicle_state_acc_gap", "ACC 차간"), gap) +
    kv(uiText("vehicle_state_cruise_set", "크루즈 설정 속도"),
       show("cruiseSetSpeedKmh", (v) => v > 0 ? `${Math.round(v)} km/h` : uiText("vehicle_state_gap_off", "꺼짐"))) +
    kv(uiText("vehicle_state_cruise_main", "크루즈 메인"), onOff("cruiseMain")) +
    kv(uiText("vehicle_state_lead_car", "앞차 감지"), onOff("accLeadCar")) +
    kv(uiText("vehicle_state_sport", "스포츠 모드"), onOff("sportMode")) +
    kv(uiText("vehicle_state_manual", "수동 모드"), onOff("manualMode")));
  const fuelCard = card(uiText("vehicle_state_section_engine", "엔진 · 연료"),
    kv(uiText("vehicle_state_fuel", "연료량"), show("fuelPct", fmt.pct)) +
    kv(uiText("vehicle_state_range", "주행 가능 거리 (B1)"), show("rangeKm", (v) => `${fmt.int(v)} km`)) +
    kv(uiText("vehicle_state_fuel_rate", "연료 소비 (추정)"),
       fuelRate == null ? null : `${fuelRate.toFixed(1)} L/시간`) +
    kv(uiText("vehicle_state_economy", "순간 연비 (추정)"),
       economy == null ? null : `${economy.toFixed(1)} km/L`) +
    kv(uiText("vehicle_state_generator", "발전기 부하"), show("generatorLoadPct", fmt.pct)) +
    kv(uiText("vehicle_state_auto_stop_off", "오토스톱 끄기"), onOff("autoStopOff")) +
    kv(uiText("vehicle_state_baro", "대기압 (B1)"), show("baroKpa", (v) => `${v.toFixed(1)} kPa`)) +
    kv(uiText("vehicle_state_oil_pressure", "오일 압력 (B1)"), show("oilPressureKpa", (v) => `${fmt.int(v)} kPa`)) +
    kv(uiText("vehicle_state_req_torque", "엔진 요구 토크 (B1)"), show("engineReqTorqueNm", (v) => `${fmt.int(v)} Nm`)) +
    kv(uiText("vehicle_state_autostop_inhibit", "오토스탑 금지 사유 (B1, 확인 필요)"),
       show("autoStopInhibitRaw", (v) => `0x${v.toString(16).toUpperCase().padStart(2, "0")}`)));
  const batteryCard = card(uiText("vehicle_state_section_battery", "배터리"),
    kv(uiText("vehicle_state_battery_voltage", "배터리 전압"), show("batteryVoltage", (v) => `${v.toFixed(2)} V`)) +
    kv(uiText("vehicle_state_battery_current", "배터리 전류"),
       current == null ? null : `${current >= 0 ? "+" : ""}${current.toFixed(1)} A`) +
    kv(uiText("vehicle_state_battery_soc", "배터리 충전상태"), show("batterySocPct", fmt.pct)) +
    kv(uiText("vehicle_state_system_voltage", "시스템 전압"), show("systemVoltage", (v) => `${v.toFixed(2)} V`)));
  const doorText = (key) => {
    const v = get(key);
    return v == null ? null : (v ? uiText("vehicle_state_door_open", "열림") : uiText("vehicle_state_door_closed", "닫힘"));
  };
  const beltText = (key) => {
    const v = get(key);
    return v == null ? null : (v ? uiText("vehicle_state_belt_on", "착용") : uiText("vehicle_state_belt_off", "미착용"));
  };
  const windowText = (key) => {
    const v = get(key);
    return v == null ? null : v === 0 ? uiText("vehicle_state_door_closed", "닫힘")
      : `${uiText("vehicle_state_door_open", "열림")} ${v}/6`;
  };
  const driveModeText = () => {
    const a = get("driveModeBit4"), b = get("driveModeBit0");
    if (a == null && b == null) return null;
    return a ? "4WD 후보" : b ? "스포츠 후보" : uiText("vehicle_state_off", "꺼짐");
  };
  const bodyCard = card(uiText("vehicle_state_section_body", "차체"),
    kv(uiText("vehicle_state_door_fl", "운전석 문"), doorText("doorFl")) +
    kv(uiText("vehicle_state_door_fr", "조수석 문"), doorText("doorFr")) +
    kv(uiText("vehicle_state_door_rl", "뒤 왼쪽 문"), doorText("doorRl")) +
    kv(uiText("vehicle_state_door_rr", "뒤 오른쪽 문"), doorText("doorRr")) +
    kv(uiText("vehicle_state_belt_driver", "운전석 안전벨트"), beltText("beltDriver")) +
    kv(uiText("vehicle_state_belt_passenger", "조수석 안전벨트"), beltText("beltPassenger")) +
    kv(uiText("vehicle_state_intellibeam", "인텔리빔"), onOff("intellibeam")) +
    kv(uiText("vehicle_state_hands_off", "핸즈오프 감지"), onOff("handsOff")) +
    kv(uiText("vehicle_state_cluster_hazard", "비상등 (B1)"), onOff("clusterHazard")) +
    kv(uiText("vehicle_state_window_fl", "운전석 창문 (B1)"), windowText("windowFl")) +
    kv(uiText("vehicle_state_window_fr", "조수석 창문 (B1)"), windowText("windowFr")) +
    kv(uiText("vehicle_state_window_rl", "뒤 왼쪽 창문 (B1)"), windowText("windowRl")) +
    kv(uiText("vehicle_state_window_rr", "뒤 오른쪽 창문 (B1)"), windowText("windowRr")) +
    kv(uiText("vehicle_state_drive_mode_switch", "드라이브 모드 스위치 (B1, 후보)"), driveModeText()));

  const seatText = (modeKey, levelKey) => {
    const mode = get(modeKey), level = get(levelKey);
    if (mode == null) return null;
    if (!mode && !level) return uiText("vehicle_state_off", "꺼짐");
    const name = mode === 1 ? uiText("vehicle_state_seat_heat", "열선")
      : mode === 2 ? uiText("vehicle_state_seat_cool", "통풍") : uiText("vehicle_state_seat_mode", "모드");
    return `${name} ${level ?? 0}${uiText("vehicle_state_gap_step", "단계")}`;
  };
  const hvacCard = card(uiText("vehicle_state_section_hvac", "공조 · 실내 (B1)"),
    kv(uiText("vehicle_state_ac", "에어컨"), onOff("acOn")) +
    kv(uiText("vehicle_state_blower_front", "앞 송풍"), show("blowerFrontPct", fmt.pct)) +
    kv(uiText("vehicle_state_blower_rear", "뒤 송풍"), show("blowerRearPct", fmt.pct)) +
    kv(uiText("vehicle_state_ac_load", "압축기 부하"), show("acCompLoadLmin", (v) => `${v.toFixed(1)} L/분`)) +
    kv(uiText("vehicle_state_refrigerant", "냉매 고압"), show("acRefrigerantKpa", (v) => `${fmt.int(v)} kPa`)) +
    kv(uiText("vehicle_state_cabin_temp", "실내 온도"), show("cabinTempC", (v) => `${v.toFixed(1)} °C`)) +
    kv(uiText("vehicle_state_cabin_humidity", "실내 습도"), show("cabinHumidityPct", fmt.pct)) +
    kv(uiText("vehicle_state_seat_driver", "운전석 시트 열선·통풍"), seatText("seatDriverMode", "seatDriverLevel")) +
    kv(uiText("vehicle_state_seat_passenger", "조수석 시트 열선·통풍"), seatText("seatPassengerMode", "seatPassengerLevel")) +
    kv(uiText("vehicle_state_front_defrost", "앞유리 송풍 (B1)"), onOff("defrostOn")) +
    kv(uiText("vehicle_state_rear_defrost", "뒤 열선 (B1)"), onOff("rearDefrostOn")) +
    comfortButtons());
  const audioCard = card(uiText("vehicle_state_section_audio", "오디오 (B1)"),
    kv(uiText("vehicle_state_volume", "볼륨"), show("volumeDb", (v) => `${v.toFixed(1)} dB`)) +
    kv(uiText("vehicle_state_bass", "베이스"), show("audioBass", fmt.int)) +
    kv(uiText("vehicle_state_mid", "중음"), show("audioMid", fmt.int)) +
    kv(uiText("vehicle_state_treble", "고음"), show("audioTreble", fmt.int)) +
    kv(uiText("vehicle_state_balance", "밸런스"), show("audioBalance", fmt.int)) +
    kv(uiText("vehicle_state_fader", "페이더"), show("audioFader", fmt.int)) +
    kv(uiText("vehicle_state_audio_source", "현재 소스 (확인 필요)"),
       show("audioSourceType", (v) => `${uiText("vehicle_state_code", "코드")} ${v}`)));
  const tireText = (key) => show(key, (v) => v > 0 ? `${(v * 0.145038).toFixed(1)} psi · ${fmt.int(v)} kPa` : null);
  const tireCard = card(uiText("vehicle_state_section_tires", "타이어 공기압 (B1)"),
    kv(uiText("vehicle_state_tire_fl", "앞 왼쪽"), tireText("tireFlKpa")) +
    kv(uiText("vehicle_state_tire_fr", "앞 오른쪽"), tireText("tireFrKpa")) +
    kv(uiText("vehicle_state_tire_rl", "뒤 왼쪽"), tireText("tireRlKpa")) +
    kv(uiText("vehicle_state_tire_rr", "뒤 오른쪽"), tireText("tireRrKpa")));
  return `<article class="tools-vehicle-state">
    <p class="tools-vehicle-state__status" data-vehicle-state-status="${status}">${esc(statusText)}</p>
    <div class="vs-grid vs-grid--top">${hero}${gCard}${steerCard}</div>
    <div class="vs-grid vs-grid--4">${wheels}</div>
    <div class="vs-grid vs-grid--4">${temps}</div>
    <div class="vs-grid vs-grid--2">${driveCard}${fuelCard}${tireCard}${batteryCard}${bodyCard}${hvacCard}${audioCard}</div>
  </article>`;
}

// Live controller: owns the /ws/viz_can socket while the dialog is open; stop() on close.
export function createVehicleStateController({ root, WebSocketCtor, location, now, fetchFn } = {}) {
  const store = new VehicleStateStore();
  const clock = now || (() => Date.now());
  let ws = null;
  let timer = null;
  let b1Timer = null;
  let reconnect = null;
  let running = false;
  let status = "connecting";
  let lastRender = 0;

  let comfortMsg = "";
  async function sendComfort(command) {
    comfortMsg = "보내는 중…";
    render(true);
    try {
      const res = await (fetchFn || globalThis.fetch)("/api/lowcan/board/comfort", {
        method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ command }),
      });
      const body = await res.json().catch(() => ({}));
      comfortMsg = body.message || (res.ok ? "보냈습니다" : "보내지 못했습니다");
    } catch (_) { comfortMsg = "콤마에 붙지 못해 보내지 못했습니다"; }
    render(true);
  }
  if (root?.addEventListener) root.addEventListener("click", (ev) => {
    const cmd = ev.target?.closest?.("[data-comfort]")?.dataset?.comfort;
    if (cmd) sendComfort(cmd);
  });
  function render(force = false) {
    const t = clock();
    if (!force && t - lastRender < 250) return;
    lastRender = t;
    const effective = status === "live" && !store.anyFresh(t) ? "no-signal" : status;
    if (root) {
      root.innerHTML = buildVehicleStateHtml(store, t, effective);
      const el = root.querySelector?.("[data-comfort-result]");
      if (el) el.textContent = comfortMsg;
    }
  }
  function open() {
    if (!running) return;
    const loc = location || globalThis.location;
    const proto = String(loc?.protocol || "") === "https:" ? "wss" : "ws";
    const Ctor = WebSocketCtor || globalThis.WebSocket;
    ws = new Ctor(`${proto}://${loc?.host || ""}/ws/viz_can`);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => { status = "live"; render(true); };
    ws.onmessage = (ev) => {
      if (typeof ev.data === "string") return;  // hello
      const frames = decodeVizCan(new Uint8Array(ev.data));
      if (frames && store.applyFrames(frames, clock())) render();
    };
    ws.onclose = () => {
      ws = null;
      if (!running) return;
      status = "closed";
      render(true);
      reconnect = setTimeout(open, 1000);
    };
    ws.onerror = () => { try { ws?.close(); } catch (_) { /* ignore */ } };
  }
  return {
    store,
    start() {
      if (running) return;
      running = true;
      status = "connecting";
      render(true);
      open();
      timer = setInterval(() => render(true), 1000);  // stale values blank out even without new frames
      const pollB1 = async () => {
        try {
          const res = await (fetchFn || globalThis.fetch)("/api/b1/frames");
          if (res?.ok) {
            const body = await res.json();
            if (store.applyB1Frames(body.frames, clock())) render();
          }
        } catch (_) { /* B1 absent or old firmware: cards stay blank */ }
      };
      pollB1();
      b1Timer = setInterval(pollB1, 1000);
    },
    stop() {
      running = false;
      if (timer) clearInterval(timer);
      if (b1Timer) clearInterval(b1Timer);
      b1Timer = null;
      if (reconnect) clearTimeout(reconnect);
      timer = reconnect = null;
      if (ws) { ws.onclose = null; ws.onmessage = null; try { ws.close(); } catch (_) { /* ignore */ } ws = null; }
    },
  };
}
