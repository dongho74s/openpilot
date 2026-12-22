// Vehicle state page (tools tab): live GM readings decoded in the browser from the /ws/viz_can CAN batch.
// Read-only display; nothing is sent to the car. Every formula mirrors an existing decoder, never a guess:
//   0xC9   DBC ECMEngineStatus (gm_global_a_powertrain_volt.dbc): EngineRPM bytes1-2 BE x0.25,
//          EngineTPS byte4 x100/255 %
//   0x370  DBC ASCMActiveCruiseControlStatus: ACCGapLevel byte2 bits5-4 (0 inactive, 3 far; gmcan.py)
//   0x510  bus2 ACC time gap byte2 low 5 bits x0.1 s (traverse_live hud.js)
//   0x1F5  DBC ECMPRDNL2: PRNDL2 byte3 low nibble, VAL_ 1=P 2=R 3=N 4=D 6=L
//   0x3FC  outside air temperature byte4 x0.5 - 40 C (traverse_live hud.js)
//   0x4C1  vehicle_care.decode_engine_temps: coolant byte2 - 40, intake byte3 - 40 (raw 0 = not ready)
//   0x4D1  vehicle_care.decode_fuel_level: byte5 / 255 of a full tank
//   0x3F9  vehicle_care.decode_engine: oil life byte6 x100/255 %
//   0x120  vehicle_care.decode_odometer: bytes1-3 BE / 64 km (byte0 and byte4 always 0)
//   0x3F3  vehicle_care.decode_battery: bytes4-5 BE mV, bytes1-3 low 22 bits current mA offset 0x200000
//          (byte0 bits7-6 = 11 except the periodic raw-sample frame, which is skipped)
//   0x4EF  vehicle_care.decode_battery_soc: byte1 x100/255 %
// Tire pressure, transmission oil temperature, gear step and vehicle speed have no decoder here, so the page
// says so instead of inventing values.
import { decodeVizCan } from "../drive/contents/traverse_live/link.js";

function uiText(key, fallback) {
  return typeof globalThis.getUIText === "function" ? globalThis.getUIText(key, fallback) : fallback;
}

const GEAR = { 1: "P", 2: "R", 3: "N", 4: "D", 6: "L" };
export const VEHICLE_STATE_STALE_MS = 3000;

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
    case 0xc9:
      if (d.length < 5) return null;
      return { rpm: ((d[1] << 8) | d[2]) * 0.25, throttlePct: (d[4] * 100) / 255 };
    case 0x370:
      if (d.length < 3) return null;
      return { accGapLevel: (d[2] >> 4) & 0x03 };
    case 0x1f5: {
      if (d.length < 4) return null;
      const gear = GEAR[d[3] & 0x0f];
      return gear ? { gear } : null;
    }
    case 0x3fc:
      if (d.length < 5) return null;
      return { outsideTempC: d[4] * 0.5 - 40 };
    case 0x4c1:
      if (d.length < 4 || !(d[2] > 0 && d[2] <= 180) || !(d[3] > 0 && d[3] <= 180)) return null;
      return { coolantTempC: d[2] - 40, intakeTempC: d[3] - 40 };
    case 0x4d1:
      if (d.length !== 8) return null;
      return { fuelPct: (d[5] / 255) * 100 };
    case 0x3f9:
      if (d.length !== 8) return null;
      return { oilLifePct: (d[6] * 100) / 255 };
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

// Latest value + receive time per reading key.
export class VehicleStateStore {
  constructor() {
    this.values = new Map();
  }
  applyFrames(frames, nowMs) {
    let changed = false;
    for (const f of frames || []) {
      const partial = decodeVehicleFrame(f.bus, f.addr, f.d);
      if (!partial) continue;
      for (const [key, value] of Object.entries(partial)) {
        this.values.set(key, { value, at: nowMs - (f.age || 0) * 1000 });
        changed = true;
      }
    }
    return changed;
  }
  get(key, nowMs) {
    const entry = this.values.get(key);
    return entry && nowMs - entry.at <= VEHICLE_STATE_STALE_MS ? entry.value : null;
  }
  anyFresh(nowMs) {
    for (const entry of this.values.values()) {
      if (nowMs - entry.at <= VEHICLE_STATE_STALE_MS) return true;
    }
    return false;
  }
}

const fmt = {
  int: (v) => String(Math.round(v)),
  temp: (v) => `${Math.round(v)}°C`,
  pct: (v) => `${Math.round(v)}%`,
};

function row(label, value) {
  return `<div class="tools-vehicle-state__row"><span class="tools-vehicle-state__label">${label}</span>` +
    `<span class="tools-vehicle-state__value">${value ?? "-"}</span></div>`;
}

function section(title, rows) {
  return `<section class="tools-vehicle-state__section"><h3 class="tools-vehicle-state__sectionTitle">${title}</h3>` +
    `<div class="tools-vehicle-state__list">${rows.join("")}</div></section>`;
}

// status: "connecting" | "live" | "no-signal" | "closed"
export function buildVehicleStateHtml(store, nowMs, status = "live") {
  const get = (key) => store.get(key, nowMs);
  const show = (key, format) => {
    const v = get(key);
    return v == null ? null : format(v);
  };
  const gapLevel = get("accGapLevel");
  const gapSec = get("accGapSec");
  const gap = gapLevel == null && gapSec == null ? null
    : [gapLevel ? `${gapLevel}${uiText("vehicle_state_gap_step", "단계")}` : null,
       gapSec != null ? `${gapSec.toFixed(1)}${uiText("vehicle_state_seconds", "초")}` : null]
      .filter(Boolean).join(" · ") || uiText("vehicle_state_gap_off", "꺼짐");
  const current = get("batteryCurrentA");
  const statusText = {
    connecting: uiText("vehicle_state_connecting", "연결 중…"),
    live: uiText("vehicle_state_live", "실시간 수신 중"),
    "no-signal": uiText("vehicle_state_no_signal", "차량 신호 없음 — 시동이 켜져 있는지 확인하세요"),
    closed: uiText("vehicle_state_closed", "연결 끊김 — 다시 연결 중…"),
  }[status] || "";
  const drive = [
    row(uiText("vehicle_state_gear", "기어"), show("gear", (v) => v)),
    row(uiText("vehicle_state_rpm", "엔진 회전수"), show("rpm", (v) => `${fmt.int(v)} rpm`)),
    row(uiText("vehicle_state_throttle", "스로틀"), show("throttlePct", fmt.pct)),
    row(uiText("vehicle_state_acc_gap", "ACC 차간"), gap),
    row(uiText("vehicle_state_odometer", "누적 주행거리"),
        show("odometerKm", (v) => `${Math.round(v).toLocaleString("ko-KR")} km`)),
  ];
  const engine = [
    row(uiText("vehicle_state_coolant", "냉각수 온도"), show("coolantTempC", fmt.temp)),
    row(uiText("vehicle_state_intake", "흡기 온도"), show("intakeTempC", fmt.temp)),
    row(uiText("vehicle_state_outside", "외기온"), show("outsideTempC", fmt.temp)),
    row(uiText("vehicle_state_fuel", "연료량"), show("fuelPct", fmt.pct)),
    row(uiText("vehicle_state_oil_life", "엔진오일 수명"), show("oilLifePct", fmt.pct)),
  ];
  const battery = [
    row(uiText("vehicle_state_battery_voltage", "배터리 전압"), show("batteryVoltage", (v) => `${v.toFixed(2)} V`)),
    row(uiText("vehicle_state_battery_current", "배터리 전류"),
        current == null ? null : `${current >= 0 ? "+" : ""}${current.toFixed(1)} A`),
    row(uiText("vehicle_state_battery_soc", "배터리 충전상태"), show("batterySocPct", fmt.pct)),
  ];
  const unread = [
    uiText("vehicle_state_unread_speed", "속도"),
    uiText("vehicle_state_unread_tpms", "타이어 공기압"),
    uiText("vehicle_state_unread_trans_temp", "미션오일 온도"),
    uiText("vehicle_state_unread_gear_step", "변속 단수"),
  ].join(" · ");
  return `<article class="tools-vehicle-state">` +
    `<p class="tools-vehicle-state__status" data-vehicle-state-status="${status}">${statusText}</p>` +
    section(uiText("vehicle_state_section_drive", "주행"), drive) +
    section(uiText("vehicle_state_section_engine", "엔진 · 연료"), engine) +
    section(uiText("vehicle_state_section_battery", "배터리"), battery) +
    `<p class="tools-vehicle-state__unread">${uiText("vehicle_state_unread", "아직 못 읽음")}: ${unread}</p>` +
    `</article>`;
}

// Live controller: owns the /ws/viz_can socket while the dialog is open; stop() on close.
export function createVehicleStateController({ root, WebSocketCtor, location, now } = {}) {
  const store = new VehicleStateStore();
  const clock = now || (() => Date.now());
  let ws = null;
  let timer = null;
  let reconnect = null;
  let running = false;
  let status = "connecting";
  let lastRender = 0;

  function render(force = false) {
    const t = clock();
    if (!force && t - lastRender < 250) return;
    lastRender = t;
    const effective = status === "live" && !store.anyFresh(t) ? "no-signal" : status;
    if (root) root.innerHTML = buildVehicleStateHtml(store, t, effective);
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
    },
    stop() {
      running = false;
      if (timer) clearInterval(timer);
      if (reconnect) clearTimeout(reconnect);
      timer = reconnect = null;
      if (ws) { ws.onclose = null; ws.onmessage = null; try { ws.close(); } catch (_) { /* ignore */ } ws = null; }
    },
  };
}
