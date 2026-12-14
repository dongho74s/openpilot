"use strict";

// 360 live view for the Log section (Logs > Live).
//
// One rotatable panoramic viewer over a single WebRTC session (cameras:
// ["wideRoad", "road", "driver"]), with the previous side-by-side front +
// indoor windows kept below it. The server sends one video track per
// camera; the track order follows the cameras list, so transceiver mid
// "0" is the wide road camera, "1" is the narrow road camera and "2" is
// driver. Both the panoramic viewer and the side-by-side windows show
// the same tracks, so both layouts are live at the same time with no
// second WebRTC session.
//
// The front window below the panorama can switch between the two front
// cameras: 광각 (wide road, about 120 deg) and 망원 (narrow road, about
// 40 deg). The panorama itself always uses the wide road camera — its
// strip is built on the wide camera's 120-degree field of view, and the
// narrow camera cannot show the A-pillars at all.
//
// The viewer is a real panorama, not a crossfade: the two camera feeds are
// laid out as one circular strip and drawn onto a canvas with a cylindrical
// (perspective) projection, the way a 360 video player pans across an
// equirectangular image. Dragging left or right pans the view continuously
// around the strip and it wraps, so you can keep rotating in either
// direction; the view stays where you leave it, with no snap to a fixed
// view. The compass strip shows the facing direction across the strip.
//
// The strip joins the two cameras with no gap: 0 deg is forward (the wide
// road camera's centre), 120 deg is the cabin (the driver camera's
// centre). Each camera occupies its real horizontal field of view (wide
// road and driver are both fisheye, about 120 deg), so the wide road
// camera covers -60..+60 deg and the driver camera covers 60..180 deg,
// and the two meet at +60 deg with nothing black between them. The
// A-pillars sit at the wide camera's left and right edges, so they land
// at -60 and +60 deg on the strip — the right A-pillar is exactly where
// the forward view meets the cabin view. The narrow road camera is NOT
// used: it is only about 40 deg wide, so the A-pillars are outside its
// frame entirely and no remapping can bring them back.
//
// Honest hardware limit: the C4 has only two cameras that look outward
// or at the cabin (front wide-angle road + indoor driver), no rear or
// side outward camera, so the strip is 240 deg of real coverage, not a
// full 360 deg circle. The strip wraps at 240 deg: panning past the
// cabin comes back to the front, and vice versa. There is no side view
// to show in between — the two cameras are simply adjacent on the strip.
//
// The session starts when the Live tab becomes active and stops when the
// user leaves it, so the camera pipeline (and battery) is only used while
// someone is actually watching. While driving it just works; while parked
// it needs the "주차 중 360 라이브" toggle (CarrotVisionParkedEnabled),
// which is also offered right here in the panel.
//
// "360° 전체" mode shows the whole strip in one frame instead of a
// rotating 120-degree viewport: both camera halves side by side — wide
// road on the left, driver on the right. Dragging and the compass stops
// only apply to the rotating view.

const LIVE360_CAMERAS = Object.freeze(["wideRoad", "road", "driver"]);
// localStorage key for the front window's camera choice ("wide" or "narrow").
const LIVE360_FRONT_CAMERA_KEY = "live360FrontCamera";
const LIVE360_BUSY_CODE = "carrot_vision_busy";
const LIVE360_ICE_TIMEOUT_MS = 1500;
const LIVE360_FETCH_TIMEOUT_MS = 10000;
// Auto-reconnect: the 360 view used to stop at "연결에 실패했어요. 다시 연결을
// 눌러주세요." and wait for the user to press the retry button. Over a flaky
// link (e.g. Tailscale from far away) the first attempt often fails while a
// later one succeeds, so a failed attempt now schedules the next one itself
// with exponential backoff. The user never has to press retry.
// First retry after 1s, then 2s, 4s, 8s, capped at 10s.
const LIVE360_RETRY_BASE_MS = 1000;
const LIVE360_RETRY_MAX_MS = 10000;
const LIVE360_RETRY_BACKOFF_FACTOR = 2;
// No track within this long after the answer was applied means the media
// path never came up (ICE stuck in "checking" over a broken route) —
// retry instead of waiting forever on "연결됨, 영상 기다리는 중…".
const LIVE360_TRACK_TIMEOUT_MS = 8000;
// ICE "disconnected" is often a transient blip that self-heals; wait this
// long before treating it as a failure.
const LIVE360_ICE_DISCONNECTED_GRACE_MS = 5000;
const LIVE360_PARKED_STARTUP_WAIT_MS = 4000;
const LIVE360_ROTATE_MS = 400;
// Horizontal field of view of the panorama viewport, in degrees. It
// matches the wide road camera's real field of view (about 120 deg), so
// the A-pillars at the camera's left and right edges (+/-60 deg) sit at
// the viewport edges in the front view instead of just outside it.
const LIVE360_FOV_DEG = 120;
// Real horizontal field of view of each camera, in degrees (TICI device
// camera config: the wide road and driver cameras are fisheye, about
// 120 deg each). The strip joins the two cameras with no gap: wide road
// -60..+60 deg (centre 0, forward), driver 60..180 deg (centre 120,
// cabin). The strip is 240 deg of real coverage and wraps at 240 deg,
// so panning past the cabin comes back to the front.
const LIVE360_ROAD_FOV_DEG = 120;
const LIVE360_DRIVER_FOV_DEG = 120;
// Centre of the driver camera on the strip, in degrees (forward is 0).
// The driver camera sits right next to the road camera: its left edge
// (+60 deg) is the road camera's right edge, so the two views touch.
const LIVE360_DRIVER_CENTRE_DEG = 120;
// Total strip length in degrees: road 120 + driver 120. The pan angle
// wraps at this value, not at 360, because there is no rear or side
// camera to fill the rest of the circle.
const LIVE360_STRIP_DEG = 240;
// Vertical slices per frame for the cylindrical projection. More slices
// make the curve smoother; 48 is a good balance on a phone.
const LIVE360_SLICES = 48;
const LIVE360_MAX_DPR = 2;
const LIVE360_HINT_ROTATE = "좌우로 밀면 파노라마처럼 돌아가요 · 전방 ↔ 실내가 이어져 있습니다 (카메라는 앞·실내 2대라 뒤·옆은 없습니다)";
const LIVE360_HINT_FLAT = "전체 보기: 왼쪽 전방 · 오른쪽 실내를 한 화면에 봅니다 (카메라는 앞·실내 2대라 뒤·옆은 없습니다)";

const live360Els = {
  roadVideo: null,
  narrowVideo: null,
  driverVideo: null,
  sideRoadVideo: null,
  sideDriverVideo: null,
  sideRoadCaption: null,
  frontWideBtn: null,
  frontNarrowBtn: null,
  canvas: null,
  status: null,
  toggle: null,
  retry: null,
  viewer: null,
  stage: null,
  viewLabel: null,
  compassMarker: null,
  compassStops: [],
  flatBtn: null,
  hint: null,
  soundBtn: null,
  audio: null,
  shockToggle: null,
  shockList: null,
};

let live360Pc = null;
let live360Generation = 0;
let live360Started = false;
let live360Starting = false;
let live360TrackCount = 0;
// Auto-reconnect state: one pending retry timer at most, the backoff step,
// the no-track watchdog, and the ICE-disconnected grace timer. All timers
// are cancelled by stopLive360() and checked against the generation, so
// leaving the Live tab (or pressing retry manually) never leaves a stray
// reconnect behind.
let live360RetryTimer = null;
let live360RetryCount = 0;
let live360TrackTimer = null;
let live360IceDisconnectTimer = null;
// The two front camera tracks, keyed "wide" (wideRoad) and "narrow"
// (road). The front window below the panorama shows one of them.
let live360FrontTracks = { wide: null, narrow: null };
// Which front camera the front window shows ("wide" or "narrow").
// Restored from localStorage so the choice survives a reload.
let live360FrontCamera = "wide";
try {
  if (window.localStorage?.getItem(LIVE360_FRONT_CAMERA_KEY) === "narrow") {
    live360FrontCamera = "narrow";
  }
} catch (_) {}

// Pan angle in degrees: 0 = front (road), 120 = indoor (driver), and it
// wraps at 240 (the strip length) so you can keep rotating in either
// direction. The view rests wherever the user leaves it; there is no snap.
let live360Angle = 0;
let live360Drag = null;
let live360Tween = 0;
let live360Raf = 0;
// Flat full-strip mode: the whole strip in one frame instead of the
// rotating 120-degree viewport.
let live360Flat = false;
// Cabin microphone: off by default. The audio transceiver is only
// offered (and the server only sends the mic track) while this is on,
// so a muted viewer never streams cabin audio. Turning it on without
// a live audio track reconnects; turning it off just mutes locally.
let live360SoundOn = false;
let live360AudioTrack = null;

function live360DeviceId() {
  return String(
    window.CarrotStreamIdentity?.deviceId
    || window.CarrotStreamIdentity?.clientId
    || `carrot-${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`,
  );
}

function live360TabId() {
  return String(window.CarrotStreamIdentity?.tabId || "");
}

function live360AttemptId() {
  try {
    const generated = window.CarrotStreamIdentity?.createAttemptId?.();
    if (generated) return String(generated).slice(0, 128);
  } catch (_) {}
  return `live360-attempt-${Date.now().toString(36)}-${Math.random().toString(36).slice(2)}`.slice(0, 128);
}

function live360SetStatus(text) {
  if (live360Els.status) live360Els.status.textContent = text || "";
}

function live360ShowRetry(show) {
  if (live360Els.retry) live360Els.retry.hidden = !show;
}

// Pure strip mapping (exported for tests): which camera owns a ray at
// absolute strip angle `phi` (degrees, any value), and where across that
// camera's frame the ray lands (frac 0..1, left to right). The strip is
// 240 deg: road -60..+60 (centre 0, forward), driver 60..180 (centre
// 120, cabin). The two cameras are adjacent — every ray belongs to one
// of them, so there is never a black gap between the views.
export function live360SliceForRay(phi) {
  const norm = ((phi % LIVE360_STRIP_DEG) + LIVE360_STRIP_DEG) % LIVE360_STRIP_DEG;
  const distFront = Math.min(norm, LIVE360_STRIP_DEG - norm);
  if (distFront <= LIVE360_ROAD_FOV_DEG / 2) {
    return {
      camera: "road",
      frac: ((norm + LIVE360_ROAD_FOV_DEG / 2) % LIVE360_STRIP_DEG) / LIVE360_ROAD_FOV_DEG,
    };
  }
  return {
    camera: "driver",
    frac: (norm - (LIVE360_DRIVER_CENTRE_DEG - LIVE360_DRIVER_FOV_DEG / 2)) / LIVE360_DRIVER_FOV_DEG,
  };
}

// Pure view label mapping (exported for tests): "road" while the pan
// angle is closer to the front than to the cabin, "driver" otherwise.
// The switch happens at the seam (+60 deg), where the two views meet.
export function live360ViewForAngle(angle) {
  const norm = ((angle % LIVE360_STRIP_DEG) + LIVE360_STRIP_DEG) % LIVE360_STRIP_DEG;
  const distFront = Math.min(norm, LIVE360_STRIP_DEG - norm);
  return distFront > LIVE360_ROAD_FOV_DEG / 2 ? "driver" : "road";
}

// Pure backoff (exported for tests): 1s, 2s, 4s, 8s, then capped at 10s.
// `attempt` is how many retries have already been scheduled.
export function live360RetryDelayMs(attempt) {
  const attemptIndex = Math.max(0, Math.floor(Number(attempt) || 0));
  return Math.min(
    LIVE360_RETRY_BASE_MS * Math.pow(LIVE360_RETRY_BACKOFF_FACTOR, attemptIndex),
    LIVE360_RETRY_MAX_MS,
  );
}

// Pure track mapping (exported for tests): which camera a WebRTC track
// belongs to, from its transceiver mid. The mids follow the cameras
// list order: "0" wide road, "1" narrow road, "2" driver. When the mid
// is missing, fall back to arrival order.
export function live360CameraKindForTrack(mid, arrivalIndex) {
  const byMid = { 0: "wide", 1: "narrow", 2: "driver" };
  const parsed = mid === "" || mid == null ? NaN : Number(mid);
  if (Number.isInteger(parsed) && byMid[parsed]) return byMid[parsed];
  return ["wide", "narrow", "driver"][arrivalIndex] || "driver";
}

// Show the selected front camera in the front window below the panorama.
// The panorama itself always keeps the wide road camera.
function live360ShowFrontCamera() {
  const video = live360Els.sideRoadVideo;
  if (!video) return;
  const track = live360FrontCamera === "narrow" ? live360FrontTracks.narrow : live360FrontTracks.wide;
  if (track) {
    video.srcObject = new MediaStream([track]);
    video.play().catch(() => {});
  }
  if (live360Els.sideRoadCaption) {
    live360Els.sideRoadCaption.textContent = live360FrontCamera === "narrow" ? "전방 · 망원" : "전방 · 광각";
  }
  for (const [btn, kind] of [[live360Els.frontWideBtn, "wide"], [live360Els.frontNarrowBtn, "narrow"]]) {
    if (!btn) continue;
    btn.classList.toggle("is-active", live360FrontCamera === kind);
    btn.setAttribute("aria-pressed", live360FrontCamera === kind ? "true" : "false");
  }
}

// Switch the front window between the wide and narrow road cameras and
// remember the choice for the next visit.
function live360SetFrontCamera(kind) {
  if (kind !== "wide" && kind !== "narrow") return;
  live360FrontCamera = kind;
  try { window.localStorage?.setItem(LIVE360_FRONT_CAMERA_KEY, kind); } catch (_) {}
  live360ShowFrontCamera();
}

// Draw the panorama viewport onto the canvas with a cylindrical
// (perspective) projection: each output column is a ray at a given angle,
// so straight lines bend the way they do in a 360 video and the view pans
// continuously across the road + driver strip. The strip joins the two
// cameras with no gap: the wide road camera covers -60..+60 deg (its
// centre is forward, 0 deg) and the driver camera covers 60..180 deg
// (its centre is the cabin, 120 deg). Each camera is drawn at its real
// field of view — no stretching — so the A-pillars, which sit at the wide
// camera's left and right edges, land at -60 and +60 deg. The right
// A-pillar (+60 deg) is exactly where the forward view meets the cabin
// view, so panning across the seam never shows black.
function live360DrawFrame() {
  const canvas = live360Els.canvas;
  const road = live360Els.roadVideo;
  const driver = live360Els.driverVideo;
  if (!canvas || !road || !driver) return;
  const ctx = canvas.getContext("2d");
  if (!ctx) return;

  const stage = live360Els.stage;
  const cssW = Math.max(1, stage?.clientWidth || canvas.clientWidth || 640);
  const cssH = Math.max(1, stage?.clientHeight || canvas.clientHeight || 360);
  const dpr = Math.min(window.devicePixelRatio || 1, LIVE360_MAX_DPR);
  const W = Math.round(cssW * dpr);
  const H = Math.round(cssH * dpr);
  if (canvas.width !== W || canvas.height !== H) {
    canvas.width = W;
    canvas.height = H;
  }

  ctx.fillStyle = "#000";
  ctx.fillRect(0, 0, W, H);

  if (live360Flat) {
    live360DrawFlatFrame(ctx, W, H);
    return;
  }

  const fovRad = (LIVE360_FOV_DEG * Math.PI) / 180;
  const f = (W / 2) / Math.tan(fovRad / 2);
  const sliceW = W / LIVE360_SLICES;
  for (let i = 0; i < LIVE360_SLICES; i++) {
    const x0 = i * sliceW;
    const xc = x0 + sliceW / 2;
    // Ray angle for the slice center.
    const phi = live360Angle + (Math.atan((xc - W / 2) / f) * 180) / Math.PI;
    const slice = live360SliceForRay(phi);
    const video = slice.camera === "driver" ? driver : road;
    const span = slice.camera === "driver" ? LIVE360_DRIVER_FOV_DEG : LIVE360_ROAD_FOV_DEG;
    if (!video || !video.videoWidth || video.readyState < 2) continue;
    // Source width for this slice: it spans dPhi degrees of the panorama,
    // and this camera's full frame spans `span` degrees.
    const phi0 = live360Angle + (Math.atan((x0 - W / 2) / f) * 180) / Math.PI;
    const phi1 = live360Angle + (Math.atan((x0 + sliceW - W / 2) / f) * 180) / Math.PI;
    const dPhi = Math.abs(phi1 - phi0);
    const sw = Math.max(1, (dPhi / span) * video.videoWidth);
    let sx = slice.frac * video.videoWidth - sw / 2;
    sx = Math.max(0, Math.min(video.videoWidth - sw, sx));
    ctx.drawImage(video, sx, 0, sw, video.videoHeight, x0, 0, sliceW + 1, H);
  }
}

// Draw one camera feed filling a target rect (no distortion, no black
// bars): a video wider than the rect is fit to the rect width and cropped
// top/bottom, so the full width stays visible — the wide camera's far
// left and right edges, where the A-pillars sit, are never cut. A video
// taller than the rect is fit to the height instead.
function live360DrawFlatFill(ctx, video, x, y, w, h) {
  if (!video || !video.videoWidth || !video.videoHeight || video.readyState < 2) return false;
  const videoAspect = video.videoWidth / video.videoHeight;
  const rectAspect = w / h;
  let dw;
  let dh;
  let dx;
  let dy;
  if (videoAspect >= rectAspect) {
    dw = w;
    dh = w / videoAspect;
    dx = x;
    dy = y + (h - dh) / 2;
  } else {
    dh = h;
    dw = h * videoAspect;
    dx = x + (w - dw) / 2;
    dy = y;
  }
  ctx.drawImage(video, dx, dy, dw, dh);
  return true;
}

// Flat full-strip view: both camera halves side by side — wide road on
// the left, driver on the right — with a seam line between them. Each
// half is fully filled, so the two halves touch at the seam with no
// black bars between or around them.
function live360DrawFlatFrame(ctx, W, H) {
  const half = W / 2;
  live360DrawFlatFill(ctx, live360Els.roadVideo, 0, 0, half, H);
  live360DrawFlatFill(ctx, live360Els.driverVideo, half, 0, half, H);
  ctx.fillStyle = "rgba(255,255,255,0.55)";
  ctx.fillRect(half - 1, 0, 2, H);
}

function live360RenderLoop() {
  live360Raf = 0;
  if (!live360Started) return;
  live360DrawFrame();
  live360Raf = requestAnimationFrame(live360RenderLoop);
}

function live360StartRenderLoop() {
  if (!live360Raf) live360Raf = requestAnimationFrame(live360RenderLoop);
}

function live360StopRenderLoop() {
  if (live360Raf) {
    cancelAnimationFrame(live360Raf);
    live360Raf = 0;
  }
}

// Update the compass marker and the view label from the pan angle. The
// marker travels the 240-degree strip (front at both ends, indoor in
// the middle). If the render loop is not running, draw one frame so the
// canvas follows the angle immediately.
function live360ApplyView() {
  if (live360Flat) {
    if (live360Els.viewLabel) live360Els.viewLabel.textContent = "360° 전체";
    for (const stop of live360Els.compassStops) stop.classList.remove("is-active");
    if (!live360Raf) live360DrawFrame();
    return;
  }
  const norm = ((live360Angle % LIVE360_STRIP_DEG) + LIVE360_STRIP_DEG) % LIVE360_STRIP_DEG;
  if (live360Els.compassMarker) {
    live360Els.compassMarker.style.left = `${(norm / LIVE360_STRIP_DEG) * 100}%`;
  }
  const indoor = live360ViewForAngle(live360Angle) === "driver";
  if (live360Els.viewLabel) {
    live360Els.viewLabel.textContent = indoor ? "실내" : "전방 · 광각";
  }
  for (const stop of live360Els.compassStops) {
    const isIndoor = stop.dataset?.live360View === "driver";
    stop.classList.toggle("is-active", isIndoor === indoor);
  }
  if (!live360Raf) live360DrawFrame();
}

// Animate the pan to the nearest equivalent of `angle` (shortest way
// around the strip), used when the user taps a compass stop.
function live360RotateTo(angle) {
  const start = live360Angle;
  const startNorm = ((start % LIVE360_STRIP_DEG) + LIVE360_STRIP_DEG) % LIVE360_STRIP_DEG;
  const targetNorm = ((angle % LIVE360_STRIP_DEG) + LIVE360_STRIP_DEG) % LIVE360_STRIP_DEG;
  let delta = targetNorm - startNorm;
  if (delta > LIVE360_STRIP_DEG / 2) delta -= LIVE360_STRIP_DEG;
  if (delta < -LIVE360_STRIP_DEG / 2) delta += LIVE360_STRIP_DEG;
  if (delta === 0) return;
  if (live360Tween) cancelAnimationFrame(live360Tween);
  const t0 = performance.now();
  const step = (now) => {
    const k = Math.min(1, (now - t0) / LIVE360_ROTATE_MS);
    const eased = 1 - Math.pow(1 - k, 3);
    live360Angle = start + delta * eased;
    live360ApplyView();
    if (k < 1) {
      live360Tween = requestAnimationFrame(step);
    } else {
      live360Tween = 0;
    }
  };
  live360Tween = requestAnimationFrame(step);
}

function live360OnPointerDown(event) {
  if (live360Flat) return;
  if (!live360Els.stage) return;
  if (event.pointerType === "mouse" && event.button !== 0) return;
  live360Drag = {
    pointerId: event.pointerId,
    startX: event.clientX,
    startAngle: live360Angle,
  };
  if (live360Tween) {
    cancelAnimationFrame(live360Tween);
    live360Tween = 0;
  }
  try { live360Els.stage.setPointerCapture(event.pointerId); } catch (_) {}
  event.preventDefault();
}

function live360OnPointerMove(event) {
  if (!live360Drag || event.pointerId !== live360Drag.pointerId) return;
  const width = live360Els.stage?.clientWidth || 1;
  const dx = event.clientX - live360Drag.startX;
  // Dragging across the full viewer width turns 180 degrees.
  live360Angle = live360Drag.startAngle + (dx / width) * 180;
  live360ApplyView();
}

function live360OnPointerEnd(event) {
  if (!live360Drag || event.pointerId !== live360Drag.pointerId) return;
  live360Drag = null;
  // No snap: the view rests where the user leaves it, like a real
  // 360 viewer.
  live360ApplyView();
}

function live360OnCompassClick(event) {
  const view = event?.currentTarget?.dataset?.live360View;
  // Tapping a compass stop while flat switches back to the rotating view.
  if (live360Flat) live360SetFlat(false);
  if (view === "driver") live360RotateTo(LIVE360_DRIVER_CENTRE_DEG);
  else if (view === "road") live360RotateTo(0);
}

// Switch between the rotating 120-degree viewport and the flat full-strip
// view (the whole strip in one frame). Dragging and the compass stops
// only apply to the rotating view.
function live360SetFlat(flat) {
  live360Flat = !!flat;
  if (live360Els.flatBtn) {
    live360Els.flatBtn.classList.toggle("is-active", live360Flat);
    live360Els.flatBtn.setAttribute("aria-pressed", live360Flat ? "true" : "false");
  }
  if (live360Els.hint) live360Els.hint.textContent = live360Flat ? LIVE360_HINT_FLAT : LIVE360_HINT_ROTATE;
  live360ApplyView();
}

async function live360FetchJson(url, options = {}) {
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), LIVE360_FETCH_TIMEOUT_MS);
  try {
    const response = await fetch(url, { ...options, signal: controller.signal });
    const text = await response.text();
    let payload = null;
    try { payload = text ? JSON.parse(text) : null; } catch (_) {}
    return { ok: response.ok, status: response.status, payload, text };
  } finally {
    clearTimeout(timer);
  }
}

async function live360ReadParams() {
  const names = ["CarrotVisionEnabled", "CarrotVisionParkedEnabled", "IsOnroad", "IsOffroad", "CarrotShockMonitorEnabled"];
  const result = await live360FetchJson(`/api/params_bulk?names=${encodeURIComponent(names.join(","))}`, { cache: "no-store" });
  if (!result.ok) throw new Error("params_bulk HTTP " + result.status);
  const values = result.payload?.values || {};
  const truthy = (v) => v === true || v === 1 || v === "1" || v === "true";
  return {
    visionEnabled: truthy(values.CarrotVisionEnabled),
    parkedEnabled: truthy(values.CarrotVisionParkedEnabled),
    isOnroad: truthy(values.IsOnroad),
    isOffroad: truthy(values.IsOffroad),
    shockEnabled: truthy(values.CarrotShockMonitorEnabled),
  };
}

async function live360SetParkedEnabled(enabled) {
  const result = await live360FetchJson("/api/param_set", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ name: "CarrotVisionParkedEnabled", value: enabled ? 1 : 0, source: "web_ui" }),
  });
  if (!result.ok) throw new Error(result.payload?.error || ("param_set HTTP " + result.status));
  return result.payload?.value;
}

async function live360SetShockEnabled(enabled) {
  const result = await live360FetchJson("/api/param_set", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ name: "CarrotShockMonitorEnabled", value: enabled ? 1 : 0, source: "web_ui" }),
  });
  if (!result.ok) throw new Error(result.payload?.error || ("param_set HTTP " + result.status));
  return result.payload?.value;
}

// Parked shock events recorded by carrot_shockd, newest first. Each row
// shows when/what and, when a clip was saved, an audio player for it.
async function live360LoadShockEvents() {
  const list = live360Els.shockList;
  if (!list) return;
  try {
    const result = await live360FetchJson("/api/shock_events", { cache: "no-store" });
    const events = result.ok ? (result.payload?.events || []) : [];
    list.replaceChildren();
    if (!events.length) {
      const empty = document.createElement("p");
      empty.className = "logs-live__hint";
      empty.textContent = "아직 충격 기록이 없어요.";
      list.appendChild(empty);
      return;
    }
    for (const event of events) {
      const row = document.createElement("div");
      row.className = "logs-live__shock-row";
      const label = document.createElement("span");
      const kind = event.kind === "sound" ? "큰 소리" : "충격";
      const detail = event.kind === "sound"
        ? `${event.peakDb ?? "?"}dB`
        : `${event.peakDynamicG ?? "?"}g`;
      label.textContent = `${event.detectedAt || ""} · ${kind} ${detail}`;
      row.appendChild(label);
      // One player per camera that saved a clip; legacy events only
      // have the single (wide) videoClip field.
      const videoClips = event.videoClips || (event.videoClip ? { wide: { clip: event.videoClip } } : {});
      for (const [stream, streamLabel] of [["wide", "광각"], ["road", "망원"], ["driver", "실내"]]) {
        const clip = videoClips[stream]?.clip;
        if (!clip) continue;
        const wrap = document.createElement("span");
        wrap.className = "logs-live__shock-video-wrap";
        const caption = document.createElement("span");
        caption.className = "logs-live__shock-video-label";
        caption.textContent = streamLabel;
        const player = document.createElement("video");
        player.controls = true;
        player.preload = "none";
        player.playsInline = true;
        player.className = "logs-live__shock-video";
        player.src = `/api/shock_events/clip/${encodeURIComponent(clip)}`;
        // Wall-clock overlay: clips start videoPreSeconds before the
        // trigger (20 s nominal, less if the ring had not refilled, more
        // by up to a GOP for the keyframe), so the frame time is
        // detectedAt - preSeconds + playback position.
        const stage = document.createElement("span");
        stage.className = "logs-live__shock-video-stage";
        const stamp = document.createElement("span");
        stamp.className = "logs-live__shock-video-stamp";
        const detectedMs = Date.parse(event.detectedAt || "");
        const preSeconds = Number(event.videoPreSeconds?.[stream]) || 20;
        const renderStamp = () => {
          if (!Number.isFinite(detectedMs)) return;
          const at = new Date(detectedMs - preSeconds * 1000 + player.currentTime * 1000);
          const pad = (n) => String(n).padStart(2, "0");
          stamp.textContent = `${at.getFullYear()}-${pad(at.getMonth() + 1)}-${pad(at.getDate())} ${pad(at.getHours())}:${pad(at.getMinutes())}:${pad(at.getSeconds())}`;
        };
        player.addEventListener("timeupdate", renderStamp);
        player.addEventListener("loadedmetadata", renderStamp);
        renderStamp();
        stage.append(player, stamp);
        wrap.append(caption, stage);
        row.appendChild(wrap);
      }
      if (event.audioClip) {
        const player = document.createElement("audio");
        player.controls = true;
        player.preload = "none";
        player.src = `/api/shock_events/clip/${encodeURIComponent(event.audioClip)}`;
        row.appendChild(player);
      }
      list.appendChild(row);
    }
  } catch (_) {
    // Events list is best-effort; live video must not depend on it.
  }
}

function live360ApplySound() {
  if (live360Els.soundBtn) {
    live360Els.soundBtn.textContent = live360SoundOn ? "소리 끄기" : "소리 켜기";
    live360Els.soundBtn.setAttribute("aria-pressed", live360SoundOn ? "true" : "false");
  }
  const audio = live360Els.audio;
  if (!audio) return;
  if (live360SoundOn && live360AudioTrack) {
    if (!audio.srcObject || !audio.srcObject.getTracks().includes(live360AudioTrack)) {
      audio.srcObject = new MediaStream([live360AudioTrack]);
    }
    audio.muted = false;
    audio.play().catch(() => {});
  } else {
    audio.muted = true;
    audio.pause();
  }
}

function live360ClearVideos() {
  // The same track feeds both the panoramic viewer source and the
  // side-by-side window for that camera, so collect the tracks first and
  // stop each one only once.
  const tracks = new Set();
  for (const video of [live360Els.roadVideo, live360Els.narrowVideo, live360Els.driverVideo, live360Els.sideRoadVideo, live360Els.sideDriverVideo]) {
    if (!video) continue;
    try {
      const stream = video.srcObject;
      video.srcObject = null;
      if (stream && typeof stream.getTracks === "function") {
        for (const track of stream.getTracks()) tracks.add(track);
      }
    } catch (_) {}
  }
  for (const track of tracks) {
    try { track.stop(); } catch (_) {}
  }
  if (live360AudioTrack) {
    try { live360AudioTrack.stop(); } catch (_) {}
    live360AudioTrack = null;
  }
  if (live360Els.audio) {
    live360Els.audio.pause();
    live360Els.audio.srcObject = null;
  }
}

function live360ClosePeer() {
  const pc = live360Pc;
  live360Pc = null;
  if (!pc) return;
  try { pc.ontrack = null; } catch (_) {}
  try { pc.onconnectionstatechange = null; } catch (_) {}
  try { pc.oniceconnectionstatechange = null; } catch (_) {}
  try { pc.close(); } catch (_) {}
}

function live360AttachVideo(video, track) {
  if (!video) return;
  let stream = video.srcObject;
  if (!stream || typeof stream.addTrack !== "function") {
    stream = new MediaStream([track]);
    video.srcObject = stream;
  } else if (!stream.getTracks().includes(track)) {
    stream.addTrack(track);
  }
  video.play().catch(() => {});
}

function live360AttachTrack(track, mid) {
  const kind = live360CameraKindForTrack(mid, live360TrackCount);
  live360TrackCount += 1;
  // First track means the media path is alive: stop the no-track watchdog
  // and reset the retry backoff so a later failure starts fresh from 1s.
  live360DisarmTrackTimeout();
  live360RetryCount = 0;
  if (kind === "driver") {
    // The same track feeds both the panoramic viewer source and the
    // side-by-side window for that camera, so both layouts are live at once.
    live360AttachVideo(live360Els.driverVideo, track);
    live360AttachVideo(live360Els.sideDriverVideo, track);
  } else if (kind === "narrow") {
    live360FrontTracks.narrow = track;
    live360AttachVideo(live360Els.narrowVideo, track);
    if (live360FrontCamera === "narrow") live360ShowFrontCamera();
  } else {
    live360FrontTracks.wide = track;
    live360AttachVideo(live360Els.roadVideo, track);
    if (live360FrontCamera === "wide") live360ShowFrontCamera();
  }
  live360SetStatus("라이브 연결됨");
  live360ShowRetry(false);
}

function live360WaitIceComplete(pc, timeoutMs) {
  if (pc.iceGatheringState === "complete") return Promise.resolve(true);
  return new Promise((resolve) => {
    let done = false;
    const finish = (value) => { if (!done) { done = true; resolve(value); } };
    const timer = setTimeout(() => finish(false), timeoutMs);
    const check = () => {
      if (pc.iceGatheringState === "complete") { clearTimeout(timer); finish(true); }
    };
    pc.addEventListener("icegatheringstatechange", check);
    setTimeout(() => { try { pc.removeEventListener("icegatheringstatechange", check); } catch (_) {} }, timeoutMs + 100);
  });
}

function live360CancelRetryTimers() {
  if (live360RetryTimer) {
    clearTimeout(live360RetryTimer);
    live360RetryTimer = null;
  }
  if (live360TrackTimer) {
    clearTimeout(live360TrackTimer);
    live360TrackTimer = null;
  }
  if (live360IceDisconnectTimer) {
    clearTimeout(live360IceDisconnectTimer);
    live360IceDisconnectTimer = null;
  }
}

function live360DisarmTrackTimeout() {
  if (live360TrackTimer) {
    clearTimeout(live360TrackTimer);
    live360TrackTimer = null;
  }
}

function live360DisarmIceDisconnectGrace() {
  if (live360IceDisconnectTimer) {
    clearTimeout(live360IceDisconnectTimer);
    live360IceDisconnectTimer = null;
  }
}

// "disconnected" often self-heals (a brief network blip), so wait out the
// grace period first. If the transport is still disconnected when it fires,
// the link is really gone — close the peer and schedule a reconnect.
function live360ArmIceDisconnectGrace(generation, pc) {
  if (live360IceDisconnectTimer) return;
  live360SetStatus("연결이 불안정해요. 잠시 기다리는 중…");
  live360IceDisconnectTimer = setTimeout(() => {
    live360IceDisconnectTimer = null;
    if (generation !== live360Generation || live360Pc !== pc) return;
    if (pc.iceConnectionState !== "disconnected" && pc.connectionState !== "disconnected") return;
    live360ClosePeer();
    live360ScheduleRetry(generation, "연결 끊김");
  }, LIVE360_ICE_DISCONNECTED_GRACE_MS);
}

// Schedule the next automatic connect attempt with backoff. Returns false
// when this session is already gone (user left the tab or pressed retry
// manually), so the caller can stop. At most one retry timer is ever armed:
// scheduling cancels the previous one first.
function live360ScheduleRetry(generation, reason) {
  if (generation !== live360Generation) return false;
  live360CancelRetryTimers();
  const delayMs = live360RetryDelayMs(live360RetryCount);
  live360RetryCount += 1;
  live360SetStatus(`다시 연결 중… (${live360RetryCount}번째 시도)`);
  live360ShowRetry(false);
  live360RetryTimer = setTimeout(() => {
    live360RetryTimer = null;
    if (generation !== live360Generation) return;
    live360RetryAttempt(generation).catch(() => {});
  }, delayMs);
  return true;
}

// One automatic reconnect attempt: drop the dead peer (keeping the last
// frame on screen until the new attempt starts), then reconnect. On
// failure the next retry is scheduled — except when another device owns
// the stream (busy), which is not transient and stays manual-only.
async function live360RetryAttempt(generation) {
  if (generation !== live360Generation || live360Starting) return;
  live360Starting = true;
  live360SetStatus("다시 연결 중…");
  live360ShowRetry(false);
  try {
    live360ClearVideos();
    live360ClosePeer();
    await live360Connect(generation);
    if (generation !== live360Generation) return;
    live360Started = true;
    live360RetryCount = 0;
    live360SetStatus("연결됨, 영상 기다리는 중…");
    live360StartRenderLoop();
  } catch (error) {
    if (generation !== live360Generation) return;
    live360ClosePeer();
    if (error?.code === LIVE360_BUSY_CODE) {
      live360SetStatus("다른 화면에서 라이브를 보고 있어요. 그 화면을 닫고 다시 연결을 눌러주세요.");
      live360ShowRetry(true);
    } else {
      live360ScheduleRetry(generation, error?.message || "연결 실패");
    }
  } finally {
    if (generation === live360Generation) live360Starting = false;
  }
}

// After the answer is applied, a track must arrive within the timeout or
// the media path never came up (ICE stuck in "checking" over a broken
// route). The first track disarms this; firing with no track retries.
function live360ArmTrackTimeout(generation, pc) {
  live360DisarmTrackTimeout();
  live360TrackTimer = setTimeout(() => {
    live360TrackTimer = null;
    if (generation !== live360Generation || live360Pc !== pc) return;
    if (live360TrackCount > 0) return;
    live360ClosePeer();
    live360ScheduleRetry(generation, "트랙 없음");
  }, LIVE360_TRACK_TIMEOUT_MS);
}

async function live360Connect(generation) {
  const pc = new RTCPeerConnection();
  live360Pc = pc;
  live360TrackCount = 0;

  pc.addTransceiver("video", { direction: "recvonly" });
  pc.addTransceiver("video", { direction: "recvonly" });
  pc.addTransceiver("video", { direction: "recvonly" });
  if (live360SoundOn) {
    pc.addTransceiver("audio", { direction: "recvonly" });
  }

  pc.ontrack = (ev) => {
    if (generation !== live360Generation || live360Pc !== pc) return;
    if (ev.track && ev.track.kind === "audio") {
      live360AudioTrack = ev.track;
      live360ApplySound();
      return;
    }
    if (!ev.track || ev.track.kind !== "video") return;
    const mid = ev.transceiver?.mid ?? "";
    // A track that ends mid-session is a dead stream, not a pause —
    // reconnect instead of leaving a frozen frame.
    ev.track.addEventListener("ended", () => {
      if (generation !== live360Generation || live360Pc !== pc) return;
      live360ScheduleRetry(generation, "트랙 종료");
    });
    live360AttachTrack(ev.track, String(mid));
  };

  pc.onconnectionstatechange = () => {
    if (generation !== live360Generation || live360Pc !== pc) return;
    if (pc.connectionState === "failed" || pc.connectionState === "closed") {
      live360ClosePeer();
      live360ScheduleRetry(generation, `연결 ${pc.connectionState}`);
    } else if (pc.connectionState === "disconnected") {
      live360ArmIceDisconnectGrace(generation, pc);
    } else if (pc.connectionState === "connected") {
      live360DisarmIceDisconnectGrace();
      live360RetryCount = 0;
      if (live360TrackCount > 0) live360SetStatus("라이브 연결됨");
    }
  };

  pc.oniceconnectionstatechange = () => {
    if (generation !== live360Generation || live360Pc !== pc) return;
    if (pc.iceConnectionState === "failed" || pc.iceConnectionState === "closed") {
      live360ClosePeer();
      live360ScheduleRetry(generation, `ICE ${pc.iceConnectionState}`);
    } else if (pc.iceConnectionState === "disconnected") {
      live360ArmIceDisconnectGrace(generation, pc);
    } else if (pc.iceConnectionState === "connected" || pc.iceConnectionState === "completed") {
      live360DisarmIceDisconnectGrace();
      live360RetryCount = 0;
      if (live360TrackCount > 0) live360SetStatus("라이브 연결됨");
    }
  };

  const offer = await pc.createOffer();
  await pc.setLocalDescription(offer);
  await live360WaitIceComplete(pc, LIVE360_ICE_TIMEOUT_MS);
  if (generation !== live360Generation || live360Pc !== pc) return;

  const body = {
    sdp: pc.localDescription.sdp,
    cameras: [...LIVE360_CAMERAS],
    bridge_services_in: [],
    bridge_services_out: [],
    client_id: live360DeviceId(),
    device_id: live360DeviceId(),
    tab_id: live360TabId(),
    attempt_id: live360AttemptId(),
    takeover: false,
    carrot_state: false,
    audio: live360SoundOn,
  };

  const response = await live360FetchJson("/stream", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  if (generation !== live360Generation || live360Pc !== pc) return;

  if (!response.ok) {
    if (response.status === 409 && response.payload?.code === LIVE360_BUSY_CODE) {
      const error = new Error("busy");
      error.code = LIVE360_BUSY_CODE;
      throw error;
    }
    throw new Error("stream HTTP " + response.status + " " + (response.text || ""));
  }
  const answer = response.payload;
  if (!answer || !answer.sdp) throw new Error("bad answer");
  await pc.setRemoteDescription({ type: answer.type || "answer", sdp: answer.sdp });
  // Answer applied but no media yet: if no track arrives, the media path
  // never came up — retry instead of hanging on "연결됨, 영상 기다리는 중…".
  live360ArmTrackTimeout(generation, pc);
}

export async function startLive360() {
  if (live360Started || live360Starting) return;
  if (!live360Els.roadVideo || !live360Els.driverVideo) {
    if (!initLive360()) return;
  }
  live360Starting = true;
  const generation = ++live360Generation;
  live360RetryCount = 0;
  live360ShowRetry(false);
  try {
    const params = await live360ReadParams();
    if (generation !== live360Generation) return;
    if (live360Els.toggle) live360Els.toggle.checked = !!params.parkedEnabled;
    if (live360Els.shockToggle) live360Els.shockToggle.checked = !!params.shockEnabled;
    live360LoadShockEvents().catch(() => {});

    if (!params.visionEnabled) {
      live360SetStatus("Carrot Vision이 꺼져 있어요. 설정에서 Carrot Vision을 켜주세요.");
      live360ShowRetry(false);
      return;
    }
    const parked = params.isOffroad || !params.isOnroad;
    if (parked && !params.parkedEnabled) {
      live360SetStatus("주차 중에는 아래 토글을 켜야 라이브가 보입니다.");
      live360ShowRetry(false);
      return;
    }

    live360SetStatus("연결 중…");
    await live360Connect(generation);
    if (generation !== live360Generation) return;
    live360Started = true;
    live360SetStatus("연결됨, 영상 기다리는 중…");
    live360StartRenderLoop();
  } catch (error) {
    if (generation !== live360Generation) return;
    live360ClosePeer();
    if (error?.code === LIVE360_BUSY_CODE) {
      live360SetStatus("다른 화면에서 라이브를 보고 있어요. 그 화면을 닫고 다시 연결을 눌러주세요.");
      live360ShowRetry(true);
    } else {
      // Transient failure (fetch error, bad answer, ICE stuck): retry
      // automatically with backoff instead of waiting for the user to
      // press the retry button.
      live360ScheduleRetry(generation, error?.message || "연결 실패");
    }
  } finally {
    if (generation === live360Generation) live360Starting = false;
  }
}

export function stopLive360() {
  live360Generation += 1;
  live360Started = false;
  live360Starting = false;
  live360CancelRetryTimers();
  live360RetryCount = 0;
  live360Drag = null;
  live360Angle = 0;
  live360FrontTracks = { wide: null, narrow: null };
  if (live360Tween) {
    cancelAnimationFrame(live360Tween);
    live360Tween = 0;
  }
  live360StopRenderLoop();
  live360ApplyView();
  live360ClosePeer();
  live360ClearVideos();
  live360ShowRetry(false);
}

export function isLive360Active() {
  return live360Started;
}

async function live360OnToggleChange(event) {
  const enabled = !!event?.target?.checked;
  if (live360Els.toggle) live360Els.toggle.disabled = true;
  try {
    await live360SetParkedEnabled(enabled);
    if (enabled) {
      // The manager needs a moment to start camerad / encoder / webrtcd.
      live360SetStatus("카메라를 켜는 중… 잠시만 기다려주세요.");
      await new Promise((resolve) => setTimeout(resolve, LIVE360_PARKED_STARTUP_WAIT_MS));
      stopLive360();
      startLive360().catch(() => {});
    } else {
      live360SetStatus("주차 중 라이브를 껐어요.");
      stopLive360();
    }
  } catch (_) {
    if (live360Els.toggle) live360Els.toggle.checked = !enabled;
    live360SetStatus("토글 저장에 실패했어요. 다시 시도해주세요.");
  } finally {
    if (live360Els.toggle) live360Els.toggle.disabled = false;
  }
}

function live360OnSoundClick() {
  live360SoundOn = !live360SoundOn;
  live360ApplySound();
  // Enabling sound needs an audio transceiver in the offer; if the
  // current session has none, reconnect so the server adds the track.
  if (live360SoundOn && !live360AudioTrack && live360Started) {
    stopLive360();
    startLive360().catch(() => {});
  }
}

async function live360OnShockToggleChange(event) {
  const enabled = !!event?.target?.checked;
  if (live360Els.shockToggle) live360Els.shockToggle.disabled = true;
  try {
    await live360SetShockEnabled(enabled);
    live360SetStatus(enabled
      ? "주차 충격 감지를 켰어요. 배터리가 낮아지면 자동으로 꺼집니다."
      : "주차 충격 감지를 껐어요.");
    live360LoadShockEvents().catch(() => {});
  } catch (_) {
    if (live360Els.shockToggle) live360Els.shockToggle.checked = !enabled;
    live360SetStatus("충격 감지 토글 저장에 실패했어요.");
  } finally {
    if (live360Els.shockToggle) live360Els.shockToggle.disabled = false;
  }
}

export function initLive360() {
  live360Els.roadVideo = document.getElementById("live360RoadVideo");
  live360Els.narrowVideo = document.getElementById("live360NarrowVideo");
  live360Els.driverVideo = document.getElementById("live360DriverVideo");
  live360Els.sideRoadVideo = document.getElementById("live360SideRoadVideo");
  live360Els.sideDriverVideo = document.getElementById("live360SideDriverVideo");
  live360Els.sideRoadCaption = document.getElementById("live360SideRoadCaption");
  live360Els.frontWideBtn = document.getElementById("live360FrontWideBtn");
  live360Els.frontNarrowBtn = document.getElementById("live360FrontNarrowBtn");
  live360Els.canvas = document.getElementById("live360Canvas");
  live360Els.status = document.getElementById("live360Status");
  live360Els.toggle = document.getElementById("live360ParkedToggle");
  live360Els.retry = document.getElementById("live360Retry");
  live360Els.viewer = document.getElementById("live360Viewer");
  live360Els.stage = document.getElementById("live360Stage");
  live360Els.viewLabel = document.getElementById("live360ViewLabel");
  live360Els.compassMarker = document.getElementById("live360CompassMarker");
  live360Els.compassStops = Array.from(document.querySelectorAll("[data-live360-view]"));
  live360Els.flatBtn = document.getElementById("live360FlatBtn");
  live360Els.hint = document.getElementById("live360RotateHint");
  live360Els.soundBtn = document.getElementById("live360SoundBtn");
  live360Els.audio = document.getElementById("live360Audio");
  live360Els.shockToggle = document.getElementById("live360ShockToggle");
  live360Els.shockList = document.getElementById("live360ShockList");
  if (!live360Els.roadVideo || !live360Els.driverVideo || !live360Els.canvas) return false;
  live360Els.toggle?.addEventListener("change", live360OnToggleChange);
  live360Els.soundBtn?.addEventListener("click", live360OnSoundClick);
  live360Els.shockToggle?.addEventListener("change", live360OnShockToggleChange);
  live360ApplySound();
  live360Els.retry?.addEventListener("click", () => {
    stopLive360();
    startLive360().catch(() => {});
  });
  live360Els.stage?.addEventListener("pointerdown", live360OnPointerDown);
  live360Els.stage?.addEventListener("pointermove", live360OnPointerMove);
  live360Els.stage?.addEventListener("pointerup", live360OnPointerEnd);
  live360Els.stage?.addEventListener("pointercancel", live360OnPointerEnd);
  for (const stop of live360Els.compassStops) {
    stop.addEventListener("click", live360OnCompassClick);
  }
  live360Els.flatBtn?.addEventListener("click", () => live360SetFlat(!live360Flat));
  live360Els.frontWideBtn?.addEventListener("click", () => live360SetFrontCamera("wide"));
  live360Els.frontNarrowBtn?.addEventListener("click", () => live360SetFrontCamera("narrow"));
  live360Angle = 0;
  live360ShowFrontCamera();
  live360SetFlat(live360Flat);
  return true;
}
