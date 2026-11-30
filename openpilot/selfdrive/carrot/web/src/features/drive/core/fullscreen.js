/* Fullscreen for one drive slot: Carrot Vision, the 3D view or pretty mode fills the screen.
 *
 * Any button with data-drive-fullscreen toggles the drive slot it sits in. The browser's Fullscreen API is used
 * on the slot element when it is available (Android, desktop, iPad); where it is refused or missing (iPhone
 * Safari) the slot is pinned over the whole page instead. Buttons show which state they are in. */

export const DRIVE_FULLSCREEN_ATTR = "data-drive-fullscreen";
export const DRIVE_SLOT_SELECTOR = ".drive-workspace__slot";
export const PSEUDO_FULLSCREEN_CLASS = "is-drive-slot-fullscreen";
export const ROOT_FULLSCREEN_CLASS = "has-drive-slot-fullscreen";
export const DRIVE_FULLSCREEN_EVENT = "carrot:drivefullscreenchange";
const STYLE_ID = "carrot-drive-fullscreen-style";
const NATIVE_WAIT_MS = 1500;

const CSS = `
.drive-workspace__slot:fullscreen{background:#000}
.drive-workspace__slot:-webkit-full-screen{background:#000;width:100%;height:100%}
.drive-workspace__slot.${PSEUDO_FULLSCREEN_CLASS}{position:fixed!important;inset:0!important;z-index:2147483000!important;
  width:100vw!important;height:100vh!important;height:100dvh!important;max-width:none!important;max-height:none!important;
  margin:0!important;transform:none!important;background:#000}
html.${ROOT_FULLSCREEN_CLASS},html.${ROOT_FULLSCREEN_CLASS} body{overflow:hidden!important;overscroll-behavior:none}
html.${ROOT_FULLSCREEN_CLASS} .drive-workspace{position:relative!important;z-index:2147483000!important}
html.${ROOT_FULLSCREEN_CLASS} .topbar{visibility:hidden!important}
[${DRIVE_FULLSCREEN_ATTR}] svg{width:16px;height:16px;display:block;pointer-events:none}
`;

const PATH_ENTER = "M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5";
const PATH_EXIT = "M9 4v5H4M20 9h-5V4M15 20v-5h5M4 15h5v5";
const icon = (d) => `<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"
  stroke-linejoin="round" aria-hidden="true"><path d="${d}"/></svg>`;

function uiText(target, key, fallback) {
  try {
    const value = target.getUIText?.(key, fallback);
    if (typeof value === "string" && value) return value;
  } catch (_) {}
  return fallback;
}

export function injectDriveFullscreenStyle(doc) {
  if (!doc || doc.getElementById?.(STYLE_ID)) return;
  const style = doc.createElement("style");
  style.id = STYLE_ID;
  style.textContent = CSS;
  (doc.head || doc.documentElement).appendChild(style);
}

export function driveSlotFor(element) {
  return element?.closest?.(DRIVE_SLOT_SELECTOR) || null;
}

function nativeFullscreenElement(doc) {
  return doc?.fullscreenElement || doc?.webkitFullscreenElement || null;
}

export function isSlotFullscreen(slot) {
  if (!slot) return false;
  return nativeFullscreenElement(slot.ownerDocument) === slot || Boolean(slot.classList?.contains(PSEUDO_FULLSCREEN_CLASS));
}

function announce(target, slot) {
  // Canvases size themselves from resize events (Carrot Vision) or ResizeObservers (3D view, pretty mode).
  try { target.dispatchEvent?.(new target.Event("resize")); } catch (_) {}
  try { target.dispatchEvent?.(new target.CustomEvent(DRIVE_FULLSCREEN_EVENT, { detail: { slot, active: isSlotFullscreen(slot) } })); } catch (_) {}
}

export async function enterSlotFullscreen(slot, target = globalThis) {
  if (!slot || isSlotFullscreen(slot)) return Boolean(slot);
  const doc = slot.ownerDocument;
  const request = slot.requestFullscreen || slot.webkitRequestFullscreen;
  if (typeof request === "function") {
    // Some embedded browsers neither grant nor refuse: give the request a moment, then pin the slot instead
    // (if fullscreen arrives later, the fullscreenchange handler drops the pin).
    const outcome = await Promise.race([
      Promise.resolve().then(() => request.call(slot, { navigationUI: "hide" })).then(() => "ok", () => "refused"),
      new Promise((resolve) => (target.setTimeout || setTimeout)(() => resolve("timeout"), NATIVE_WAIT_MS)),
    ]);
    if (outcome === "ok" || nativeFullscreenElement(doc) === slot) return true;
  }
  slot.classList.add(PSEUDO_FULLSCREEN_CLASS);
  doc?.documentElement?.classList?.add(ROOT_FULLSCREEN_CLASS);
  announce(target, slot);
  return true;
}

export async function exitSlotFullscreen(slot, target = globalThis) {
  if (!slot) return false;
  const doc = slot.ownerDocument;
  let changed = false;
  if (slot.classList?.contains(PSEUDO_FULLSCREEN_CLASS)) {
    slot.classList.remove(PSEUDO_FULLSCREEN_CLASS);
    if (!doc?.querySelector?.(`.${PSEUDO_FULLSCREEN_CLASS}`)) doc?.documentElement?.classList?.remove(ROOT_FULLSCREEN_CLASS);
    announce(target, slot);
    changed = true;
  }
  if (nativeFullscreenElement(doc) === slot) {
    const exit = doc.exitFullscreen || doc.webkitExitFullscreen;
    try { await exit?.call(doc); changed = true; } catch (_) { /* already left */ }
  }
  return changed;
}

export function toggleSlotFullscreen(slot, target = globalThis) {
  return isSlotFullscreen(slot) ? exitSlotFullscreen(slot, target) : enterSlotFullscreen(slot, target);
}

export function syncDriveFullscreenButtons(target = globalThis) {
  const doc = target.document;
  if (!doc?.querySelectorAll) return;
  for (const button of doc.querySelectorAll(`[${DRIVE_FULLSCREEN_ATTR}]`)) {
    const on = isSlotFullscreen(driveSlotFor(button));
    const label = on ? uiText(target, "fullscreen_exit", "Exit fullscreen") : uiText(target, "fullscreen", "Fullscreen");
    if (button.dataset.driveFullscreenState !== String(on)) {
      button.innerHTML = icon(on ? PATH_EXIT : PATH_ENTER);
      button.dataset.driveFullscreenState = String(on);
    }
    button.setAttribute("aria-pressed", String(on));
    button.setAttribute("aria-label", label);
    button.title = label;
  }
}

export function installDriveFullscreen(target = globalThis) {
  const doc = target.document;
  if (!doc || target.__carrotDriveFullscreen) return false;
  target.__carrotDriveFullscreen = true;
  injectDriveFullscreenStyle(doc);
  const sync = () => syncDriveFullscreenButtons(target);
  doc.addEventListener("click", (event) => {
    const button = event.target?.closest?.(`[${DRIVE_FULLSCREEN_ATTR}]`);
    if (!button) return;
    event.preventDefault();
    event.stopPropagation();
    const slot = driveSlotFor(button);
    if (slot) Promise.resolve(toggleSlotFullscreen(slot, target)).finally(sync);
  });
  const onNativeChange = () => {
    const active = nativeFullscreenElement(doc);
    if (active?.classList?.contains(PSEUDO_FULLSCREEN_CLASS)) {
      active.classList.remove(PSEUDO_FULLSCREEN_CLASS);
      if (!doc.querySelector?.(`.${PSEUDO_FULLSCREEN_CLASS}`)) doc.documentElement?.classList?.remove(ROOT_FULLSCREEN_CLASS);
    }
    sync();
    announce(target, active);
  };
  doc.addEventListener("fullscreenchange", onNativeChange);
  doc.addEventListener("webkitfullscreenchange", onNativeChange);
  doc.addEventListener("keydown", (event) => {
    if (event.key !== "Escape") return;
    const slot = doc.querySelector?.(`.${PSEUDO_FULLSCREEN_CLASS}`);
    if (slot) { exitSlotFullscreen(slot, target); sync(); }
  });
  target.addEventListener?.("carrot:languagechange", sync);
  if (doc.readyState === "loading") doc.addEventListener("DOMContentLoaded", sync, { once: true });
  else sync();
  target.CarrotDriveFullscreen = Object.freeze({
    toggle: (slot) => toggleSlotFullscreen(slot, target),
    exit: (slot) => exitSlotFullscreen(slot, target),
    isActive: isSlotFullscreen,
    sync,
  });
  return true;
}

/** Tells a tap from a drag, a pinch or a double tap. down/move/up take pointer events; onTap runs for a single
 * short tap that stayed in place, after waitForDoubleMs when a second tap would mean something else (the 3D view
 * resets its camera on a double tap). */
export function createTapDetector({ onTap, waitForDoubleMs = 0, maxMs = 350, slopPx = 10,
  now = () => globalThis.performance?.now?.() ?? Date.now(), setTimer = (fn, ms) => setTimeout(fn, ms),
  clearTimer = (id) => clearTimeout(id) } = {}) {
  const pointers = new Set();
  let downAt = null, timer = 0, lastTap = -1e9;
  const isButton = (e) => Boolean(e?.target?.closest?.("button, a, input, select, textarea, label"));
  return {
    down(e) {
      pointers.add(e.pointerId);
      downAt = pointers.size > 1 || isButton(e) ? null : { x: e.clientX, y: e.clientY, at: now() };
    },
    move(e) {
      if (downAt && Math.hypot(e.clientX - downAt.x, e.clientY - downAt.y) > slopPx) downAt = null;
    },
    up(e) {
      pointers.delete(e.pointerId);
      const start = downAt;
      downAt = null;
      if (!start || e.type !== "pointerup" || now() - start.at > maxMs) return false;
      if (!waitForDoubleMs) { onTap?.(); return true; }
      const t = now();
      if (timer && t - lastTap < waitForDoubleMs) { clearTimer(timer); timer = 0; lastTap = -1e9; return false; }
      lastTap = t;
      timer = setTimer(() => { timer = 0; onTap?.(); }, waitForDoubleMs);
      return true;
    },
    cancel() { if (timer) clearTimer(timer); timer = 0; downAt = null; pointers.clear(); },
  };
}
