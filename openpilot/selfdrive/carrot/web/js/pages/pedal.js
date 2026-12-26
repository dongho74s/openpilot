"use strict";

// Tools › Comma pedal: shows only with a pedal in the car, and flashes the firmware for this car over CAN.
// The comma does the work (selfdrive/pandad/pedal_flash.py). This page starts it and shows what it reports.
const PEDAL_API = "/api/pedal";
const PEDAL_BUSY_MS = 700;
const PEDAL_LOOK_MS = 2000;
const PEDAL_OFF_MS = 5000;  // until the car is on, and the button can be used
const PEDAL_IDLE_MS = 20000;
const PEDAL_SOON_MS = 15000;  // after it was turned on: P counts once the car has stood for 5 s
const PEDAL_ASKED_MS = 10000;  // the comma looks at the car for a moment before it takes a request
const PEDAL_OFF_LIMIT = 10;  // % between the two sensors; more and the car may report a fault

const pedal = { value: null, open: false, timer: null, loading: false, again: false, acting: false, asked: null, failure: "", turn: 0, soon: 0 };

function pedalText(key, fallback = "", vars = null) {
  return getUIText(`pedal_${key}`, fallback, vars);
}

function pedalReason(code) {
  return pedalText(`error_${String(code || "unexpected").replaceAll("-", "_")}`) || pedalText("error_unexpected", "Something went wrong");
}

function pedalActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && Boolean(document.getElementById("pedalSetup"));
}

/* The verified firmware for this car. Without power the car has not said its year yet: then it is the one for its model. */
function pedalImage(value) {
  return value?.image || value?.likely || null;
}

function pedalImageName(image) {
  return pedalText(`image_${image.replaceAll("-", "_")}`, image);
}

/* What can be flashed now. The button and what it does go by the same. */
function pedalFlashable(value) {
  return value?.connected && value.image && !value.ready && value.job?.state !== "running" && !pedal.acting ? value.image : null;
}

/* The two sensors are too far apart. What is normal is only known for the pedals with a verified firmware. */
function pedalSensorsBad(value) {
  return Boolean(value?.image) && Math.abs(value.live?.off ?? 0) > PEDAL_OFF_LIMIT;
}

/* One description for both the row and the opened panel. */
function pedalView(value, failure) {
  const calibration = value?.calibration;
  const unfit = pedalText("cal_unfinished", "The calibration is not finished. Do not drive");
  // What a calibration flashed is its own business (pedal_calibration.js) unless it runs, or left the panda open
  const job = ["measure", "fitted"].includes(value?.job?.image) && value.job.state !== "running" && value.job.code !== "open" ? null : value?.job;
  if (job?.state === "running") {
    const title = calibration?.touched || ["measure", "fitted"].includes(job.image) ? unfit : pedalText(`stage_${job.stage}`, job.stage);
    return { kind: "job", title, percent: job.stage === "write" ? job.percent : null };
  }
  if (job?.code === "open") {
    const drive = calibration?.touched ? `${unfit}. ` : "";
    return { kind: "error", title: drive + pedalReason("open") };
  }
  if (calibration?.touched) return { kind: "error", title: unfit };
  if (failure) return { kind: "error", title: pedalReason(failure) };
  if (job?.state === "done") return { kind: "done", title: pedalText("done", "The firmware is on the pedal") };
  if (value?.record?.state === "unfinished") return { kind: "error", title: pedalText("unfinished", "The firmware is not complete. Flash it again"), code: job?.code };
  if (job?.state === "error") return { kind: "error", title: pedalReason(job.code) };
  if (pedalSensorsBad(value)) return { kind: "error", title: pedalText("sensors_bad", "Difference between the two sensors: {off}%", { off: value.live.off }) };
  if (calibration?.step === "done" && value.record?.image === "fitted") return { kind: "idle", title: pedalText("cal_fitted", "The firmware made for this car was flashed") };
  if (value?.known && !value.image) return { kind: "idle", title: pedalText("no_image", "There is no verified firmware") };
  const image = pedalImage(value);
  const there = image ? pedalText("has_image", "There is {name} firmware", { name: pedalImageName(image) }) : "";
  const title = [value?.live && pedalText("connected", "Connected"), there, there && !value.image && pedalText("unchecked", "VIN not checked yet")].filter(Boolean).join(" · ");
  return { kind: "idle", title: title || pedalText("known", "Fitted to this car") };
}

function pedalElement(tag, className, words) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (words != null) element.textContent = words;
  return element;
}

function renderPedalPanel(panel) {
  const text = pedalText;
  const { value, acting, failure } = pedal;
  const view = pedalView(value, failure);
  // Idle, the row above says it already
  const nodes = view.kind === "idle" ? [] : [pedalElement("strong", view.kind === "error" ? "jetson-setup__title--error" : "", view.title)];
  if (view.kind === "job") {
    const bar = pedalElement("progress", "jetson-setup__progress");
    bar.max = 100;
    if (view.percent != null) bar.value = view.percent;
    bar.setAttribute("aria-label", view.title);
    nodes.push(bar, pedalElement("p", "", text("keep", "Stay in P, leave the power on and do not touch the pedal.")));
    panel.replaceChildren(...nodes);
    return;
  }
  if (view.code) nodes.push(pedalElement("p", "", pedalReason(view.code)));
  if (view.kind === "done") {
    const steps = pedalElement("ol", "jetson-setup__steps");
    for (const key of ["next_power", "next_press", "next_drive"]) steps.append(pedalElement("li", "", text(key)));
    nodes.push(steps);
  }
  const off = value.image ? value.live?.off : null;
  if (off != null) {
    const bad = pedalSensorsBad(value);
    const words = text(bad ? "sensors_bad" : "sensors_good", "Difference between the two sensors: {off}%", { off });
    if (words !== view.title) nodes.push(pedalElement("p", bad ? "jetson-setup__title--error" : "", words));
  }
  if (value.image) {
    nodes.push(pedalElement("p", "", text("image", "{name} firmware", { name: pedalImageName(value.image) })));
  } else if (value.likely) {
    if (view.kind !== "idle" || value.calibration?.step === "done") {
      nodes.push(pedalElement("p", "", `${text("image", "{name} firmware", { name: pedalImageName(value.likely) })} · ${text("unchecked", "VIN not checked yet")}`));
    }
    nodes.push(pedalElement("p", "", text("likely", "Once the car is on, its VIN is checked first. Nothing is flashed when it does not match.")));
  } else {
    if (view.kind !== "idle" || !value.calibration) nodes.push(pedalElement("p", "", value.known ? text("no_image", "There is no verified firmware") : pedalReason(value.ready || "unknown")));
  }
  const kept = value.calibration?.kept || [];
  if (kept.length) {
    const list = pedalElement("ul", "pedal-cal__kept");
    for (const { name, at } of kept) {
      const item = pedalElement("li", "", "");
      const when = pedalElement("span", "", pedalDate(at));
      if (name === value.record?.kept) when.append(pedalElement("em", "", text("kept_last", "Flashed last")));   // what is on it now nobody can read
      const button = pedalElement("button", "btn", text("kept_restore", "Put back"));
      button.type = "button";
      button.disabled = Boolean(acting || value.job?.state === "running");
      button.onclick = () => restorePedalCal(name, pedalDate(at));
      item.append(when, button);
      list.append(item);
    }
    nodes.push(pedalElement("p", "", text("kept", "Firmware made for this car, kept on the comma")), list);
  }
  panel.replaceChildren(...nodes);
}

function renderPedal() {
  if (!pedalActive()) return;
  const { value, open, acting, failure } = pedal;
  const section = document.getElementById("pedalSetup");
  section.hidden = !value?.connected;
  if (section.hidden) return;
  const view = pedalView(value, failure);
  document.getElementById("pedalTitle").textContent = pedalText("title", "Comma pedal");
  document.getElementById("pedalLabel").textContent = pedalText("firmware", "Pedal firmware");
  const parts = [view.title, view.percent != null && `${view.percent}%`];
  if (view.kind !== "job" && pedalSensorsBad(value)) parts.push(pedalText("sensors_bad", "", { off: value.live.off }));  // also after a flash
  document.getElementById("pedalSub").textContent = [...new Set(parts.filter(Boolean))].join(" · ");
  document.getElementById("btnPedal").setAttribute("aria-expanded", String(open));
  const { calibration } = value;
  const image = pedalImage(value);
  const busy = value.job?.state === "running";
  const flash = document.getElementById("btnPedalFlash");
  document.getElementById("pedalFlashBox").hidden = !image;
  flash.textContent = pedalText(value.record?.image === image ? "flash_again" : "flash", "Flash the firmware");
  flash.disabled = !pedalFlashable(value);
  const why = document.getElementById("pedalFlashWhy");
  why.textContent = image && !busy && (value.ready || !value.image) ? pedalReason(value.ready || "unknown") : "";
  why.hidden = !why.textContent;
  document.getElementById("btnPedalCal").hidden = !calibration;
  document.getElementById("pedalCalRow").hidden = !calibration && !image;
  document.getElementById("btnPedalCal").textContent = pedalText(!calibration || calibration.step == null ? "cal_open" : calibration.step === "done" ? "cal_again" : "cal_resume");
  document.getElementById("btnPedalCal").disabled = value.job?.state === "running" && !["measure", "fitted"].includes(value.job.image);
  const panel = document.getElementById("pedalPanel");
  panel.hidden = !open;
  if (!open) return;
  // Rebuilding the panel would take the focus away from a button that is still the same.
  const signature = JSON.stringify([value.job && { ...value.job, updated: 0 }, value.record, value.image, value.likely, value.known, value.ready, value.live?.off, value.calibration?.kept, value.calibration?.touched, acting, failure, typeof LANG === "string" ? LANG : ""]);
  if (panel.dataset.signature === signature) return;
  panel.dataset.signature = signature;
  renderPedalPanel(panel);
}

async function refreshPedal() {
  clearTimeout(pedal.timer);
  pedal.timer = null;
  if (!pedalActive()) return;
  if (pedal.loading) {
    pedal.again = true;
    return;
  }
  pedal.loading = true;
  let blocked = false;
  const { turn } = pedal;
  const sent = Date.now();
  try {
    const value = await getJson(PEDAL_API);
    if (turn === pedal.turn && !pedal.acting) {  // or a flash was asked for while it was on its way: it may be from before
      if (value.job?.state === "running") pedal.failure = "";
      if (pedal.asked) {
        if (value.job?.updated !== pedal.asked.updated) pedal.asked = null;  // the comma took it, and says how it goes or went
        else if (sent < pedal.asked.until) value.job = pedal.value.job;  // it may take it after this answer: that is how the last one ended
        else {
          pedal.failure = pedal.asked.code;
          pedal.asked = null;
        }
      }
      if (pedal.value?.ready === "off" && value.ready !== "off") pedal.soon = Date.now() + PEDAL_SOON_MS;
      pedal.value = value;
    }
  } catch (error) {
    blocked = turn === pedal.turn && (error.status === 403 || error.status === 404);  // Opened through a relay, or the server is from before the update
  } finally {
    pedal.loading = false;
  }
  renderPedal();
  if (blocked || !pedalActive()) return;
  if (pedal.again) {
    pedal.again = false;
    refreshPedal();
    return;
  }
  pedal.timer = setTimeout(refreshPedal, pedal.value?.job?.state === "running" ? PEDAL_BUSY_MS : pedal.open ? PEDAL_LOOK_MS : pedal.value?.ready === "off" || Date.now() < pedal.soon ? PEDAL_OFF_MS : PEDAL_IDLE_MS);
}

function pedalDate(at) {
  return new Date(at * 1000).toLocaleString(typeof LANG !== "string" || LANG === "ko" ? "ko-KR" : undefined, { dateStyle: "medium", timeStyle: "short" });
}

/* What becomes of what is on the pedal, which nobody can read: only what this comma flashed can be put back. */
function pedalErased() {
  const { image, record, calibration } = pedal.value;
  if ((calibration?.kept || []).some(({ name }) => name === record?.kept)) return pedalText("confirm_kept", "What is on the pedal is erased. What this comma flashed last was made for this car and is kept: you can put it back later.");
  if (record?.state === "done" && record.image === image) return pedalText("confirm_verified", "What is on the pedal is erased. The verified firmware can be flashed again at any time.");
  return pedalText("confirm_lost", "What is on it now cannot be read, so it cannot be kept or put back from here.");
}

async function flashPedal() {
  const text = pedalText;
  const image = pedalFlashable(pedal.value);
  if (!image) return false;
  const lines = [text("confirm", "Writes the {name} firmware to the pedal.", { name: pedalImageName(image) }), pedalErased(),
    text("confirm_car", "Stay in P with only the power on, engine off. The accelerator does nothing for about 20 seconds, and openpilot stops and starts again."),
    text("confirm_light", "A warning light may come on. It should go off after the power was off.")];
  if (!await appConfirm(lines.join("\n\n"), { title: text("firmware", "Pedal firmware"), confirmLabel: text("flash_yes", "Flash") })) return false;
  if (pedalFlashable(pedal.value) !== image) return false;  // the car has changed while the popup was open; the button says why
  const before = pedal.value;
  const { csrf } = before;
  pedal.acting = true;
  pedal.asked = null;
  pedal.failure = "";
  // From here on nothing shows how the last one ended, until the comma has said what it does now. Its answer may be late or lost
  pedal.turn += 1;
  pedal.value = { ...before, job: { state: "running", stage: "waiting", image } };
  renderPedal();
  try {
    await requestJson(PEDAL_API, { method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": csrf },
      body: JSON.stringify({ action: "flash", image, confirmed: true }) });
    pedal.open = true;  // what to do after it is in there
    return true;
  } catch (error) {
    const code = error.payload?.code || "unexpected";
    if (error.status >= 400 && error.status < 500) {
      pedal.value = before;
      pedal.failure = code;
    } else {  // not refused: the comma may have it
      pedal.asked = { updated: before.job?.updated, until: Date.now() + PEDAL_ASKED_MS, code };
    }
    return false;
  } finally {
    pedal.acting = false;
    pedal.turn += 1;
    renderPedal();
    refreshPedal();
  }
}

function togglePedal() {
  pedal.open = !pedal.open;
  if (pedal.open) pedal.failure = "";
  renderPedal();
  refreshPedal();
}

function bindPedal() {
  const row = document.getElementById("btnPedal");
  if (!row) return;
  row.onclick = togglePedal;
  document.getElementById("btnPedalFlash").onclick = flashPedal;
  const back = () => { renderPedal(); refreshPedal(); };  // nothing was drawn while the page was away
  window.addEventListener("carrot:pagechange", back);
  window.addEventListener("carrot:languagechange", renderPedal);
  document.addEventListener("visibilitychange", back);
  refreshPedal();
}

bindPedal();
