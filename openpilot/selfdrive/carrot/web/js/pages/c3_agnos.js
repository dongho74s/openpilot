"use strict";

// Tools › AGNOS 20.8 trial: shows on a comma three (C3) only. The comma does the work (scripts/c3_agnos20.py), also when
// this page is closed. This page starts it, shows how it goes and reads the result a tester can send.
const C3_AGNOS_API = "/api/c3_agnos";
const C3_AGNOS_BUSY_MS = 1000;
const C3_AGNOS_LOOK_MS = 5000;
const C3_AGNOS_IDLE_MS = 20000;

const c3Agnos = { value: null, open: false, timer: null, loading: false, again: false, acting: null, failure: "", turn: 0, report: null };

function c3AgnosText(key, fallback = "", vars = null) {
  return getUIText(`c3_agnos_${key}`, fallback, vars);
}

function c3AgnosReason(code) {
  return c3AgnosText(`error_${code}`) || c3AgnosText("error_unexpected", "No answer from the comma");
}

function c3AgnosActive() {
  return CURRENT_PAGE === "tools" && !document.hidden && Boolean(document.getElementById("c3Agnos"));
}

function c3AgnosElement(tag, className, words) {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (words != null) element.textContent = words;
  return element;
}

function c3AgnosButton(words, onclick, className = "btn", disabled = false) {
  const button = c3AgnosElement("button", className, words);
  button.type = "button";
  button.disabled = disabled;
  button.onclick = onclick;
  return button;
}

/* What runs now, also between the tap and the comma's answer. */
function c3AgnosJob() {
  return c3Agnos.acting ? { action: c3Agnos.acting, stage: "prepare", percent: null } : c3Agnos.value?.job;
}

function c3AgnosTitle() {
  const { value } = c3Agnos;
  const job = c3AgnosJob();
  if (!job) return c3AgnosText(value.phase, value.phase, value);
  const title = c3AgnosText(`stage_${job.action === "off" && job.stage !== "reboot" ? "off" : job.stage}`, job.stage);
  return job.percent == null ? title : `${title} ${job.percent}%`;
}

/* Taking back an installation that has not started yet is no way back from 20.8, and has its own words. */
function c3AgnosOffer(value) {
  return value.offer === "off" && value.phase === "installed" ? "cancel" : value.offer;
}

function renderC3AgnosPanel(panel) {
  const text = c3AgnosText;
  const { value, failure, report } = c3Agnos;
  const job = c3AgnosJob();
  const nodes = [];
  if (job) {
    const bar = c3AgnosElement("progress", "jetson-setup__progress");
    bar.max = 100;
    if (job.percent != null) bar.value = job.percent;
    bar.setAttribute("aria-label", c3AgnosTitle());
    nodes.push(bar, c3AgnosElement("p", "", text("keep")));
  } else {
    const wrong = failure ? c3AgnosReason(failure) : value.failure;
    if (wrong) nodes.push(c3AgnosElement("strong", "jetson-setup__title--error", wrong));
    if (value.reason) nodes.push(c3AgnosElement("p", "", value.reason));
    // With a reason the way back failed: the 19.8 on the other slot does not start.
    const about = text(value.phase === "confirmed" && value.reason ? "about_confirmed_only" : `about_${value.phase}`, "", value);
    if (about) nodes.push(c3AgnosElement("p", "", about));
    if (value.phase === "ready") nodes.push(c3AgnosElement("p", "", text("about_ready_back", "", value)), c3AgnosElement("p", "", text("about_risk")));
    if (value.offer) {
      if (value.blocked) nodes.push(c3AgnosElement("p", "jetson-setup__title--error", c3AgnosReason(value.blocked)));
      nodes.push(c3AgnosButton(text(c3AgnosOffer(value)), runC3Agnos, value.offer === "on" ? "btn btn--filled" : "btn", Boolean(value.blocked)));
    }
  }
  if (value.records.length) {
    const list = c3AgnosElement("ul", "jetson-setup__log-lines");
    for (const line of value.records) {
      const [, when, words] = /^\d{4}-(\d\d-\d\d \d\d:\d\d):\d\d (.*)$/.exec(line) || [null, "", line];
      const item = c3AgnosElement("li");
      item.append(c3AgnosElement("time", "", when), c3AgnosElement("span", "", words));
      list.append(item);
    }
    const log = c3AgnosElement("div", "jetson-setup__log");
    log.append(c3AgnosElement("p", "", text("records")), list);
    nodes.push(log);
  }
  if (!job && (value.phase !== "ready" || value.records.length)) {  // before the first try there is no result
    if (report?.text) nodes.push(c3AgnosElement("pre", "c3-agnos__report", report.text));
    if (report?.note) nodes.push(c3AgnosElement("p", "", report.note));
    const actions = c3AgnosElement("div", "jetson-setup__actions");
    actions.append(c3AgnosButton(text(report?.busy ? "report_busy" : report?.text ? "report_again" : "report"), readC3AgnosReport, "btn", Boolean(report?.busy)));
    if (report?.text) actions.append(c3AgnosButton(text("copy"), copyC3AgnosReport));
    nodes.push(actions);
  }
  panel.replaceChildren(...nodes);
}

function renderC3Agnos() {
  if (!c3AgnosActive()) return;
  const { value, open } = c3Agnos;
  document.getElementById("c3Agnos").hidden = !value?.c3;
  if (!value?.c3) return;
  document.getElementById("c3AgnosTitle").textContent = c3AgnosText("title", "AGNOS");
  document.getElementById("c3AgnosLabel").textContent = c3AgnosText("label", "AGNOS 20.8 trial");
  document.getElementById("c3AgnosSub").textContent = c3AgnosTitle();
  document.getElementById("btnC3Agnos").setAttribute("aria-expanded", String(open));
  const panel = document.getElementById("c3AgnosPanel");
  panel.hidden = !open;
  if (!open) return;
  // Rebuilding the panel would take the focus away from a button that is still the same.
  const signature = JSON.stringify([{ ...value, csrf: "" }, c3Agnos.acting, c3Agnos.failure, c3Agnos.report, typeof LANG === "string" ? LANG : ""]);
  if (panel.dataset.signature === signature) return;
  panel.dataset.signature = signature;
  renderC3AgnosPanel(panel);
}

async function refreshC3Agnos() {
  clearTimeout(c3Agnos.timer);
  c3Agnos.timer = null;
  if (!c3AgnosActive()) return;
  if (c3Agnos.loading) {
    c3Agnos.again = true;
    return;
  }
  c3Agnos.loading = true;
  const { turn } = c3Agnos;
  let over = false;
  try {
    const value = await getJson(C3_AGNOS_API);
    if (turn === c3Agnos.turn && !c3Agnos.acting) {  // not one from before the tap
      const before = c3Agnos.value;
      const news = value.phase !== before?.phase || value.failure !== before?.failure || String(value.records) !== String(before?.records);
      if (value.job || value.blocked || c3Agnos.failure === "running") c3Agnos.failure = "";  // the panel says it itself, and it ends some time
      if (value.job || news) c3Agnos.report = null;  // no longer what a tester should send. A short job is only seen by what it left
      c3Agnos.value = value;
    }
    over = !value.c3;
  } catch (error) {
    over = error.status === 403 || error.status === 404;  // Opened through a relay, or the server is from before the update
  } finally {
    c3Agnos.loading = false;
  }
  renderC3Agnos();
  if (over || !c3AgnosActive()) return;
  if (c3Agnos.again) {
    c3Agnos.again = false;
    refreshC3Agnos();
    return;
  }
  c3Agnos.timer = setTimeout(refreshC3Agnos, c3AgnosJob() ? C3_AGNOS_BUSY_MS : c3Agnos.open ? C3_AGNOS_LOOK_MS : C3_AGNOS_IDLE_MS);
}

async function runC3Agnos() {
  const text = c3AgnosText;
  const { value } = c3Agnos;
  if (!value?.offer || value.blocked || c3AgnosJob()) return false;
  const offer = c3AgnosOffer(value);
  const lines = offer === "on" ? [text("confirm_on"), text("confirm_on_first"), text("about_risk")] : [text(`confirm_${offer}`)];
  if (!await appConfirm(lines.join("\n\n"), { title: text("label", "AGNOS 20.8 trial"), confirmLabel: text(`${offer}_yes`) })) return false;
  const now = c3Agnos.value;
  if (now.phase !== value.phase || now.blocked || c3AgnosJob()) return false;  // changed while the popup was open; the panel says how
  c3Agnos.acting = value.offer;
  c3Agnos.failure = "";
  c3Agnos.report = null;
  c3Agnos.turn += 1;
  renderC3Agnos();
  try {
    await requestJson(C3_AGNOS_API, { method: "POST", headers: { "Content-Type": "application/json", "X-HL-CSRF": now.csrf },
      body: JSON.stringify({ action: value.offer, confirmed: true }) });
    return true;
  } catch (error) {
    c3Agnos.failure = error.payload?.code || "unexpected";
    return false;
  } finally {
    c3Agnos.turn += 1;
    c3Agnos.acting = null;
    refreshC3Agnos();
  }
}

async function readC3AgnosReport() {
  if (c3Agnos.report?.busy) return;
  const asked = c3Agnos.report = { ...c3Agnos.report, busy: true, note: "" };
  renderC3Agnos();
  let report;
  try {
    report = { text: (await getJson(`${C3_AGNOS_API}/report`)).text };
  } catch {
    report = { note: c3AgnosReason("report") };
  }
  if (c3Agnos.report !== asked) return;  // the state has changed meanwhile
  c3Agnos.report = report;
  renderC3Agnos();
}

async function copyC3AgnosReport() {
  const { report } = c3Agnos;
  const copied = await copyToClipboard(report.text);
  if (c3Agnos.report !== report) return;
  c3Agnos.report = { ...report, note: c3AgnosText(copied ? "copied" : "copy_failed") };
  renderC3Agnos();
}

function toggleC3Agnos() {
  c3Agnos.open = !c3Agnos.open;
  if (c3Agnos.open) c3Agnos.failure = "";
  renderC3Agnos();
  refreshC3Agnos();
}

function bindC3Agnos() {
  const row = document.getElementById("btnC3Agnos");
  if (!row) return;
  row.onclick = toggleC3Agnos;
  const back = () => { renderC3Agnos(); refreshC3Agnos(); };  // nothing was drawn while the page was away
  window.addEventListener("carrot:pagechange", back);
  window.addEventListener("carrot:languagechange", renderC3Agnos);
  document.addEventListener("visibilitychange", back);
  refreshC3Agnos();
}

bindC3Agnos();
