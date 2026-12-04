"use strict";

// The uploader's note in the "Upload Logs" dialog (WIP-FR 2026-12-04): what went wrong (tags + one line) and,
// when sent from the player, the moment the viewer stopped at. Only the WIP-FR log receiver reads it, so the
// dialog shows the form only when the server says the upload target supports it (summary.reasonSupported).

export const UPLOAD_REASON_TAGS = Object.freeze([
  Object.freeze({ id: "steer", key: "upload_reason_tag_steer", fallback: "Steering" }),
  Object.freeze({ id: "brake", key: "upload_reason_tag_brake", fallback: "Braking" }),
  Object.freeze({ id: "accel", key: "upload_reason_tag_accel", fallback: "Acceleration" }),
  Object.freeze({ id: "disengage", key: "upload_reason_tag_disengage", fallback: "Disengage / alert" }),
  Object.freeze({ id: "navdy", key: "upload_reason_tag_navdy", fallback: "Navdy" }),
  Object.freeze({ id: "screen", key: "upload_reason_tag_screen", fallback: "Screen" }),
  Object.freeze({ id: "other", key: "upload_reason_tag_other", fallback: "Other" }),
]);
export const UPLOAD_REASON_TEXT_MAX = 300;
const TAG_IDS = new Set(UPLOAD_REASON_TAGS.map((tag) => tag.id));
const SEGMENT_SECONDS = 60;

function finiteNumber(value) {
  const number = Number(value);
  return Number.isFinite(number) ? number : null;
}

// The moment in a segment the viewer stopped at: offset in seconds into the segment and, when the segment's
// time is known, its wall-clock epoch. The player's clip may be shorter than a minute; like the player's
// subtitle, a known end time and clip length place the clip at the end of the segment.
export function uploadProblemAt(segment, currentTime, duration, segmentTime) {
  const id = String(segment || "").trim();
  const seconds = finiteNumber(currentTime);
  if (!id || seconds === null || seconds < 0) return null;
  const length = finiteNumber(duration);
  const offset = Math.min(Math.floor(seconds), length && length > 0 ? Math.floor(length) : 3600, 3600);
  const endEpoch = finiteNumber(segmentTime?.endEpoch);
  const startEpoch = finiteNumber(segmentTime?.startEpoch);
  let clipStart = null;
  if (endEpoch && endEpoch > 0 && length && length > 0 && length <= SEGMENT_SECONDS * 2) clipStart = endEpoch - length;
  else if (startEpoch && startEpoch > 0) clipStart = startEpoch;
  const at = { segment: id, offset };
  if (clipStart !== null) at.epoch = Math.floor(clipStart + offset);
  return at;
}

export function formatProblemOffset(offset) {
  const seconds = Math.max(0, Math.floor(Number(offset) || 0));
  return `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`;
}

// One tidy line: control, format (bidi marks, zero-width), lone surrogate and line/paragraph separator characters
// become spaces, runs of space collapse (the server and the receiver do the same).
export function cleanUploadReasonText(value) {
  const line = String(value ?? "")
    .replace(/[\p{Cc}\p{Cf}\p{Cs}\p{Zl}\p{Zp}]/gu, " ")
    .replace(/\s+/g, " ")
    .trim();
  return Array.from(line).slice(0, UPLOAD_REASON_TEXT_MAX).join("").trim();   // by character: never half an emoji
}

// The request body's "reason" ({tags, text, at}) or null when the viewer left everything empty.
export function normalizeUploadReason({ tags = [], text = "", includeAt = false, at = null } = {}) {
  const reason = {};
  const picked = Array.from(new Set((Array.isArray(tags) ? tags : []).map(String))).filter((id) => TAG_IDS.has(id));
  if (picked.length) reason.tags = picked;
  const line = cleanUploadReasonText(text);
  if (line) reason.text = line;
  if (includeAt && at && typeof at === "object" && String(at.segment || "") && finiteNumber(at.offset) !== null) {
    reason.at = { segment: String(at.segment), offset: Math.max(0, Math.floor(Number(at.offset))) };
    if (finiteNumber(at.epoch) !== null) reason.at.epoch = Math.floor(Number(at.epoch));
  }
  return Object.keys(reason).length ? reason : null;
}

export function uploadReasonFormHtml({ at = null, escapeHtml, getUIText, formatClock = () => "" } = {}) {
  const t = (key, fallback, vars) => getUIText(key, fallback, vars);
  const chips = UPLOAD_REASON_TAGS.map((tag) => `<button class="app-dialog__reasonTag" type="button" `
    + `data-reason-tag="${escapeHtml(tag.id)}" aria-pressed="false">${escapeHtml(t(tag.key, tag.fallback))}</button>`).join("");
  let atRow = "";
  if (at) {
    const clock = at.epoch ? formatClock(at.epoch) : "";
    const offset = formatProblemOffset(at.offset);
    const when = clock
      ? t("upload_reason_at_clock", "{clock} ({offset} into the clip)", { clock, offset })
      : t("upload_reason_at_offset", "{offset} into the clip", { offset });
    atRow = `<label class="app-dialog__reasonAt">
      <input type="checkbox" data-reason-at checked>
      <span>${escapeHtml(t("upload_reason_at", "Include the moment I stopped at: {time}", { time: when }))}</span>
    </label>`;
  }
  // maxlength counts UTF-16 units, so the box never takes more than the 300 characters the server keeps.
  return `<section class="app-dialog__reason" data-upload-reason aria-label="${escapeHtml(t("upload_reason_title", "What went wrong? (optional)"))}">
    <div class="app-dialog__reasonTitle">${escapeHtml(t("upload_reason_title", "What went wrong? (optional)"))}</div>
    <div class="app-dialog__reasonTags" role="group">${chips}</div>
    <input class="input-text app-dialog__reasonText" type="text" data-reason-text maxlength="${UPLOAD_REASON_TEXT_MAX}"
      autocomplete="off" enterkeyhint="done"
      placeholder="${escapeHtml(t("upload_reason_placeholder", "e.g. braked oddly at low speed"))}">
    ${atRow}
  </section>`;
}

// Wires the chips of a rendered form and returns a reader for its current value.
export function bindUploadReasonForm(root, at = null) {
  const form = root?.querySelector?.("[data-upload-reason]");
  if (!form) return () => null;
  form.querySelectorAll("[data-reason-tag]").forEach((button) => {
    button.addEventListener("click", () => {
      const pressed = button.getAttribute("aria-pressed") === "true";
      button.setAttribute("aria-pressed", pressed ? "false" : "true");
      button.classList.toggle("is-selected", !pressed);
    });
  });
  return () => normalizeUploadReason({
    tags: Array.from(form.querySelectorAll('[data-reason-tag][aria-pressed="true"]'))
      .map((button) => button.getAttribute("data-reason-tag")),
    text: form.querySelector("[data-reason-text]")?.value || "",
    includeAt: Boolean(form.querySelector("[data-reason-at]")?.checked),
    at,
  });
}
