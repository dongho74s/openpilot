"use strict";

// Moments the driver bookmarked with three taps on the comma's screen that have not been sent: asked about at the top of the
// logs page. Which ones, and why they were not sent, comes from the comma (server/features/dashcam/bookmark_upload.py).

const WHY = Object.freeze({
  offline: ["bookmark_why_offline", "Not sent yet: there was no internet."],
  wifi: ["bookmark_why_wifi", "It goes by itself once the comma is on Wi-Fi."],
  failed: ["bookmark_why_failed", "Sending it broke off."],
  stopped: ["bookmark_why_stopped", "Sending it was stopped."],
  unsaved: ["bookmark_why_unsaved", "\"Don't send\" could not be saved yet. After a restart it may be sent: press it once more."],
});

export function bookmarkOffersHtml(items, { escapeHtml, getUIText, when, size, open = false, busy = "" }) {
  const shown = open ? items : items.slice(0, 1);
  const cards = shown.map((item) => {
    const minutes = Number(item.minutes) || 0;
    const refused = item.why === "unsaved";
    const what = refused ? "" : [getUIText("bookmark_ask", "Send the log? {minutes} min around it, {size}", { minutes, size: size(Number(item.bytes) || 0) }),
      item.mobile ? getUIText("bookmark_mobile", "over mobile data") : ""].filter(Boolean).join(" · ");
    const lines = [WHY[item.why] ? getUIText(...WHY[item.why]) : "", what].filter(Boolean);
    const off = busy ? " disabled" : "";
    return `<section class="bookmark-offer" data-bookmark="${escapeHtml(item.id)}">
      <b class="drive-mark drive-mark--bookmark" aria-hidden="true"></b>
      <div class="bookmark-offer__copy">
        <strong>${escapeHtml(getUIText("bookmark_saved_at", "Bookmark saved · {when}", { when: when(Number(item.epoch) || 0) }))}</strong>
        ${lines.map((line) => `<span>${escapeHtml(line)}</span>`).join("")}
      </div>
      <div class="bookmark-offer__actions">
        ${refused ? "" : `<button class="smallBtn btn--filled" type="button" data-bookmark-action="send"${off}>${escapeHtml(getUIText("bookmark_send", "Send log"))}</button>`}
        <button class="smallBtn" type="button" data-bookmark-action="dismiss"${off}>${escapeHtml(getUIText("bookmark_dismiss", "Don't send"))}</button>
      </div>
    </section>`;
  }).join("");
  const more = items.length - shown.length;
  return cards + (more > 0
    ? `<button class="bookmark-offer__more" type="button" data-bookmark-action="more">${escapeHtml(getUIText("bookmark_more", "{count} more bookmarks", { count: more }))}</button>` : "");
}

export function createBookmarkOffers({ load, send, dismiss, onError, text }) {
  let host = null;
  let items = [];
  let open = false;
  let busy = "";
  let drawn = "";
  let asked = 0;

  function draw() {
    if (!host) return;
    const html = items.length ? bookmarkOffersHtml(items, { ...text, open, busy }) : "";
    if (html !== drawn) host.innerHTML = html;     // the page asks every ten seconds: a button must not change under a finger
    drawn = html;
    host.hidden = !items.length;
    host.classList.toggle("is-open", open);
  }

  async function act(action, item) {
    busy = item.id;
    draw();
    try {
      await (action === "send" ? send : dismiss)(item);
    } catch (error) {
      onError(error);
    } finally {
      busy = "";
      await refresh();
    }
  }

  async function refresh() {
    const mine = ++asked;
    try {
      const answer = await load();
      if (mine !== asked) return;
      items = Array.isArray(answer?.bookmarks) ? answer.bookmarks : [];
    } catch {
      if (mine !== asked) return;     // what was known stays; the next look comes soon
    }
    draw();
  }

  return {
    mount(element) {
      host = element;
      drawn = "";
      host?.addEventListener("click", (event) => {
        const button = event.target.closest?.("[data-bookmark-action]");
        if (!button || busy) return;
        if (button.dataset.bookmarkAction === "more") {
          open = true;
          draw();
          return;
        }
        const item = items.find(({ id }) => id === button.closest("[data-bookmark]")?.dataset.bookmark);
        if (item) void act(button.dataset.bookmarkAction, item);
      });
      draw();
    },
    refresh,
  };
}
