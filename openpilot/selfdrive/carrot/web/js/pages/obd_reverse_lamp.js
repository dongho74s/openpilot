"use strict";

/* Drive-screen reverse-lamp button (setting ObdReverseButton, Traverse). A press switches the reverse lamps on or off
   through POST /api/obd/reverse_lamp (ObdReverseLamp; obd_control holds them lit over the OBD dongle in any gear).
   Lit = obd_control reports them on; pending = switched on, not lit yet (connecting, or the car is not a Traverse). */
(function () {
  const btn = document.getElementById("btnObdReverse");
  if (!btn) return;

  const ERRORS = {
    obd_reverse_off: ["obd_reverse_off", "The reverse high beam button setting is off"],
    obd_reverse_offroad: ["obd_reverse_offroad", "The car must be on"],
  };
  const POLL_PENDING_MS = 800;   // switched on, not lit yet: show it lighting soon after it does
  const POLL_SHOWN_MS = 3000;
  const POLL_HIDDEN_MS = 15000;
  let state = { button: false, on: false, lit: false };
  let busy = false;
  let queued = null;   // the wanted state of a press made while one was in flight (sent right after it)
  let timer = null;

  function isOn(value) {
    return value === true || Number(value) === 1;
  }

  function label() {
    const text = state.on
      ? getUIText("obd_reverse_turn_off", "Turn reverse high beam off")
      : getUIText("obd_reverse_turn_on", "Turn reverse high beam on");
    btn.setAttribute("aria-label", text);
    btn.title = text;
  }

  function render() {
    btn.hidden = !state.button;
    btn.classList.toggle("is-on", state.on && state.lit);
    btn.classList.toggle("is-pending", state.on && !state.lit);
    btn.setAttribute("aria-pressed", state.on ? "true" : "false");
    label();
  }

  function apply(answer) {
    if (!answer || typeof answer !== "object") return;
    state = { button: !!answer.button, on: !!answer.on, lit: !!answer.lit };
    render();
  }

  function schedule() {
    clearTimeout(timer);
    const ms = !state.button ? POLL_HIDDEN_MS : (state.on && !state.lit ? POLL_PENDING_MS : POLL_SHOWN_MS);
    timer = setTimeout(refresh, ms);
  }

  async function refresh() {
    if (!document.hidden && !busy) {
      try {
        apply(await getJson("/api/obd/reverse_lamp"));
      } catch (_) {
        // keep the last state: a missed poll must not hide the button mid-drive
      }
    }
    schedule();
  }

  function fail(err) {
    void btn.offsetWidth;   // restart the shake
    btn.classList.add("is-error");
    setTimeout(() => btn.classList.remove("is-error"), 400);
    const known = ERRORS[err && err.errorCode];
    const message = known
      ? getUIText(known[0], known[1])
      : getUIText("obd_reverse_failed", "Could not switch the reverse high beam: ") + ((err && err.message) || "");
    if (typeof showAppToast === "function") showAppToast(message, { tone: "error" });
    if (err && err.errorCode === "obd_reverse_off") setTimeout(() => { state.button = false; render(); }, 1500);
  }

  async function send(want) {
    busy = true;
    try {
      apply(await postJson("/api/obd/reverse_lamp", { on: want }));
    } catch (err) {
      if (queued === null) {
        state.on = !want;
        render();
      }
      fail(err);
    } finally {
      busy = false;
    }
    if (queued !== null) {
      const next = queued;
      queued = null;
      if (next !== state.on || next !== want) {
        state.on = next;
        render();
        await send(next);
        return;
      }
    }
    schedule();
  }

  btn.addEventListener("click", () => {
    const want = !state.on;
    state.on = want;   // show the change at once; the answer (or the next poll) corrects it
    render();
    try {
      if (navigator.vibrate) navigator.vibrate(25);
    } catch (_) {
      // no vibration on this browser
    }
    if (busy) {
      queued = want;   // the last press wins, sent as soon as the one in flight answers
      return;
    }
    send(want);
  });

  window.addEventListener("carrot:paramchange", (event) => {
    const d = event.detail || {};
    if (d.name === "ObdReverseButton") { state.button = isOn(d.value); render(); schedule(); }
    if (d.name === "ObdReverseLamp") { state.on = isOn(d.value); render(); }
  });
  window.addEventListener("carrot:languagechange", label);
  document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
  render();
  refresh();
})();
