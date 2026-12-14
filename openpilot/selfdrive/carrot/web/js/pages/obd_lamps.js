"use strict";

/* Drive-screen lamp buttons (Traverse, OBD dongle). Each pair shows while its setting is on:
   - ObdHighBeamButton: high beam held on/off (POST /api/obd/high_beam/lamp, ObdHighBeamLamp) and five fast flashes
     (POST /api/obd/high_beam).
   - ObdReverseButton: reverse high beam (reverse lamps) held on/off (POST /api/obd/reverse_lamp, ObdReverseLamp) and five
     fast flashes (POST /api/obd/reverse_lamp/blink).
   A toggle is lit when obd_control reports the lamp on, pulsing while switched on but not lit yet (connecting, or the
   car is not a Traverse). A blink button flashes while obd_control plays the five flashes.
   ObdControl, the OBD control master switch, hides them all while off (the server also refuses presses then). */
(function () {
  const MASTER = "ObdControl";

  function isOn(value) {
    return value === true || Number(value) === 1;
  }

  // The master switch reads as on until the device knows it (a build from before the setting).
  function masterOn(value) {
    return value === undefined || value === null || value === "" || isOn(value);
  }

  function buzz() {
    try {
      if (navigator.vibrate) navigator.vibrate(25);
    } catch (_) {
      // no vibration on this browser
    }
  }

  function toast(cfg, err, failKey, failText) {
    const known = cfg.errors[err && err.errorCode];
    const message = known
      ? getUIText(known[0], known[1])
      : getUIText(failKey, failText) + ((err && err.message) || "");
    if (typeof showAppToast === "function") showAppToast(message, { tone: "error" });
  }

  function shake(btn) {
    void btn.offsetWidth;   // restart the shake
    btn.classList.add("is-error");
    setTimeout(() => btn.classList.remove("is-error"), 400);
  }

  /* Held lamp: one press switches it on or off; the last press made while one is in flight is sent right after it. */
  function lampToggle(cfg) {
    const btn = document.getElementById(cfg.id);
    if (!btn) return null;
    const POLL_PENDING_MS = 800;   // switched on, not lit yet: show it lighting soon after it does
    const POLL_SHOWN_MS = 3000;
    const POLL_HIDDEN_MS = 15000;
    let state = { button: false, on: false, lit: false };
    let busy = false;
    let queued = null;
    let timer = null;
    let clicks = 0;   // a poll answer that started before the latest press is stale: it must not undo the press

    function label() {
      const text = state.on ? getUIText(cfg.offKey, cfg.offText) : getUIText(cfg.onKey, cfg.onText);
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
        const at = clicks;
        try {
          const answer = await getJson(cfg.api);
          if (at === clicks && !busy) apply(answer);
        } catch (_) {
          // keep the last state: a missed poll must not hide the button mid-drive
        }
      }
      schedule();
    }

    function fail(err) {
      shake(btn);
      toast(cfg, err, cfg.failKey, cfg.failText);
      if (err && err.errorCode === cfg.hideCode) setTimeout(() => { state.button = false; render(); }, 1500);
    }

    async function send(want) {
      busy = true;
      try {
        apply(await postJson(cfg.api, { on: want }));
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
      clicks += 1;
      const want = !state.on;
      state.on = want;   // show the change at once; the answer (or the next poll) corrects it
      render();
      buzz();
      if (busy) {
        queued = want;   // the last press wins, sent as soon as the one in flight answers
        return;
      }
      send(want);
    });

    window.addEventListener("carrot:paramchange", (event) => {
      const d = event.detail || {};
      if (d.name === cfg.buttonParam || d.name === MASTER) {
        // off hides it at once; on asks the server, which answers both settings together
        if (!isOn(d.value)) { state.button = false; render(); schedule(); } else refresh();
      }
      if (d.name === cfg.lampParam) { state.on = isOn(d.value); render(); }
    });
    window.addEventListener("carrot:languagechange", label);
    document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
    render();
    refresh();
    return { refresh };
  }

  /* Five fast flashes: one press asks obd_control for one burst; presses during it are not sent. */
  function lampBlink(cfg) {
    const btn = document.getElementById(cfg.id);
    if (!btn) return null;
    const FLASH_MS = 1300;   // five flashes of about 0.1 s on, 0.1 s off, plus the request time
    let busy = false;

    function show(on) {
      btn.hidden = !on;
    }

    function label() {
      const text = getUIText(cfg.labelKey, cfg.labelText);
      btn.setAttribute("aria-label", text);
      btn.title = text;
    }

    async function refresh() {
      if (document.hidden) return;
      try {
        const values = await bulkGet([cfg.buttonParam, MASTER]);
        show(isOn(values[cfg.buttonParam]) && masterOn(values[MASTER]));
      } catch (_) {
        // keep the last state: a missed poll must not hide the button mid-drive
      }
    }

    btn.addEventListener("click", async () => {
      if (busy) return;
      busy = true;
      btn.classList.remove("is-error");
      btn.classList.add("is-firing");
      buzz();
      try {
        await postJson(cfg.api, {});
        setTimeout(() => {
          btn.classList.remove("is-firing");
          busy = false;
        }, FLASH_MS);
      } catch (err) {
        btn.classList.remove("is-firing");
        shake(btn);
        toast(cfg, err, cfg.failKey, cfg.failText);
        if (err && err.errorCode === cfg.hideCode) setTimeout(() => show(false), 1500);
        busy = false;
      }
    });

    window.addEventListener("carrot:paramchange", (event) => {
      const d = event.detail || {};
      if (d.name === cfg.buttonParam || d.name === MASTER) {
        if (!isOn(d.value)) show(false); else refresh();
      }
    });
    window.addEventListener("carrot:languagechange", label);
    document.addEventListener("visibilitychange", refresh);
    label();
    refresh();
    setInterval(refresh, 15000);
    return { refresh };
  }

  const BEAM_ERRORS = {
    obd_high_beam_off: ["obd_high_beam_off", "The high-beam button setting is off"],
    obd_high_beam_offroad: ["obd_high_beam_offroad", "The car must be on"],
    obd_high_beam_no_dongle: ["obd_high_beam_no_dongle", "The OBD dongle is not connected"],
  };
  const REVERSE_ERRORS = {
    obd_reverse_off: ["obd_reverse_off", "The reverse high beam button setting is off"],
    obd_reverse_offroad: ["obd_reverse_offroad", "The car must be on"],
    obd_reverse_no_dongle: ["obd_reverse_no_dongle", "The OBD dongle is not connected"],
  };

  lampToggle({
    id: "btnObdHighBeamLamp", api: "/api/obd/high_beam/lamp", buttonParam: "ObdHighBeamButton",
    lampParam: "ObdHighBeamLamp", onKey: "obd_high_beam_turn_on", onText: "Turn high beams on",
    offKey: "obd_high_beam_turn_off", offText: "Turn high beams off", errors: BEAM_ERRORS,
    failKey: "obd_high_beam_lamp_failed", failText: "Could not switch the high beams: ", hideCode: "obd_high_beam_off",
  });
  lampBlink({
    id: "btnObdHighBeam", api: "/api/obd/high_beam", buttonParam: "ObdHighBeamButton",
    labelKey: "obd_high_beam", labelText: "Flash high beams 5 times", errors: BEAM_ERRORS,
    failKey: "obd_high_beam_failed", failText: "Could not flash the high beams: ", hideCode: "obd_high_beam_off",
  });
  lampToggle({
    id: "btnObdReverse", api: "/api/obd/reverse_lamp", buttonParam: "ObdReverseButton", lampParam: "ObdReverseLamp",
    onKey: "obd_reverse_turn_on", onText: "Turn reverse high beam on",
    offKey: "obd_reverse_turn_off", offText: "Turn reverse high beam off", errors: REVERSE_ERRORS,
    failKey: "obd_reverse_failed", failText: "Could not switch the reverse high beam: ", hideCode: "obd_reverse_off",
  });
  lampBlink({
    id: "btnObdReverseBlink", api: "/api/obd/reverse_lamp/blink", buttonParam: "ObdReverseButton",
    labelKey: "obd_reverse_blink", labelText: "Flash reverse high beam 5 times", errors: REVERSE_ERRORS,
    failKey: "obd_reverse_blink_failed", failText: "Could not flash the reverse high beam: ", hideCode: "obd_reverse_off",
  });
})();
