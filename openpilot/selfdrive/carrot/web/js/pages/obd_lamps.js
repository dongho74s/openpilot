"use strict";

/* Drive-screen lamp buttons (GM car, OBD dongle). Each pair shows while its setting is on:
   - ObdHighBeamButton: high beam held on/off (POST /api/obd/high_beam/lamp, ObdHighBeamLamp) and five fast flashes
     (POST /api/obd/high_beam).
   - ObdReverseButton: reverse high beam (reverse lamps) held on/off (POST /api/obd/reverse_lamp, ObdReverseLamp) and five
     fast flashes (POST /api/obd/reverse_lamp/blink).
   The buttons sit in the drive screen's remote window (js/pages/drive_remote.js), which also shows the dongle status
   this file announces (carrot:obdstatus).
   - ObdTurnButtons: left lane change (POST /api/obd/lane_change {side, press_mono}), hazards held on/off (POST
     /api/obd/hazard, ObdHazardLamp) and right lane change. A lane-change button is lit while the BCM answers the
     dongle's turn-on for its side (GET /api/obd/hazard answers "ack"); a press nothing came of within LANE_ACCEPT_MS
     says so (judged only on polls started after the press was taken). press_mono is the tap time on the device's
     clock: the largest "mono" minus local receive time among the answers of the last CLOCK_KEEP_MS, plus the tap's
     local time (the click event's own time stamp when it has one, so a busy page does not make the tap look newer).
     That is never later than the true tap time, so the server's "arrived more than 1.5 s after the tap" refusal (a
     slow remote connection) never lets a late press through. Presses are numbered (page, seq): the server drops an
     older one that lands after a newer one.
   A toggle is lit when obd_control reports the lamp on, pulsing while switched on but not lit yet (connecting, or the
   car is not a GM car). The hazard toggle numbers its presses too and sends each at once, so OFF never waits behind a
   stalled ON; an ON carries its press_mono (the server refuses one over 3 s old), and one with no answer within
   REQUEST_TIMEOUT_MS stays shown as asked so the next press asks the other way. A blink button flashes while
   obd_control plays the five flashes.
   ObdControl, the OBD control master switch, hides them all while off (the server also refuses presses then).
   Cruise set-speed buttons (always there, no dongle or setting needed): -5 and +5 (POST /api/cruise/speed_step
   {dir, press_mono, page, seq, shown}, the same tap time and numbering as a lane change, plus the set speed shown; GET answers the device clock). The car
   moves the set speed to the next multiple of 5 km/h only while openpilot is engaged; while the newest live state says
   openpilot is off (CarrotDriveRemote.engagement(), js/pages/drive_remote.js) a tap only says so. */
(function () {
  const MASTER = "ObdControl";
  const REQUEST_TIMEOUT_MS = 6000;
  const PAGE_ID = Math.random().toString(36).slice(2, 10) + Date.now().toString(36);
  const COMMON_ERRORS = {
    obd_request_timeout: ["obd_request_timeout", "No answer from the car. Check the connection"],
  };

  function nowMs() {   // a clock the wall clock's corrections do not move
    return typeof performance !== "undefined" && performance && typeof performance.now === "function"
      ? performance.now() : Date.now();
  }

  // The tap's local time: the click event's own stamp when it is on the nowMs() timeline (never later than now; an
  // old one is kept as it is, so the server sees how old the press really is).
  function tapTime(event) {
    const now = nowMs();
    const ts = event && typeof event.timeStamp === "number" ? event.timeStamp : NaN;
    return Number.isFinite(ts) && ts > 0 && ts <= now ? ts : now;
  }

  /* The device clock, from the "mono" of /api/obd/hazard answers. Each reading's offset is at most the true one (the
     device read its clock before the answer got here): the largest recent one is the closest that is never ahead. */
  const CLOCK_KEEP_MS = 30000;   // readings used for a press; with none that recent a press reads the clock first
  let deviceClock = [];          // {off, at}: device clock minus local clock (s), and when it was read (local ms)

  function recordClock(answer, at) {
    if (answer && typeof answer.mono === "number" && Number.isFinite(answer.mono)) {
      deviceClock = deviceClock.filter((c) => at - c.at <= CLOCK_KEEP_MS).slice(-15);
      deviceClock.push({ off: answer.mono - at / 1000, at });
    }
  }

  function clockOffsetAt(at) {
    let best = null;
    for (const c of deviceClock) {
      if (at - c.at <= CLOCK_KEEP_MS && (best === null || c.off > best)) best = c.off;
    }
    return best;
  }

  async function deviceTime(tapAt, url) {
    let off = clockOffsetAt(tapAt);
    if (off === null) {   // a reading taken after the tap still never puts the tap later
      recordClock(await within(getJson(url)), nowMs());
      off = clockOffsetAt(tapAt);
    }
    if (off === null) {
      const err = new Error("no device clock");
      err.errorCode = "obd_request_timeout";
      err.notSent = true;
      throw err;
    }
    return off + tapAt / 1000;
  }

  /* The request's answer, or a rejection once REQUEST_TIMEOUT_MS passed without one (the request itself may still land). */
  function within(promise) {
    return new Promise((resolve, reject) => {
      const timer = setTimeout(() => {
        const err = new Error("timeout");
        err.errorCode = "obd_request_timeout";
        reject(err);
      }, REQUEST_TIMEOUT_MS);
      promise.then((v) => { clearTimeout(timer); resolve(v); }, (e) => { clearTimeout(timer); reject(e); });
    });
  }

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
    const code = err && err.errorCode;
    const known = cfg.errors[code] || COMMON_ERRORS[code];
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
    let seq = 0;        // cfg.ordered: this page's press number
    let inflight = 0;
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
          if (cfg.ordered) recordClock(answer, nowMs());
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

    async function sendOrdered(want, tapAt) {
      const mine = ++seq;   // numbered at the tap: a later press outranks it even if this one waits for the clock
      inflight += 1;
      busy = true;
      try {
        const body = { on: want, page: PAGE_ID, seq: mine };
        if (want) body.press_mono = await deviceTime(tapAt, cfg.api);   // the server refuses a stale ON
        const answer = await within(postJson(cfg.api, body));
        recordClock(answer, nowMs());
        if (mine === seq) apply(answer);
      } catch (err) {
        if (mine === seq && !(err && err.errorCode === cfg.staleCode)) {
          // no answer from the server (timeout, network error): it may still land, so keep showing it as asked (the
          // next press asks the other way, and the poll shows what happened); a refusal, or nothing sent, is final
          if ((err && typeof err.status === "number") || (err && err.notSent)) state.on = !want;
          render();
          fail(err);
        }
      } finally {
        inflight -= 1;
        busy = inflight > 0;
      }
      schedule();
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

    btn.addEventListener("click", (event) => {
      const tapAt = tapTime(event);
      clicks += 1;
      const want = !state.on;
      state.on = want;   // show the change at once; the answer (or the next poll) corrects it
      render();
      buzz();
      if (cfg.ordered) {
        sendOrdered(want, tapAt);   // at once: the server drops an older press that lands after this one
        return;
      }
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

  /* Lane-change buttons: one press asks for one lane change; the buttons share one poll of the dongle's flashing side. */
  function laneButtons(cfg) {
    const buttons = cfg.ids.map((id) => document.getElementById(id)).filter(Boolean);
    if (!buttons.length) return null;
    const LANE_ACCEPT_MS = 2500;   // DesireHelper waits up to 1.5 s for the answered turn-on, then a poll shows it
    const POLL_FAST_MS = 400;      // after a press: show the blinking soon after it starts
    const FAST_FOR_MS = 12000;     // a change waits up to ~4 s, then takes ~5 s
    const POLL_SHOWN_MS = 3000;
    const POLL_HIDDEN_MS = 15000;
    let shown = false;
    let ack = null;
    let timer = null;
    let fastUntil = 0;
    let pending = null;   // {side, tapped, at, sent}: a press not yet seen answered (poll numbers, see refresh)
    let seq = 0;
    let polls = 0;        // number of the last poll sent: an answer says something about a press only if sent after it

    async function fetchState() {
      const answer = await within(getJson(cfg.api));
      recordClock(answer, nowMs());
      return answer;
    }

    function label() {
      for (const btn of buttons) {
        const key = btn.dataset.side === "left" ? "obd_lane_left" : "obd_lane_right";
        const text = getUIText(key, btn.dataset.side === "left" ? "Change lanes to the left" : "Change lanes to the right");
        btn.setAttribute("aria-label", text);
        btn.title = text;
      }
    }

    function render() {
      for (const btn of buttons) {
        btn.hidden = !shown;
        btn.classList.toggle("is-on", ack === btn.dataset.side);
        btn.classList.toggle("is-firing", !!pending && pending.side === btn.dataset.side && ack !== pending.side);
      }
    }

    // started: the number of the poll this answer is for (a poll from before a press says nothing about it)
    function apply(answer, started) {
      if (!answer || typeof answer !== "object") return;
      shown = !!answer.button;
      ack = answer.ack === "left" || answer.ack === "right" ? answer.ack : null;
      if (typeof window.dispatchEvent === "function" && typeof CustomEvent === "function") {
        window.dispatchEvent(new CustomEvent("carrot:obdstatus", { detail: answer }));   // the remote window's dongle line
      }
      if (pending && started > pending.tapped && ack === pending.side) pending = null;   // the BCM answers that side
      if (pending && pending.sent && started > pending.after && Date.now() - pending.at >= LANE_ACCEPT_MS) {
        // judged only on a poll sent after the server took it
        pending = null;
        if (typeof showAppToast === "function") {
          showAppToast(getUIText("obd_lane_change_ignored",
            "The lane change was not taken (it needs openpilot steering at 30 km/h or more and the turn signal answering)"),
          { tone: "error" });
        }
      }
      render();
    }

    function schedule() {
      clearTimeout(timer);
      const ms = !shown ? POLL_HIDDEN_MS : (Date.now() < fastUntil ? POLL_FAST_MS : POLL_SHOWN_MS);
      timer = setTimeout(refresh, ms);
    }

    async function refresh() {
      if (!document.hidden) {
        const started = ++polls;
        try {
          apply(await fetchState(), started);
        } catch (_) {
          // keep the last state: a missed poll must not hide the buttons mid-drive
        }
      }
      schedule();
    }

    for (const btn of buttons) {
      btn.addEventListener("click", async (event) => {
        const side = btn.dataset.side;
        const tapAt = tapTime(event);
        const mine = ++seq;
        buzz();
        const press = { side, tapped: polls, at: Date.now(), after: Infinity, sent: false };
        pending = press;
        fastUntil = Date.now() + FAST_FOR_MS;
        render();
        try {
          const pressMono = await deviceTime(tapAt, cfg.api);
          await within(postJson(cfg.post, { side, press_mono: pressMono, page: PAGE_ID, seq: mine }));
          press.at = Date.now();   // count from the answer: the request went out just now
          press.after = polls;     // judged only on polls sent from here on
          press.sent = true;
        } catch (err) {
          if (pending === press) pending = null;
          render();
          if (!(err && err.errorCode === "obd_lane_change_stale")) {   // stale: a newer press took over, nothing to say
            shake(btn);
            toast(cfg, err, cfg.failKey, cfg.failText);
            if (err && err.errorCode === cfg.hideCode) setTimeout(() => { shown = false; render(); }, 1500);
          }
        }
        refresh();
      });
    }

    window.addEventListener("carrot:paramchange", (event) => {
      const d = event.detail || {};
      if (d.name === cfg.buttonParam || d.name === MASTER) {
        if (!isOn(d.value)) { shown = false; render(); schedule(); } else refresh();
      }
    });
    window.addEventListener("carrot:languagechange", label);
    window.addEventListener("carrot:obdstatusrequest", refresh);   // the remote window opened: fresh dongle status
    document.addEventListener("visibilitychange", () => { if (!document.hidden) refresh(); });
    label();
    render();
    refresh();
    return { refresh };
  }

  /* Cruise set-speed steps: each tap goes out at once with its own number (a later tap outranks an earlier one that
     lands after it). Nothing to poll: the remote window shows the set speed from the live stream. */
  function speedButtons(cfg) {
    const buttons = cfg.ids.map((id) => document.getElementById(id)).filter(Boolean);
    const group = document.getElementById(cfg.groupId);
    if (!buttons.length) return null;
    let seq = 0;

    function label() {
      for (const btn of buttons) {
        const up = btn.dataset.dir === "up";
        const text = up ? getUIText("cruise_step_up", "Raise the set speed by 5")
          : getUIText("cruise_step_down", "Lower the set speed by 5");
        btn.setAttribute("aria-label", text);
        btn.title = text;
      }
    }

    const setOut = document.getElementById(cfg.shownId || "driveRemoteCruiseSet");

    function render() {
      const off = !!group && group.dataset.state === "off";
      for (const btn of buttons) btn.setAttribute("aria-disabled", off ? "true" : "false");
    }

    for (const btn of buttons) {
      btn.addEventListener("click", async (event) => {
        const dir = btn.dataset.dir;
        const tapAt = tapTime(event);
        // refused when either the window shows Off or the newest live state at this moment says off (the window redraws
        // every 200 ms): never sent while Off is on screen, nor after an off that has not been drawn yet
        const remote = window.CarrotDriveRemote;
        const fresh = remote && typeof remote.engagement === "function" ? remote.engagement() : "";
        const drawn = group ? group.dataset.state : "";
        // the set speed the window shows now: the car never steps from a value raised since (a road limit, say)
        const shownText = setOut ? String(setOut.textContent || "").trim() : "";
        const shown = /^[0-9]{1,3}$/.test(shownText) ? Number(shownText) : null;
        if (fresh === "off" || drawn === "off") {   // openpilot is off: the car would drop it
          shake(btn);
          if (typeof showAppToast === "function") {
            showAppToast(getUIText("cruise_step_not_engaged", "The set speed changes only while openpilot is on"),
              { tone: "error" });
          }
          return;
        }
        const mine = ++seq;
        buzz();
        btn.classList.add("is-firing");
        try {
          const pressMono = await deviceTime(tapAt, cfg.api);
          await within(postJson(cfg.api, { dir, press_mono: pressMono, page: PAGE_ID, seq: mine, shown }));
        } catch (err) {
          if (!(err && err.errorCode === cfg.staleCode)) {   // stale: a newer tap took over, nothing to say
            shake(btn);
            toast(cfg, err, cfg.failKey, cfg.failText);
          }
        } finally {
          btn.classList.remove("is-firing");
        }
      });
    }

    if (group && typeof MutationObserver === "function") {
      new MutationObserver(render).observe(group, { attributes: true, attributeFilter: ["data-state"] });
    }
    window.addEventListener("carrot:languagechange", label);
    label();
    render();
    return { render };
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

  const TURN_ERRORS = {
    obd_turn_buttons_off: ["obd_turn_buttons_off", "The lane-change and hazard button setting is off"],
    obd_turn_offroad: ["obd_turn_offroad", "The car must be on"],
    obd_turn_no_dongle: ["obd_turn_no_dongle", "The OBD dongle is not connected"],
    obd_lane_change_no_hold: ["obd_lane_change_no_hold", "Turn on 'Keep the turn signal on during lane changes' first"],
    obd_lane_change_late: ["obd_lane_change_late", "The press reached the car too late and was dropped. Press again"],
    obd_lane_change_hazard: ["obd_lane_change_hazard", "No lane change while the hazards are on"],
    obd_hazard_late: ["obd_hazard_late", "The press reached the car too late and was dropped. Press again"],
  };

  const CRUISE_STEP_ERRORS = {
    cruise_step_offroad: ["cruise_step_offroad", "The car must be on"],
    cruise_step_late: ["cruise_step_late", "The press reached the car too late and was dropped. Press again"],
  };

  speedButtons({
    ids: ["btnCruiseDown", "btnCruiseUp"], groupId: "driveRemoteCruise", api: "/api/cruise/speed_step",
    errors: CRUISE_STEP_ERRORS, failKey: "cruise_step_failed", failText: "Could not change the set speed: ",
    staleCode: "cruise_step_stale",
  });
  laneButtons({
    ids: ["btnObdLaneLeft", "btnObdLaneRight"], api: "/api/obd/hazard", post: "/api/obd/lane_change",
    buttonParam: "ObdTurnButtons", errors: TURN_ERRORS, failKey: "obd_lane_change_failed",
    failText: "Could not send the lane change: ", hideCode: "obd_turn_buttons_off",
  });
  lampToggle({
    id: "btnObdHazard", api: "/api/obd/hazard", buttonParam: "ObdTurnButtons", lampParam: "ObdHazardLamp",
    onKey: "obd_hazard_turn_on", onText: "Turn hazards on", offKey: "obd_hazard_turn_off", offText: "Turn hazards off",
    errors: TURN_ERRORS, failKey: "obd_hazard_failed", failText: "Could not switch the hazards: ",
    hideCode: "obd_turn_buttons_off", ordered: true, staleCode: "obd_hazard_stale",
  });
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
