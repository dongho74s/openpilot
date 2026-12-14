"use strict";

/* Drive-screen high-beam button (setting ObdHighBeamButton, Traverse). One press asks obd_control, through
   POST /api/obd/high_beam, to flash the high beams twice over the OBD dongle. Shown only while the setting is on. */
(function () {
  const btn = document.getElementById("btnObdHighBeam");
  if (!btn) return;

  const ERRORS = {
    obd_high_beam_off: ["obd_high_beam_off", "The high-beam button setting is off"],
    obd_high_beam_offroad: ["obd_high_beam_offroad", "The car must be on"],
    obd_high_beam_no_dongle: ["obd_high_beam_no_dongle", "The OBD dongle is not connected"],
  };
  const FLASH_MS = 1500;   // two flashes of 0.4 s on, 0.35 s off
  let busy = false;

  function isOn(value) {
    return value === true || Number(value) === 1;
  }

  function show(on) {
    btn.hidden = !on;
  }

  function label() {
    const text = getUIText("obd_high_beam", "Flash high beams");
    btn.setAttribute("aria-label", text);
    btn.title = text;
  }

  async function refresh() {
    if (document.hidden) return;
    try {
      const values = await bulkGet(["ObdHighBeamButton"]);
      show(isOn(values.ObdHighBeamButton));
    } catch (_) {
      // keep the last state: a missed poll must not hide the button mid-drive
    }
  }

  function fail(err) {
    btn.classList.remove("is-firing");
    void btn.offsetWidth;   // restart the shake
    btn.classList.add("is-error");
    const known = ERRORS[err && err.errorCode];
    const message = known
      ? getUIText(known[0], known[1])
      : getUIText("obd_high_beam_failed", "Could not flash the high beams: ") + ((err && err.message) || "");
    if (typeof showAppToast === "function") showAppToast(message, { tone: "error" });
    if (err && err.errorCode === "obd_high_beam_off") setTimeout(() => show(false), 1500);
  }

  btn.addEventListener("click", async () => {
    if (busy) return;
    busy = true;
    btn.classList.remove("is-error");
    btn.classList.add("is-firing");
    try {
      if (navigator.vibrate) navigator.vibrate(25);
    } catch (_) {
      // no vibration on this browser
    }
    try {
      await postJson("/api/obd/high_beam", {});
      setTimeout(() => {
        btn.classList.remove("is-firing");
        busy = false;
      }, FLASH_MS);
    } catch (err) {
      fail(err);
      busy = false;
    }
  });

  window.addEventListener("carrot:paramchange", (event) => {
    if (event.detail && event.detail.name === "ObdHighBeamButton") show(isOn(event.detail.value));
  });
  window.addEventListener("carrot:languagechange", label);
  document.addEventListener("visibilitychange", refresh);
  label();
  refresh();
  setInterval(refresh, 15000);
})();
