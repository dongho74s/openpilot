import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const repo = (path) => readFileSync(new URL(`../../../../../${path}`, import.meta.url), "utf8");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node() {
  const element = { textContent: "", hidden: false, disabled: false, dataset: {}, children: [], attributes: {},
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; },
    setAttribute(name, value) { this.attributes[name] = value; } };
  element.all = () => [element, ...element.children.flatMap((child) => child.all())];
  element.words = () => element.all().map((item) => item.textContent).filter(Boolean).join("\n");
  return element;
}

function page(reply, { accept = true, language = "ko" } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const log = { posts: [], gets: [], timers: [], confirms: [], on: {}, reply, now: 1e9 };
  const context = vm.createContext({
    CURRENT_PAGE: "tools", LANG: language, window: { addEventListener() {} }, Date: class extends Date { static now() { return log.now; } },
    document: { hidden: false, addEventListener: (name, fn) => { log.on[name] = fn; }, getElementById: element, createElement: () => node() },
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    setTimeout: (fn, ms) => { log.timers.push([fn, ms]); return log.timers.length; }, clearTimeout() {},
    getJson: async (url) => { log.gets.push(url); if (log.reply instanceof Error) throw log.reply; return { ...log.reply }; },
    requestJson: async (url, options) => { log.posts.push([url, options.headers["X-HL-CSRF"], JSON.parse(options.body)]); if (log.refuse) throw log.refuse; return { ok: true }; },
    appConfirm: async (message, options) => { log.confirms.push([message, options]); await log.meanwhile?.(); return accept; },
  });
  vm.runInContext(read("js/pages/pedal.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  const button = () => { const flash = element("btnPedalFlash"); return element("pedalFlashBox").hidden || element("pedalCalRow").hidden ? undefined : flash; };
  return { context, element, log, settle, button };
}

const fitted = { ok: true, csrf: "token", connected: true, known: true, image: "bolt-2022", ready: "", live: { low: 305, high: 617, off: -1.1 }, job: null, record: null };

test("the section sits in Tools, hidden until a pedal is there", async () => {
  const html = read("index.html");
  assert.match(html, /<section id="pedalSetup"[^>]* hidden>/);
  assert.ok(html.indexOf("/js/generated/tools.js") > html.indexOf("/js/pages/pedal.js"));
  const without = page({ ...fitted, connected: false });
  await without.settle();
  assert.equal(without.element("pedalSetup").hidden, true);
  const having = page(fitted);
  await having.settle();
  assert.equal(having.element("pedalSetup").hidden, false);
  assert.equal(having.element("pedalSub").textContent, "연결됨 · 볼트 EUV 2022-23 맞춤 펌웨어가 있어요");
  assert.match(html, /<div id="pedalCalRow"[^>]*>\s*<div id="pedalFlashBox"><button id="btnPedalFlash"[^]*?<button id="btnPedalCal"/);
});

test("every code and stage the comma can report has words in every language", () => {
  const flash = repo("openpilot/selfdrive/pandad/pedal_flash.py");
  const server = repo("openpilot/selfdrive/carrot/server/features/pedal.py");
  const codes = [...flash.matchAll(/PedalError\('([a-z-]+)'/g), ...flash.matchAll(/code='([a-z-]+)'/g), ...server.matchAll(/'code': '([a-z-]+)'/g),
    ...server.matchAll(/(?:return|else) '([a-z-]+)'/g), ...flash.matchAll(/'(rejected|silent)'/g)].map((m) => `error_${m[1].replaceAll("-", "_")}`);
  const stages = [...flash.matchAll(/(?:tell|report)\('([a-z]+)'/g)].map((m) => `stage_${m[1]}`);
  const images = [...flash.matchAll(/^ {2}'([a-z0-9-]+)': \{'file'/gm)].map((m) => `image_${m[1].replaceAll("-", "_")}`);
  const used = [...read("js/pages/pedal.js").matchAll(/(?:text|pedalText)\("([a-z_]+)"/g)].map((m) => m[1]);
  assert.ok(codes.length > 12 && stages.length >= 4 && images.length === 2 && used.length > 10);
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const key of [...codes, ...stages, ...images, ...used, "sensors_good", "sensors_bad", "flash", "flash_again", "next_power", "next_press", "next_drive"]) assert.ok(words[`pedal_${key}`], `${language} pedal_${key}`);
  }
});

test("flashing needs the popup and sends the image that was shown", async () => {
  const no = page(fitted, { accept: false });
  await no.settle(); no.context.togglePedal(); await no.settle();
  assert.equal(no.log.gets.at(-1), "/api/pedal");
  await no.button().onclick();
  assert.equal(no.log.posts.length, 0);
  const yes = page(fitted);
  await yes.settle(); yes.context.togglePedal(); await yes.settle();
  await yes.button().onclick();
  assert.deepEqual(JSON.parse(JSON.stringify(yes.log.posts)), [["/api/pedal", "token", { action: "flash", image: "bolt-2022", confirmed: true }]]);
  assert.match(yes.log.confirms[0][0], /보관하지 못해요/);
  const made = page({ ...fitted, calibration: { step: "done", touched: false, kept: [{ name: "ab", at: 1766640000 }] }, record: { image: "fitted", state: "done", checked: true, kept: "ab" } });
  await made.settle(); made.context.togglePedal(); await made.settle();
  await made.button().onclick();
  assert.match(made.log.confirms[0][0], /마지막으로 구운 것은 .*보관돼 있어요/);
  const same = page({ ...fitted, record: { image: "bolt-2022", state: "done" } });
  await same.settle(); same.context.togglePedal(); await same.settle();
  await same.button().onclick();
  assert.match(same.log.confirms[0][0], /검증된 펌웨어는 언제든/);
});

test("no flashing with the car off, while driving, or without firmware for the car", async () => {
  for (const [change, words] of [[{ ready: "off" }, "전원을 켜면"], [{ ready: "drive" }, "P에 세우고"], [{ ready: "engine" }, "시동을 끄고"]]) {
    const { context, element, settle, button } = page({ ...fitted, ...change });
    await settle(); context.togglePedal(); await settle();
    assert.equal(button().disabled, true);
    assert.ok(element("pedalFlashWhy").textContent.includes(words) && !element("pedalFlashWhy").hidden);
  }
  for (const live of [fitted.live, null]) {
    const other = page({ ...fitted, live, image: null });
    await other.settle(); other.context.togglePedal(); await other.settle();
    assert.equal(other.button(), undefined);
    assert.equal(other.element("pedalSub").textContent, "검증된 펌웨어가 없습니다");
    assert.equal(other.element("pedalPanel").words(), "검증된 펌웨어가 없습니다");
  }
  for (const calibration of [{ step: null, touched: false, kept: [] }, null]) {   // off since the comma started: the car has not said its year
    const off = page({ ...fitted, live: null, known: false, image: null, likely: "traverse-2022", ready: "off", calibration });
    await off.settle();
    assert.equal(off.element("pedalSub").textContent, "트래버스 2022-23 맞춤 펌웨어가 있어요 · 차대번호 확인 전");
    assert.deepEqual([off.button().textContent, off.button().disabled], ["펌웨어 굽기", true]);
    assert.ok(off.element("pedalFlashWhy").textContent.includes("전원을 켜면"));
    assert.equal(off.element("btnPedalCal").hidden, !calibration);
    assert.equal(off.log.timers.at(-1)[1], 5000);
    off.context.togglePedal(); await off.settle();
    assert.match(off.element("pedalPanel").words(), /차대번호로 이 차에 맞는지/);
    off.log.reply = { ...fitted, image: "traverse-2022", calibration };
    off.context.refreshPedal(); await off.settle();
    assert.deepEqual([off.button().disabled, off.element("pedalFlashWhy").hidden], [false, true]);
    off.log.reply = { ...fitted, image: null, calibration };   // and it is another year
    off.context.refreshPedal(); await off.settle();
    assert.equal(off.button(), undefined);
    assert.equal(off.element("pedalSub").textContent, "검증된 펌웨어가 없습니다");
  }
  const mute = page({ ...fitted, known: false, image: null, likely: "traverse-2022" });   // on, and it did not say
  await mute.settle();
  assert.deepEqual([mute.button().disabled, mute.element("pedalFlashWhy").textContent], [true, "차 상태를 확인하지 못했어요"]);
  const silent = page({ ...fitted, live: null, known: false, image: null, ready: "off" });
  await silent.settle(); silent.context.togglePedal(); await silent.settle();
  assert.equal(silent.button(), undefined);
  assert.ok(silent.element("pedalPanel").words().includes("전원을 켜면"));
});

test("progress, the end and a flash that was cut off", async () => {
  const busy = page({ ...fitted, job: { state: "running", stage: "write", percent: 42, updated: 1 } });
  await busy.settle(); busy.context.togglePedal(); await busy.settle();
  assert.equal(busy.element("pedalSub").textContent, "펌웨어를 굽는 중 · 42%");
  assert.equal(busy.button().disabled, true);
  assert.equal(busy.element("pedalFlashWhy").hidden, true);
  assert.equal(busy.log.timers.at(-1)[1], 700);
  const measuring = page({ ...fitted, image: null, calibration: { step: "measure", touched: true }, job: { state: "running", image: "measure", stage: "write", percent: 42, updated: 1 } });
  await measuring.settle();
  assert.equal(measuring.element("pedalSub").textContent, "캘리브레이션을 끝내지 않았어요. 주행하지 마세요 · 42%");
  const asked = page({ ...fitted, image: null, calibration: { step: "measure", touched: false }, job: { state: "running", image: "measure", stage: "waiting" } });
  await asked.settle();
  assert.match(asked.element("pedalSub").textContent, /주행하지 마세요/);
  const stuck = page({ ...fitted, image: null, calibration: { step: "raw_rest", touched: true }, job: { state: "error", image: "measure", code: "open" } });
  await stuck.settle();
  assert.match(stuck.element("pedalSub").textContent, /주행하지 마세요.*재부팅/);
  const done = page({ ...fitted, job: { state: "done", tracks: [616, 305] }, record: { image: "bolt-2022", state: "done" } });
  await done.settle(); done.context.togglePedal(); await done.settle();
  assert.ok(done.element("pedalPanel").words().includes("끝까지 천천히"));
  assert.equal(done.button().textContent, "다시 굽기");
  const unsaved = page({ ...fitted, job: { state: "done", tracks: [616, 305] }, record: { image: "bolt-2022", state: "unfinished" } });
  await unsaved.settle();
  assert.equal(unsaved.element("pedalSub").textContent, "펌웨어를 구웠어요");
  const open = page({ ...fitted, job: { state: "error", code: "open" }, record: { image: "bolt-2022", state: "unfinished" } });
  await open.settle();
  assert.match(open.element("pedalSub").textContent, /재부팅/);
  const cut = page({ ...fitted, live: null, job: { state: "error", code: "interrupted" }, record: { image: "bolt-2022", state: "unfinished" } });
  await cut.settle(); cut.context.togglePedal(); await cut.settle();
  assert.match(cut.element("pedalSub").textContent, /다시 구워/);
  assert.equal(cut.button().disabled, false);
});

test("sensors that disagree are called out, with the card closed too", async () => {
  const { context, element, settle, button } = page({ ...fitted, live: { low: 366, high: 617, off: 18.6 } });
  await settle();
  assert.match(element("pedalSub").textContent, /18\.6%.*주행하지 마세요/);
  assert.equal(button().disabled, false);  // flashing may be what mends it
  context.togglePedal(); await settle();
  assert.equal(element("pedalPanel").words().match(/주행하지 마세요/g).length, 1);
  const flashed = page({ ...fitted, live: { low: 366, high: 617, off: 18.6 }, job: { state: "done", tracks: [366, 617] }, record: { image: "bolt-2022", state: "done" } });
  await flashed.settle();
  assert.match(flashed.element("pedalSub").textContent, /구웠어요 · .*18\.6%.*주행하지 마세요/);
  flashed.context.togglePedal(); await flashed.settle();
  assert.match(flashed.element("pedalPanel").words(), /주행하지 마세요/);
  assert.match(flashed.element("pedalPanel").words(), /끝까지 천천히/);
  flashed.log.reply = { ...flashed.log.reply, live: fitted.live };
  flashed.context.refreshPedal(); await flashed.settle();
  assert.equal(flashed.element("pedalSub").textContent, "펌웨어를 구웠어요");
});

test("a flash that has just begun never shows how the last one ended", async () => {
  const done = { ...fitted, job: { state: "done", tracks: [616, 305] }, record: { image: "bolt-2022", state: "done" } };
  const { context, element, log, settle, button } = page(done);
  await settle();
  const answers = [];
  context.getJson = () => new Promise((resolve, reject) => answers.push([resolve, reject]));
  context.refreshPedal();  // on its way when the button is pressed
  await button().onclick();
  const begun = () => {
    assert.equal(element("pedalSub").textContent, "준비하는 중");
    assert.equal(button().disabled, true);
    assert.doesNotMatch(element("pedalPanel").words(), /구웠어요|끝까지 천천히/);
  };
  begun();
  answers[0][0](done); await settle(); begun();
  answers[1][1](new Error("no answer")); await settle(); begun();
  assert.equal(log.timers.at(-1)[1], 700);
  log.timers.at(-1)[0](); answers[2][0]({ ...done, job: { state: "running", stage: "write", percent: 7 } }); await settle();
  assert.equal(element("pedalSub").textContent, "펌웨어를 굽는 중 · 7%");
  log.timers.at(-1)[0](); answers[3][0](done); await settle();
  assert.match(element("pedalPanel").words(), /끝까지 천천히/);
  assert.equal(log.posts.length, 1);
});

test("the end of the last flash is not shown while the answer to a new request is late or lost", async () => {
  const done = { ...fitted, job: { state: "done", tracks: [616, 305], updated: 100 }, record: { image: "bolt-2022", state: "done" }, calibration: { step: "done", touched: false, kept: [] } };
  const writing = { ...done, job: { state: "running", stage: "write", percent: 28, image: "bolt-2022", updated: 110 } };
  const ends = { done: [{ state: "done", tracks: [616, 305], updated: 120 }, "펌웨어를 구웠어요"], error: [{ state: "error", code: "battery", updated: 120 }, "배터리 전압이 낮아요"] };
  const refused = Object.assign(new Error("refused"), { status: 409, payload: { code: "drive" } });
  for (const open of [true, false]) {
    for (const [end, accepted] of [["ok", true], ["lost", true], ["lost", "done"], ["lost", "error"], ["lost", false], ["refused", false]]) {
      const { context, element, log, settle, button } = page(done);
      await settle();
      if (open) { context.togglePedal(); await settle(); }
      let answer;
      const begun = (at) => {
        assert.doesNotMatch(element("pedalSub").textContent + element("pedalPanel").words(), /구웠어요|끝까지 천천히|껐다가/, `${open} ${end} ${at}`);
        assert.deepEqual([button().disabled, element("btnPedalCal").disabled], [true, true], `${open} ${end} ${at}`);
      };
      context.requestJson = (...call) => { log.posts.push(call); return new Promise((resolve, reject) => { answer = [resolve, reject]; }); };
      const flashing = button().onclick();
      await settle();
      begun("asked");
      context.refreshPedal(); await settle();  // the comma has not got the request yet, and says how the last one ended
      begun("asked, and looked at");
      context.document.hidden = true;
      if (end === "ok") answer[0]({ ok: true }); else answer[1](end === "lost" ? new Error("network") : refused);
      log.reply = new Error("no answer");
      await flashing; await settle();
      context.document.hidden = false; log.on.visibilitychange();
      if (end !== "refused") begun("back");  // before the comma has answered
      await settle();
      if (end === "refused") {
        assert.match(element("pedalSub").textContent, /P에 세우고/);
        assert.equal(button().disabled, false);
        continue;
      }
      begun("answered");
      context.togglePedal(); await settle(); begun("toggled");
      context.togglePedal(); await settle(); begun("toggled again");
      const look = async (reply, ms) => { log.reply = reply; log.now += ms; assert.equal(log.timers.at(-1)[1], 700); log.timers.at(-1)[0](); await settle(); };
      if (end === "lost") {  // the comma is still looking at the car, and has not said that it took the request
        await look(done, 700); begun("not taken yet");
        context.togglePedal(); await settle(); begun("not taken yet, toggled");
        context.togglePedal(); await settle(); begun("not taken yet, toggled again");
        await look(new Error("no answer"), 700); begun("not taken yet, and no answer");
      }
      if (!accepted) {
        await look(done, 7000); begun("late");
        const { getJson } = context;
        context.getJson = async (url) => { log.now += 5000; return getJson(url); };
        await look(done, 1000); begun("from before the ten seconds were over, and read after them");  // Codex 2026-12-27
        context.getJson = getJson;
        await look(done, 0);
        assert.equal(element("pedalSub").textContent, "문제가 생겼어요");
        assert.equal(button().disabled, false);
        continue;
      }
      if (accepted === true) {
        await look(writing, 700);
        assert.equal(element("pedalSub").textContent, "펌웨어를 굽는 중 · 28%");
      }
      const [job, words] = ends[accepted === true ? "done" : accepted];
      await look({ ...done, job }, 20000);
      assert.match(element("pedalSub").textContent, new RegExp(words));
      assert.equal(button().disabled, false);
    }
  }
});

test("a refused look from before the flash does not end the looking", async () => {
  const { context, element, log, settle, button } = page(fitted);
  await settle();
  const answers = [];
  context.getJson = () => new Promise((resolve, reject) => answers.push([resolve, reject]));
  context.refreshPedal();
  await button().onclick();
  answers[0][1](Object.assign(new Error("gone"), { status: 404 })); await settle();
  assert.equal(answers.length, 2);
  answers[1][0]({ ...fitted, job: { state: "running", stage: "find" } }); await settle();
  assert.equal(element("pedalSub").textContent, "페달을 찾는 중");
  assert.equal(log.timers.at(-1)[1], 700);
});

test("nothing is asked for when the car changed while the popup was open", async () => {
  for (const change of [{ image: null, known: false, likely: "bolt-2022" }, { ready: "drive" }, { ready: "off", live: null }, { job: { state: "running", stage: "find" } }, { image: "traverse-2022" }, { connected: false }]) {
    const { context, log, settle, button } = page(fitted);
    await settle();
    log.meanwhile = async () => { log.reply = { ...fitted, ...change }; context.refreshPedal(); await settle(); };
    await button().onclick();
    assert.deepEqual([log.confirms.length, log.posts.length], [1, 0], JSON.stringify(change));
  }
  const early = page({ ...fitted, image: null, known: false, likely: "bolt-2022" });
  await early.settle();
  await early.context.flashPedal();
  assert.deepEqual([early.log.confirms.length, early.log.posts.length], [0, 0]);
});

test("after the car was turned on it is looked at again soon", async () => {
  const { context, log, settle } = page({ ...fitted, ready: "off", live: null });
  await settle();
  log.reply = { ...fitted, ready: "drive" };
  context.refreshPedal(); await settle();
  assert.equal(log.timers.at(-1)[1], 5000);
  const driving = page({ ...fitted, ready: "drive" });
  await driving.settle();
  assert.equal(driving.log.timers.at(-1)[1], 20000);
});

test("the name of the firmware is there after a calibration too, with the car off", async () => {
  const { context, element, settle } = page({ ...fitted, live: null, known: false, image: null, likely: "traverse-2022", ready: "off",
    calibration: { step: "done", touched: false, kept: [] }, record: { image: "fitted", state: "done" } });
  await settle(); context.togglePedal(); await settle();
  assert.equal(element("pedalSub").textContent, "이 차에 맞춘 펌웨어를 구웠어요");
  assert.match(element("pedalPanel").words(), /구울 펌웨어: 트래버스 2022-23 맞춤 · 차대번호 확인 전/);
});

test("a car with a verified firmware offers both, and what was made before", async () => {
  const kept = [{ name: "bb", at: 1766640000 }, { name: "aa", at: 1766550000 }];
  const both = page({ ...fitted, calibration: { step: "done", touched: false, kept }, record: { image: "fitted", state: "done", checked: true, kept: "bb" } });
  const put = [];
  both.context.restorePedalCal = (...call) => put.push(call);
  await both.settle(); both.context.togglePedal(); await both.settle();
  assert.equal(both.element("pedalSub").textContent, "이 차에 맞춘 펌웨어를 구웠어요");
  assert.equal(both.element("pedalCalRow").hidden, false);
  assert.equal(both.element("btnPedalCal").textContent, "다시 캘리브레이션하기");
  const buttons = both.element("pedalPanel").all().filter((item) => item.onclick);
  assert.deepEqual(buttons.map((item) => item.textContent), ["되돌리기", "되돌리기"]);      // nobody can read what is on it: even the last one
  assert.equal((both.element("pedalPanel").words().match(/마지막으로 구웠어요/g) || []).length, 1);
  assert.equal(both.button().textContent, "펌웨어 굽기");
  buttons[1].onclick();
  assert.equal(put[0][0], "aa");
  const later = page({ ...fitted, calibration: { step: "done", touched: false, kept }, record: { image: "bolt-2022", state: "done" } });      // the verified one came after it
  await later.settle(); later.context.togglePedal(); await later.settle();
  assert.deepEqual(later.element("pedalPanel").all().filter((item) => item.onclick).map((item) => item.textContent), ["되돌리기", "되돌리기"]);
  assert.equal(later.button().textContent, "다시 굽기");
});
