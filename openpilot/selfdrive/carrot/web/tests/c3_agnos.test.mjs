import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const server = readFileSync(new URL("../../server/features/c3_agnos.py", import.meta.url), "utf8");

function strings(language) {
  const context = { window: { CarrotTranslations: { packs: {}, register(name, pack) { this.packs[name] = pack; } } } };
  context.globalThis = context;
  vm.runInNewContext(read(`js/translations/${language}.js`), context);
  return context.window.CarrotTranslations.packs[language]?.strings || context.window.CarrotTranslations.packs[language];
}

function node(tag = "div") {
  const element = { tag, textContent: "", hidden: false, disabled: false, dataset: {}, children: [], attributes: {},
    append(...items) { this.children.push(...items); }, replaceChildren(...items) { this.children = items; },
    setAttribute(name, value) { this.attributes[name] = value; } };
  element.all = () => [element, ...element.children.flatMap((child) => child.all())];
  element.words = () => element.all().map((item) => item.textContent).filter(Boolean).join("\n");
  return element;
}

const fail = (status, code) => Object.assign(new Error("no"), { status, payload: code ? { code } : null });

async function page(reply, { accept = true, language = "ko", open = true } = {}) {
  const words = strings(language);
  const elements = new Map();
  const element = (id) => { if (!elements.has(id)) elements.set(id, node()); return elements.get(id); };
  const log = { posts: [], gets: [], timers: [], confirms: [], copies: [], reply, report: { text: "기기: comma tici\nAGNOS: 20.8" } };
  const context = vm.createContext({
    CURRENT_PAGE: "tools", LANG: language, window: { addEventListener() {} },
    document: { hidden: false, addEventListener() {}, getElementById: element, createElement: (tag) => node(tag) },
    getUIText: (key, fallback = "", vars = null) => Object.entries(vars || {}).reduce((out, [k, v]) => out.replaceAll(`{${k}}`, String(v)), words[key] ?? fallback),
    setTimeout: (fn, ms) => { log.timers.push([fn, ms]); return log.timers.length; }, clearTimeout() {},
    getJson: async (url) => {
      log.gets.push(url);
      const answer = url.endsWith("/report") ? await log.report : log.reply;
      if (answer instanceof Error) throw answer;
      return { ...answer };
    },
    requestJson: async (url, options) => {
      log.posts.push([url, options.headers["X-HL-CSRF"], JSON.parse(options.body)]);
      await log.during?.();
      if (log.refuse) throw log.refuse;
      return { ok: true };
    },
    appConfirm: async (message, options) => { log.confirms.push([message, options]); await log.meanwhile?.(); return accept; },
    copyToClipboard: async (text) => { log.copies.push(text); return log.copies.length > 1; },
  });
  vm.runInContext(read("js/pages/c3_agnos.js"), context);
  const settle = async () => { for (let i = 0; i < 20; i++) await null; };
  await settle();
  const panel = element("c3AgnosPanel");
  const buttons = () => panel.all().filter((item) => item.tag === "button");
  const button = (label) => buttons().find((item) => item.textContent === label);
  const again = async (value) => { log.reply = value; await context.refreshC3Agnos(); await settle(); };
  if (open && reply?.c3) { element("btnC3Agnos").onclick(); await settle(); }
  return { context, element, log, settle, panel, buttons, button, again, sub: () => element("c3AgnosSub").textContent };
}

const ready = { ok: true, csrf: "token", c3: true, version: "19.8", phase: "ready", starts: 0, limit: 3, reason: "", offer: "on", blocked: "", job: null, failure: null, records: [] };
const on20 = { ...ready, version: "20.8", phase: "confirmed", offer: "off" };

test("only a C3 sees the section, and other devices are asked once", async () => {
  const html = read("index.html");
  assert.match(html, /<section id="c3Agnos"[^>]* hidden>/);
  assert.ok(html.indexOf("/js/pages/c3_agnos.js") > html.indexOf("/js/shared/utils.js"));
  for (const reply of [{ ok: true, csrf: "token", c3: false }, fail(404), fail(403)]) {
    const other = await page(reply);
    assert.equal(other.element("c3Agnos").hidden, true);
    assert.deepEqual([other.log.gets.length, other.log.timers.length], [1, 0]);
  }
  const c3 = await page(ready, { open: false });
  assert.equal(c3.element("c3Agnos").hidden, false);
  assert.equal(c3.element("c3AgnosPanel").hidden, true);
  assert.equal(c3.sub(), "지금은 19.8 · 20.8을 켜 볼 수 있어요");
});

test("a lost answer does not end the looking: the comma restarts in between", async () => {
  const p = await page(ready);
  await p.again(new TypeError("Failed to fetch"));
  assert.equal(p.element("c3Agnos").hidden, false);
  assert.ok(p.log.timers.length > 1);
});

test("every state, stage and refusal of the comma has words in every language", () => {
  const phases = ["ready", "installed", "testing", "confirmed", "returning", "leaving", "other", "unknown"];
  for (const phase of phases) assert.ok(server.includes(`'${phase}'`), phase);
  const codes = [...server.matchAll(/return '([a-z0-9]+)'\n/g), ...server.matchAll(/'code': '([a-z]+)'/g), ...server.matchAll(/blocked = '([a-z]+)'/g)].map((m) => `error_${m[1]}`);
  assert.deepEqual([...new Set(codes)].sort(), ["c3", "changed", "drive", "report", "running", "start", "update", "waits"].map((code) => `error_${code}`));
  const stages = ["prepare", "download", "install", "reboot"];
  for (const stage of stages) assert.ok(server.includes(`'${stage}'`), stage);
  const used = [...read("js/pages/c3_agnos.js").matchAll(/(?:text|c3AgnosText)\("([a-z_0-9]+)"/g)].map((m) => m[1]);
  assert.ok(used.length > 10);
  const keys = [...phases, ...codes, ...stages.map((stage) => `stage_${stage}`), ...used, "about_confirmed_only", "stage_off", "error_unexpected", "copied", "copy_failed", "report_busy", "report_again",
    ...["ready", "installed", "testing", "confirmed", "returning", "leaving"].map((phase) => `about_${phase}`),
    ...["on", "off", "cancel"].flatMap((offer) => [offer, `${offer}_yes`, `confirm_${offer}`])];
  for (const language of ["ko", "en", "zh"]) {
    const words = strings(language);
    for (const key of keys) assert.ok(words[`c3_agnos_${key}`], `${language} ${key}`);
  }
  assert.ok(Object.entries(strings("ko")).every(([key, value]) => !key.startsWith("c3_agnos_") || !String(value).includes("당근")));
});

test("installing asks first, says what happens, and then shows how it goes", async () => {
  const p = await page(ready);
  assert.match(p.panel.words(), /약 500MB/);
  assert.match(p.panel.words(), /3번 켜도 그렇지 않으면/);
  assert.deepEqual(p.buttons().map((item) => item.textContent), ["20.8 설치하고 재부팅"]);
  p.log.during = () => { assert.equal(p.sub(), "준비하는 중"); assert.equal(p.button("20.8 설치하고 재부팅"), undefined); };
  p.log.reply = { ...ready, offer: "on", job: { action: "on", stage: "download", percent: 41 } };
  await p.button("20.8 설치하고 재부팅").onclick();
  await p.settle();
  assert.deepEqual(p.log.posts, [["/api/c3_agnos", "token", { action: "on", confirmed: true }]]);
  assert.match(p.log.confirms[0][0], /시동을 걸거나 전원을 끄지 마세요[^]*실제 C3에서는 아직/);
  assert.equal(p.sub(), "받는 중 41%");
  assert.equal(p.panel.all().find((item) => item.tag === "progress").value, 41);
  assert.equal(p.buttons().length, 0);
  assert.equal(p.log.timers.at(-1)[1], 1000);
  await p.again({ ...ready, phase: "installed", offer: "off", job: { action: "on", stage: "reboot", percent: null } });
  assert.equal(p.sub(), "곧 재부팅해요");
});

test("declined, blocked or changed meanwhile, nothing is sent", async () => {
  const no = await page(ready, { accept: false });
  await no.button("20.8 설치하고 재부팅").onclick();
  const driving = await page({ ...ready, blocked: "drive" });
  assert.equal(driving.button("20.8 설치하고 재부팅").disabled, true);
  assert.match(driving.panel.words(), /시동을 끄고/);
  await driving.context.runC3Agnos();
  const changed = await page(ready);
  changed.log.meanwhile = () => changed.again({ ...ready, blocked: "drive" });
  await changed.button("20.8 설치하고 재부팅").onclick();
  const other = await page(ready);
  other.log.meanwhile = () => other.again(on20);
  await other.button("20.8 설치하고 재부팅").onclick();
  assert.deepEqual([no, driving, changed, other].flatMap((p) => p.log.posts), []);
});

test("a refusal and a failed installation say why, and it can be tried again", async () => {
  const p = await page(ready);
  p.log.refuse = fail(409, "update");
  await p.button("20.8 설치하고 재부팅").onclick();
  await p.settle();
  assert.match(p.panel.words(), /소프트웨어 업데이트가 끝난 뒤에/);
  assert.equal(p.button("20.8 설치하고 재부팅").disabled, false);
  await p.again({ ...ready, blocked: "update" });
  assert.equal(p.panel.words().match(/소프트웨어 업데이트가/g).length, 1);
  await p.again(ready);
  assert.doesNotMatch(p.panel.words(), /소프트웨어 업데이트가/);
  const failed = await page({ ...ready, failure: "설치하지 못했어요. 계속 19.8로 켜져요." });
  assert.match(failed.panel.words(), /설치하지 못했어요/);
  assert.ok(failed.button("20.8 설치하고 재부팅"));
});

test("going back and taking back an installation have their own words, but both are off", async () => {
  const back = await page(on20);
  await back.button("19.8로 되돌리기").onclick();
  assert.match(back.log.confirms[0][0], /재부팅하고 19.8로 켜져요/);
  const cancel = await page({ ...ready, phase: "installed", offer: "off" });
  await cancel.button("설치 취소").onclick();
  assert.match(cancel.log.confirms[0][0], /계속 19.8로 켜져요/);
  for (const p of [back, cancel]) assert.deepEqual(p.log.posts.map((post) => post[2].action), ["off"]);
});

test("the page that tapped second shows how the first one ended", async () => {
  const p = await page(ready);
  p.log.refuse = fail(409, "running");
  await p.button("20.8 설치하고 재부팅").onclick();
  await p.again({ ...ready, job: { action: "on", stage: "download", percent: 12 } });
  await p.again({ ...ready, failure: "설치하지 못했어요. 계속 19.8로 켜져요." });
  assert.match(p.panel.words(), /설치하지 못했어요/);
  assert.doesNotMatch(p.panel.words(), /이미 진행 중/);
});

test("a result from before a change is not left to be sent", async () => {
  const p = await page({ ...on20, phase: "testing" });
  await p.button("시험 결과 보기").onclick();
  await p.again({ ...on20, phase: "testing" });
  assert.ok(p.button("결과 복사"));
  await p.again(on20);
  assert.equal(p.button("결과 복사"), undefined);
  let answer;
  p.log.report = new Promise((resolve) => { answer = resolve; });
  const reading = p.button("시험 결과 보기").onclick();
  p.log.reply = { ...on20, phase: "returning", offer: null };
  await p.button("19.8로 되돌리기").onclick();
  await p.settle();
  answer({ text: "20.8 시험: confirmed" });
  await reading;
  assert.doesNotMatch(p.panel.words(), /confirmed/);
});

test("a job nobody saw here still replaces the old result and the refusal", async () => {
  const old = { ...ready, records: ["2026-12-27 15:01:02 처음"] };
  const p = await page(old);
  await p.button("시험 결과 보기").onclick();
  assert.ok(p.button("결과 복사"));
  await p.again({ ...old, records: [...old.records, "2026-12-27 15:09:00 /data에 2GB가 넘는 여유가 있어야 해요."] });
  assert.equal(p.button("결과 복사"), undefined);
  const late = await page(ready);
  late.log.refuse = fail(409, "running");
  late.log.reply = { ...ready, failure: "/data에 2GB가 넘는 여유가 있어야 해요." };
  await late.button("20.8 설치하고 재부팅").onclick();
  await late.settle();
  assert.match(late.panel.words(), /2GB가 넘는/);
  assert.doesNotMatch(late.panel.words(), /이미 진행 중/);
});

test("19.8 is not promised after it did not start", async () => {
  const p = await page({ ...on20, reason: "19.8을 골랐는데 켜지지 않았어요" });
  assert.match(p.panel.words(), /약 1GB를 새로 받아야/);
  assert.doesNotMatch(p.panel.words(), /언제든 되돌릴 수/);
});

test("a state with nothing to do has no button for it", async () => {
  for (const phase of ["returning", "leaving", "other", "unknown"]) {
    const p = await page({ ...on20, phase, offer: null });
    assert.deepEqual(p.buttons().map((item) => item.textContent), ["시험 결과 보기"], phase);
  }
  const testing = await page({ ...on20, phase: "testing", starts: 2 });
  assert.equal(testing.sub(), "20.8이 정상인지 확인하는 중 (2번째 켜짐)");
});

test("the records and the result can be read and copied", async () => {
  const p = await page({ ...on20, reason: "다른 슬롯이 19.8이 아니에요", records: ["2026-12-27 15:01:02 20.8로 켜졌어요", "짧은 줄"] });
  assert.match(p.panel.words(), /12-27 15:01\n20.8로 켜졌어요\n짧은 줄/);
  assert.match(p.panel.words(), /다른 슬롯이/);
  await p.button("시험 결과 보기").onclick();
  assert.match(p.panel.words(), /기기: comma tici\nAGNOS: 20.8/);
  await p.button("결과 복사").onclick();
  assert.match(p.panel.words(), /복사하지 못했어요/);
  await p.button("결과 복사").onclick();
  assert.match(p.panel.words(), /복사했어요/);
  assert.deepEqual(p.log.copies, ["기기: comma tici\nAGNOS: 20.8", "기기: comma tici\nAGNOS: 20.8"]);
  p.log.report = fail(500, "report");
  await p.button("결과 새로 읽기").onclick();
  assert.match(p.panel.words(), /결과를 읽지 못했어요/);
});

test("the panel is not rebuilt while nothing changed", async () => {
  const p = await page(ready);
  const button = p.button("20.8 설치하고 재부팅");
  await p.again({ ...ready, csrf: "other" });
  assert.equal(p.button("20.8 설치하고 재부팅"), button);
});
