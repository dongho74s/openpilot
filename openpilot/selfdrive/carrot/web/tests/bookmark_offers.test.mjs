import assert from "node:assert/strict";
import test from "node:test";

import { bookmarkOffersHtml, createBookmarkOffers } from "../src/features/logs/bookmarks.js";

const text = {
  escapeHtml: (value) => String(value).replaceAll("&", "&amp;").replaceAll("<", "&lt;").replaceAll('"', "&quot;"),
  getUIText: (key, fallback, values = {}) => fallback.replace(/\{(\w+)\}/g, (_, name) => values[name]),
  when: (epoch) => `at ${epoch}`,
  size: (bytes) => `${bytes} B`,
};
const item = (id, extra = {}) => ({ id, epoch: 5, segments: ["r--4", "r--5"], minutes: 2, bytes: 90, why: "offline", ...extra });
const settle = () => new Promise((resolve) => setTimeout(resolve, 0));

function page(answers, handlers = {}) {
  const calls = [];
  const host = { hidden: true, innerHTML: "", drawn: 0, classList: { toggle() {} }, addEventListener: (_, listener) => { host.click = listener; } };
  let html = "";
  Object.defineProperty(host, "innerHTML", { get: () => html, set: (value) => { html = value; host.drawn += 1; } });
  const offers = createBookmarkOffers({
    load: async () => { const answer = answers.length > 1 ? answers.shift() : answers[0]; if (answer instanceof Error) throw answer; return answer; },
    send: async (value) => { calls.push(["send", value.id]); await handlers.send?.(); },
    dismiss: async (value) => { calls.push(["dismiss", value.id]); },
    onError: (error) => calls.push(["error", error.message]),
    text,
  });
  offers.mount(host);
  const press = (action, id) => host.click({ target: { closest: () => ({ dataset: { bookmarkAction: action }, closest: () => ({ dataset: { bookmark: id } }) }) } });
  return { host, offers, calls, press };
}

test("it says when, why it was not sent and how much it is, with the button right there", () => {
  const html = bookmarkOffersHtml([item("a")], text);
  assert.match(html, /Bookmark saved · at 5/);
  assert.match(html, /no internet/);
  assert.match(html, /2 min around it, 90 B/);
  assert.match(html, /data-bookmark="a"[\s\S]*data-bookmark-action="send"[\s\S]*data-bookmark-action="dismiss"/);
  assert.doesNotMatch(bookmarkOffersHtml([item("a", { why: "off" })], text), /internet|Wi-Fi/);
  assert.doesNotMatch(bookmarkOffersHtml([item('"><img src=x>')], text), /<img/);
});

test("mobile data is said with the size", () => {
  assert.match(bookmarkOffersHtml([item("a", { mobile: true })], text), /90 B · over mobile data/);
  assert.doesNotMatch(bookmarkOffersHtml([item("a", { mobile: false })], text), /mobile/);
});

test("one refused but not saved can only be refused again", () => {
  const html = bookmarkOffersHtml([item("a", { why: "unsaved", mobile: true })], text);
  assert.match(html, /could not be saved yet/);
  assert.match(html, /data-bookmark-action="dismiss"/);
  assert.doesNotMatch(html, /data-bookmark-action="send"|Send the log|mobile/);
});

test("more than one is folded behind a line until it is pressed", async () => {
  const { host, offers, press } = page([{ bookmarks: [item("a"), item("b"), item("c")] }]);
  await offers.refresh();
  assert.equal(host.hidden, false);
  assert.match(host.innerHTML, /2 more bookmarks/);
  assert.doesNotMatch(host.innerHTML, /data-bookmark="b"/);
  press("more");
  assert.match(host.innerHTML, /data-bookmark="c"/);
});

test("nothing to ask leaves no gap, and the same answer does not draw again", async () => {
  const { host, offers } = page([{ bookmarks: [] }, { bookmarks: [item("a")] }, { bookmarks: [item("a")] }, new Error("offline")]);
  await offers.refresh();
  assert.equal(host.hidden, true);
  await offers.refresh();
  const { drawn } = host;
  await offers.refresh();
  await offers.refresh();
  assert.deepEqual([host.hidden, host.drawn], [false, drawn]);
});

test("a press sends that one, once, and asks the comma again", async () => {
  let done;
  const { host, offers, calls, press } = page([{ bookmarks: [item("a")] }, { bookmarks: [] }], { send: () => new Promise((resolve) => { done = resolve; }) });
  await offers.refresh();
  press("send", "a");
  assert.match(host.innerHTML, / disabled/);
  press("send", "a");
  press("dismiss", "a");
  done();
  await settle();
  assert.deepEqual(calls, [["send", "a"]]);
  assert.equal(host.hidden, true);
});

test("a failure is told and the button comes back", async () => {
  const { host, offers, calls, press } = page([{ bookmarks: [item("a")] }], { send: async () => { throw new Error("no way"); } });
  await offers.refresh();
  press("send", "a");
  await settle();
  assert.deepEqual(calls, [["send", "a"], ["error", "no way"]]);
  assert.doesNotMatch(host.innerHTML, / disabled/);
  press("dismiss", "a");
  await settle();
  assert.deepEqual(calls.at(-1), ["dismiss", "a"]);
});
