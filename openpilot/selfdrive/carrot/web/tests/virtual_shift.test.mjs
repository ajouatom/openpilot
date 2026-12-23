// Tools > virtual gear shift (js/pages/virtual_shift.js) and the car mode of the Bluetooth page.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";
import { AUDIO_SINK, carDevices } from "../src/features/tools/bluetooth_car.js";

const read = (path) => readFileSync(new URL(`../${path}`, import.meta.url), "utf8");
const page = read("js/pages/virtual_shift.js");

// Just enough of a document for the two dialogs: a tree, data attributes and the selectors they use.
class Node {
  constructor(tag) { Object.assign(this, { tag, children: [], dataset: {}, attributes: {}, own: "", hidden: false, disabled: false, checked: false, listeners: {} }); }
  set textContent(value) { this.own = String(value); this.children = []; }
  get textContent() { return this.own + this.children.map((child) => child.textContent ?? child).join(""); }
  get childElementCount() { return this.children.length; }
  append(...nodes) { this.children.push(...nodes); }
  replaceChildren(...nodes) { this.own = ""; this.children = nodes; }
  remove() {}
  setAttribute(name, value) { this.attributes[name] = value; }
  addEventListener(name, listener) { this.listeners[name] = listener; }
  all() { return this.children.flatMap((child) => (child instanceof Node ? [child, ...child.all()] : [])); }
  querySelectorAll(selector) {
    const [, tag, name, value] = selector.match(/^(\w*)\[([\w-]+)(?:=["']?([^"'\]]*)["']?)?\]$/);
    const key = name.replace(/^data-/, "").replace(/-(\w)/g, (_, letter) => letter.toUpperCase());
    return this.all().filter((node) => {
      const own = name.startsWith("data-") ? node.dataset[key] : node[name];
      return (!tag || node.tag === tag) && own !== undefined && (value === undefined || String(own) === value);
    });
  }
  querySelector(selector) { return this.querySelectorAll(selector)[0]; }
  showModal() { this.open = true; }
  close() { this.open = false; this.listeners.close?.(); }
  scrollIntoView() { this.seen = true; }
  focus() { this.focused = true; }
}

const visible = (node) => (node instanceof Node ? (node.hidden ? "" : node.own + node.children.map(visible).join(" ")) : node);
const settle = () => new Promise((resolve) => setTimeout(resolve, 5));

function browser(lang, answer) {
  const entry = new Node("button"), body = new Node("body"), asked = [];
  const context = {
    LANG: lang, console, structuredClone, clearTimeout() {}, setTimeout() {}, CSS: {},
    document: { readyState: "complete", body, createElement: (tag) => new Node(tag), createTextNode: (text) => text, getElementById: () => entry },
    fetch: async (path, options) => {
      if (options?.method === "POST") asked.push([path, JSON.parse(options.body)]);
      const [status, value] = answer(path, options);
      return { ok: status < 400, status, json: async () => structuredClone(value), text: async () => String(value) };
    },
  };
  context.window = { addEventListener() {} };
  context.globalThis = context;
  const player = { on: false, running: false, delay: null };  // js/realtime/engine_sound.js has a test of its own
  context.CarrotEngineSound = { play: (on) => Object.assign(player, { on, running: on }), status: () => player };
  return { context: vm.createContext(context), entry, body, asked, player, dialog: () => body.children.at(-1) };
}

const SOUNDS = [{ id: 1, ko: "4기통 터보", en: "Turbo four", zh: "四缸涡轮" }, { id: 2, ko: "V6", en: "V6", zh: "V6" }];
const NO_CAR = { address: "", name: "", state: "none", error: "" };

async function shiftPage(lang, state) {
  const web = browser(lang, (path, options) => (options?.method === "POST" ? web.reply || [200, { ok: true }] : [200, state]));
  vm.runInContext(page, web.context);
  web.entry.onclick(); await settle();
  const all = (selector) => web.dialog().querySelectorAll(selector);
  return Object.assign(web, { all, part: (id) => all(`[data-shift="${id}"]`)[0], listen: (id) => all(`[data-listen="${id}"]`)[0], output: (value) => all('input[name="shift-output"]')[value] });
}
const AVANTE = { ratios: [3.714, 2.261, 2.174, 1.621, 0.927, 0.767, 0.878, 0.698], finals: [3.8, 2.714], standard: true };
const parked = (more) => ({ enabled: false, feel: 1, range: 1, gears: AVANTE, tone: { pops: 50, low: 50, rough: 50 }, sound: 1, output: 0, preview: 0, stationary: true, sounds: SOUNDS, car: NO_CAR, ...more });

test("the button follows the OBD tool and the page files are loaded", () => {
  const index = read("index.html");
  assert.match(index, /id="btnToolsObdDiag"[^\n]*\n\s*<button id="btnToolsVirtualShift"/);
  assert.ok(index.includes('href="/css/pages/virtual_shift.css"'));
  assert.ok(index.indexOf("/js/pages/virtual_shift.js") > index.indexOf("/js/generated/tools.js")); // it opens CarrotBluetooth
});

test("Korean, English and Chinese have the same texts", () => {
  const words = vm.runInNewContext(`(${page.match(/const WORDS = (\{[\s\S]*?\n {2}\});/)[1]})`);
  assert.deepEqual(Object.keys(words), ["ko", "en", "zh"]);
  for (const lang of ["en", "zh"]) {
    assert.deepEqual(Object.keys(words[lang]), Object.keys(words.ko));
    assert.deepEqual(Object.keys(words[lang].errors), Object.keys(words.ko.errors));
  }
  // Every code car_audio can write (but a failing socket, which stays raw).
  const codes = [...read("../../../../rust/crates/car-audio/src/lib.rs").matchAll(/#\[error\("(\w+)/g)].map((match) => match[1]);
  assert.deepEqual(codes.filter((code) => code !== "socket").sort(), Object.keys(words.ko.errors).sort());
  const source = read("src/features/tools/bluetooth.js");
  for (const key of ["carTitle", "carHowTitle", "carSteps", "carSearch", "carPreparing", "carCaution", "carUse", "carTag", "carNone", "carHint", "carForgetConfirm"]) {
    assert.equal(source.match(new RegExp(`\\b${key}: "`, "g"))?.length, 3, key);
  }
});

test("listening is not choosing, and a playing sound can be stopped while driving", async () => {
  const state = parked();
  const web = await shiftPage("ko", state);
  assert.equal(web.entry.textContent, "가상 변속 모드(시험중)");
  assert.equal(web.listen(2).textContent, "▶ 듣기");
  web.listen(2).onclick(); await settle();
  assert.deepEqual(web.asked, [["/api/virtual-shift/preview", { sound: 2 }]]);
  const chosen = web.all('input[name="shift-sound"]').filter((input) => input.checked).map((input) => input.value);
  assert.deepEqual(chosen, ["1"]);

  const moving = await shiftPage("en", parked({ preview: 2, stationary: false }));
  assert.equal(moving.listen(2).textContent, "■ Stop");
  assert.deepEqual([moving.listen(1).disabled, moving.listen(2).disabled, moving.part("parked").hidden], [true, false, false]);
  moving.listen(2).onclick(); await settle();
  assert.deepEqual(moving.asked, [["/api/virtual-shift/stop", {}]]);
});

test("the car speaker without a car leads to the connection instead of being chosen", async () => {
  const web = await shiftPage("ko", parked());
  web.output(1).checked = true; web.output(1).onchange(); await settle();
  assert.deepEqual(web.asked, []);
  assert.deepEqual([web.output(0).checked, web.output(1).checked], [true, false]);
  assert.equal(web.part("error").textContent, "먼저 차를 연결하세요.");
  assert.ok(web.part("connect").focused && web.part("connect").seen && web.part("unuse").hidden);

  const car = { address: "AA:BB:CC:DD:EE:FF", name: "IONIQ 5", state: "connected", error: "" };
  const picked = await shiftPage("ko", parked({ car }));
  assert.equal(picked.part("car").textContent, "IONIQ 5 · 연결됨");
  picked.output(1).onchange(); await settle();
  assert.deepEqual(picked.asked, [["/api/virtual-shift/output", { output: 1 }]]);
  const failed = await shiftPage("ko", parked({ car: { ...car, state: "waiting", error: "silent br-connection-page-timeout" } }));
  assert.equal(failed.part("car").textContent, "IONIQ 5 · 연결 안 됨 · 차가 응답하지 않음 (br-connection-page-timeout)");
  const ended = await shiftPage("en", parked({ car: { ...car, name: "", state: "off", error: "lost" } }));
  assert.equal(ended.part("car").textContent, "AA:BB:CC:DD:EE:FF · Not connected · The car ended the connection");
});

test("the phone on which it is picked plays, shows its delay, and stops with another choice", async () => {
  const state = parked(), web = await shiftPage("ko", state);
  assert.deepEqual([web.part("phone").hidden, web.part("here").hidden], [true, true]);
  state.output = 2;  // what the device answers from now on
  web.output(2).onchange();
  assert.ok(web.player.on);  // still within the touch
  await settle();
  assert.deepEqual(web.asked, [["/api/virtual-shift/output", { output: 2 }]]);
  assert.deepEqual([web.output(2).checked, web.part("phone").hidden, web.part("here").hidden], [true, false, true]);
  assert.match(web.part("phone").textContent, /^이 휴대폰에서 남\./);
  web.player.delay = 230;
  web.listen(1).onclick(); await settle();
  assert.match(web.part("phone").textContent, /^지금 지연 약 230 ms\(휴대폰 계산\)\. 이 휴대폰에서 남\./);
  state.output = 0;
  web.output(0).onchange(); await settle();
  assert.deepEqual([web.player.on, web.part("phone").hidden], [false, true]);
});

test("another page stays silent until it is asked to play", async () => {
  const web = await shiftPage("en", parked({ output: 2 }));
  assert.deepEqual([web.part("phone").textContent, web.part("here").hidden, web.player.on], ["Not playing on this phone.", false, false]);
  web.part("here").onclick();
  assert.deepEqual([web.player.on, web.part("here").hidden], [true, true]);
  web.player.running = false;  // as after a reload
  web.part("tone-low").onchange(); await settle();
  assert.equal(web.part("phone").textContent, "Touch the screen once to start the sound.");
  for (const [preview, plays] of [[0, true], [2, false]]) {  // a listen button is heard where it is pressed; a stop button is not
    const other = await shiftPage("en", parked({ output: 2, preview }));
    other.listen(2).onclick(); await settle();
    assert.equal(other.player.on, plays);
  }
});

test("the shift mode is picked by its number, also while driving", async () => {
  const web = await shiftPage("ko", parked({ feel: 2, stationary: false })), feels = web.all('input[name="shift-feel"]');
  assert.deepEqual(feels.map((input) => [input.value, input.checked]), [["1", false], ["2", true], ["3", false]]);
  assert.ok(visible(web.dialog()).includes("변속 모드 3 · 핸들 진동"));
  feels[2].onchange(); await settle();
  assert.deepEqual(web.asked, [["/api/virtual-shift/feel", { feel: 3 }]]);
});

test("the rev range and the gearbox of D can be changed, and typing is not lost", async () => {
  const web = await shiftPage("ko", parked());
  const ranges = web.all('input[name="shift-range"]');
  assert.deepEqual(ranges.map((input) => input.checked), [false, true, false]);
  ranges[2].onchange(); await settle();
  assert.deepEqual(web.asked.pop(), ["/api/virtual-shift/range", { range: 2 }]);

  assert.deepEqual([web.part("gear0").value, web.part("gear7").value, web.part("gear9").value], ["3.714", "0.698", "2.714"]);
  web.part("gear7").value = ""; web.part("gear7").oninput();
  ranges[0].onchange(); await settle();  // the page refreshes meanwhile
  assert.equal(web.part("gear7").value, "");
  web.reply = [400, "invalid gears"];
  web.part("save").onclick(); await settle();
  assert.deepEqual(web.asked.pop(), ["/api/virtual-shift/gears", { gears: "3.714,2.261,2.174,1.621,0.927,0.767,0.878,0,3.8,2.714" }]);
  assert.match(web.part("error").textContent, /^저장 안 됨/);
  assert.equal(web.part("gear7").value, "");
  web.reply = null;
  web.part("standard").onclick(); await settle();
  assert.deepEqual(web.asked.pop(), ["/api/virtual-shift/gears", { gears: "" }]);
  assert.deepEqual([web.part("error").textContent, web.part("gear7").value], ["", "0.698"]);
});

test("each tone slider keeps the other two", async () => {
  const state = parked({ tone: { pops: 20, low: 60, rough: 50 } }), web = await shiftPage("ko", state);
  assert.deepEqual([web.part("tone-pops").value, web.part("tone-low-value").textContent], ["20", "60"]);
  web.part("tone-low").value = "80"; web.part("tone-low").oninput();
  assert.equal(web.part("tone-low-value").textContent, "80");
  web.part("tone-low").onchange(); await settle();
  assert.deepEqual(web.asked, [["/api/virtual-shift/tone", { pops: 20, low: 80, rough: 50 }]]);
});

test("a refused change says why and shows the stored value again", async () => {
  const web = await shiftPage("ko", parked());
  web.reply = [409, "setup requires fresh stationary and disengaged state"];
  web.listen(1).onclick(); await settle();
  assert.equal(web.part("error").textContent, "정차하고 크루즈를 해제한 뒤 다시 누르세요.");
  web.reply = [500, "disk full"];
  web.part("enable").checked = true; web.part("enable").onchange(); await settle();
  assert.deepEqual([web.part("error").textContent, web.part("enable").checked], ["disk full", false]);
});

const device = (address, name, more) => ({ address, name, paired: false, connected: false, uuids: [], battery: null, ...more });

test("speakers come first and nothing but the B1 board is left out", () => {
  const names = carDevices([
    device("00:00:00:00:00:01", "00-00-00-00-00-01"), device("00:00:00:00:00:02", "Phone"),
    device("00:00:00:00:00:03", "Carrot-B1", { paired: true }), device("00:00:00:00:00:04", "Remote", { paired: true }),
    device("00:00:00:00:00:05", "IONIQ 5", { uuids: [AUDIO_SINK] }), device("00:00:00:00:00:06", "", {}),
  ]).map(({ name }) => name);
  assert.deepEqual(names, ["IONIQ 5", "Remote", "Phone", "00-00-00-00-00-01", ""]);
});

async function carPage() {
  const state = {
    runtime: { stationary: true, alive: true }, config: { devices: {} }, radioEnabled: true, obd: { address: "" }, b1: { address: "B1", state: "ready" },
    adapters: [], devices: [device("AA:BB:CC:DD:EE:01", "IONIQ 5", { uuids: [AUDIO_SINK] }), device("22:22:22:22:22:22", "Remote", { paired: true })], pair: { state: "idle" }, prompt: null, available: true,
  };
  const web = browser("ko", (path, options) => (options?.method === "POST" ? [200, { ok: true }] : [200, state]));
  let poll = null;
  const timer = globalThis.setTimeout;
  Object.assign(globalThis, { LANG: "ko", document: web.context.document, fetch: web.context.fetch });
  globalThis.setTimeout = (next, ms, ...more) => (ms === 250 ? void (poll = next) : timer(next, ms, ...more));  // the page's refresh
  await import("../src/features/tools/bluetooth.js");
  return Object.assign(web, { state, refresh: async () => { await poll(); await settle(); }, press: (label) => web.dialog().all().find((node) => node.tag === "button" && node.textContent === label).onclick() });
}

test("the car mode pairs first, picks the paired car and gives the dongle the radio back", async () => {
  const web = await carPage();
  globalThis.CarrotBluetooth.openCar(); await settle();
  const text = () => visible(web.dialog());
  assert.ok(text().includes("차를 찾는 동안 OBD 동글이 쉽니다.") && text().includes("차 스피커: 선택 안 됨"));
  for (const other of ["ELM327", "리모컨으로", "B1", "매핑"]) assert.ok(!text().includes(other), other);
  await web.press("차 스피커로 사용"); await settle();
  const pair = { address: "AA:BB:CC:DD:EE:01" };
  assert.deepEqual(web.asked, [["/api/virtual-shift/search", {}], ["/api/bluetooth/pair", pair]]);
  // BlueZ marks the device paired before the pairing is answered: not yet.
  web.state.devices[0].paired = true; web.state.pair = { state: "pairing", ...pair };
  await web.refresh();
  assert.equal(web.asked.length, 2);
  web.state.pair = { state: "paired", ...pair, error: "profile-unavailable" };
  await web.refresh();
  assert.deepEqual(web.asked[2], ["/api/bluetooth/car-select", pair]);
  assert.ok(!text().includes("profile-unavailable")); // car_audio connects it
  web.state.car = pair;
  await web.refresh();
  assert.ok(text().includes("차 스피커: IONIQ 5 · AA:BB:CC:DD:EE:01"));
  assert.equal(web.asked.length, 3);
  web.dialog().close(); await settle();
  assert.deepEqual(web.asked[3], ["/api/virtual-shift/search-end", {}]);
});
