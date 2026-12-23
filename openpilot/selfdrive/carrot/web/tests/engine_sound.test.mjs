// The engine sound on the phone (js/realtime/engine_sound.js): what it books on the audio clock is mixed here as a browser would.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const script = readFileSync(new URL("../js/realtime/engine_sound.js", import.meta.url), "utf8");
const RATE = 48000, SIZE = 480;

// One page: its clock is `at`, in seconds. `store` is the localStorage that the pages of a browser share.
function open(store = new Map(), pages = []) {
  const page = { at: 1, booked: [], touch: {}, events: {}, sockets: [], later: [] };
  class AudioContext {
    constructor(options) { Object.assign(this, { options, state: "suspended", baseLatency: 0.01, outputLatency: 0.17, destination: {} }); page.audio = this; }
    get currentTime() { return page.at; }
    async resume() { this.state = "running"; }
    createGain() { return (page.volume = { gain: { value: 1 }, connect() {} }); }
    createBuffer(_, length) { const samples = new Float32Array(length); return { getChannelData: () => samples }; }
    createBufferSource() {
      const node = { connect() {}, start: (time) => { node.from = Math.round(time * RATE); page.booked.push(node); }, stop: (time) => { node.until = Math.round(time * RATE); } };
      return node;
    }
  }
  class WebSocket {
    constructor(url) { Object.assign(this, { url, readyState: 1, sent: [] }); page.sockets.push(this); }
    send(text) { this.sent.push(text); }
    close() { this.readyState = 3; this.onclose(); }
  }
  const window = { AudioContext, CarrotWebSound: { status: () => ({ webVolume: 0.8 }) }, addEventListener: (name, listener) => { page.events[name] = listener; }, setTimeout: (next) => page.later.push(next) };
  const write = (key, newValue) => { if (newValue === null) store.delete(key); else store.set(key, newValue); for (const other of pages) if (other !== page) other.events.storage({ key, newValue }); };
  pages.push(page);
  vm.runInNewContext(script, {
    window, WebSocket, Date, Math, location: { protocol: "http:", host: "comma:7000" },
    document: { addEventListener: (name, listener) => { page.touch[name] = listener; } },
    localStorage: { getItem: (key) => store.get(key) ?? null, setItem: (key, value) => write(key, value), removeItem: (key) => write(key, null) },
  });
  return Object.assign(page, { sound: window.CarrotEngineSound, socket: () => page.sockets.at(-1) });
}

// A phone that plays: 180 Hz, one piece every 10 ms.
async function playing() {
  const page = open(); let sent = 0;
  page.sound.play(true); await null;
  const tone = (n) => 0.5 * Math.sin((2 * Math.PI * 180 * n) / RATE);
  const piece = () => { const pcm = Int16Array.from({ length: SIZE }, (_, i) => Math.round(32767 * tone(sent + i))); sent += SIZE; page.socket().onmessage({ data: pcm.buffer }); };
  const spare = () => (page.booked.at(-1).from + SIZE) / RATE - page.at;  // seconds in the queue
  const stream = (seconds, late = () => 0) => { const from = page.at; for (let n = 1; n <= seconds * 100; n += 1) { page.at = Math.max(page.at, from + n * 0.01 + late(n)); piece(); } };
  return Object.assign(page, { piece, stream, spare, tone });
}

// What comes out, from the first piece on.
function mix(booked) {
  const from = booked[0].from, out = new Float64Array(booked.at(-1).from + 2 * SIZE - from);
  for (const node of booked) {
    const samples = node.buffer.getChannelData(0);
    for (let i = 0; i < samples.length && node.from + i < (node.until ?? Infinity); i += 1) out[node.from - from + i] += samples[i];
  }
  return out;
}
const steepest = (out) => out.reduce((most, value, i) => (i ? Math.max(most, Math.abs(value - out[i - 1])) : 0), 0);
const CLICK = 0.02;  // the tone itself moves by 0.0118 from one sample to the next

test("a steady stream is played sample by sample, and a needless wait is given up in small steps", async () => {
  const page = await playing();
  assert.equal(page.socket().url, "ws://comma:7000/ws/engine_sound");
  assert.equal(page.audio.options.sampleRate, RATE);
  page.stream(1.9, (n) => (n % 3) * 0.002);
  const out = mix(page.booked);
  for (let i = SIZE; i < out.length - SIZE; i += 1) assert.ok(Math.abs(out[i] - page.tone(i)) < 1e-4, `sample ${i}`);
  assert.ok(Math.abs(page.spare() - 0.07) < 0.006, `${page.spare()}`); // 60 ms and the piece itself
  page.stream(20, (n) => (n % 3) * 0.002);
  assert.ok(page.spare() > 0.035 && page.spare() < 0.056, `${page.spare()}`);
  assert.ok(steepest(mix(page.booked)) < CLICK);
  assert.deepEqual([page.sound.status().gaps, page.volume.gain.value], [0, 0.8]);
  // 180 ms of the browser and the car, and what waits here.
  assert.ok(page.sound.status().delay > 210 && page.sound.status().delay < 235, `${page.sound.status().delay}`);
  assert.equal(page.socket().sent.at(-1), String(page.sound.status().delay));
});

test("a gap does not click and leaves more in the queue, up to a limit", async () => {
  const page = await playing();
  page.stream(1);
  for (let stall = 1; stall <= 8; stall += 1) {
    page.at += 0.4; page.stream(0.5);
    assert.equal(page.sound.status().gaps, stall);
  }
  assert.ok(Math.abs(page.sound.status().lead - 0.25) < 1e-9);
  assert.ok(steepest(mix(page.booked)) < CLICK);
});

test("what a stall held back is skipped instead of being heard late", async () => {
  const page = await playing();
  page.stream(1); page.at += 3;
  for (let n = 0; n < 300; n += 1) page.piece();
  assert.ok(page.spare() < 0.31, `${page.spare()}`);
  page.stream(1);
  assert.ok(page.spare() < 0.31 && page.sound.status().gaps === 1);
  assert.ok(steepest(mix(page.booked)) < CLICK);
});

test("a clock that runs slowly away is followed without a gap", async () => {
  const page = await playing(); let wait = 0;
  page.stream(60, () => (wait += 0.00001)); // the phone plays 0.1 % faster than the comma sends
  assert.equal(page.sound.status().gaps, 0);
  assert.ok(page.spare() > 0.01 && steepest(mix(page.booked)) < CLICK);
});

test("the end of a sound is no gap, and a lost connection comes back", async () => {
  const page = await playing();
  page.stream(0.5);
  page.socket().onmessage({ data: new ArrayBuffer(0) });
  page.at += 5; page.stream(0.5);
  assert.equal(page.sound.status().gaps, 0);
  page.socket().close(); page.at += 2;
  page.later.at(-1)();
  assert.equal(page.sockets.length, 2);
  page.stream(0.5);
  assert.equal(page.sound.status().gaps, 0);
  assert.ok(steepest(mix(page.booked)) < CLICK);
});

test("only the page that was told to plays, also after its reload", async () => {
  const store = new Map(), pages = [], first = open(store, pages);
  first.touch.click(); await null;
  assert.deepEqual([first.sockets.length, first.audio], [0, undefined]); // nobody asked
  first.sound.play(true); await null;
  assert.ok(first.sound.status().on && first.sound.status().running);
  const second = open(store, pages); // the reload, or another tab
  assert.deepEqual([first.sound.status().on, first.socket().readyState, second.sound.status().on, second.sockets.length], [false, 3, true, 1]);
  first.later.at(-1)();
  assert.equal(first.sockets.length, 1);
  second.socket().onmessage({ data: new Int16Array(SIZE).buffer }); // not touched yet: nothing to play on
  assert.equal(second.booked.length, 0);
  second.touch.touchend(); await null;
  second.socket().onmessage({ data: new Int16Array(SIZE).buffer });
  assert.equal(second.booked.length, 1);
  second.sound.play(false);
  assert.deepEqual([store.size, open(store, pages).sockets.length], [0, 0]);
});

test("the player is loaded on every page, before the window that uses it", () => {
  const index = readFileSync(new URL("../index.html", import.meta.url), "utf8");
  assert.ok(index.indexOf("/js/realtime/engine_sound.js") > index.indexOf("/js/realtime/web_sound.js"));
  assert.ok(index.indexOf("/js/realtime/engine_sound.js") < index.indexOf("/js/pages/virtual_shift.js"));
});
