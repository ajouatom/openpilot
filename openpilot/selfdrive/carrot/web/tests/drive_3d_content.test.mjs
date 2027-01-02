import assert from "node:assert/strict";
import { readFileSync, readdirSync } from "node:fs";
import test from "node:test";
import { Feed } from "../src/features/drive/contents/drive3d/feed.js";
import { createDrive3dContent, withDriveView } from "../src/features/drive/contents/drive3d/content.js";
import { DriveContent } from "../src/features/drive/core/content.js";

const layout = Object.freeze({ mode: "area_1", area1Content: "vision", area2Content: "navigation" }), web = new URL("../", import.meta.url);
const store = (value) => ({ value, getItem() { return this.value ?? null; }, setItem(_, v) { this.value = v; }, removeItem() { this.value = undefined; } });

test("the camera's view stays what it is until this browser asks for the 3D one", () => {
  assert.equal(withDriveView(layout, { localStorage: store() }), layout);
  assert.equal(withDriveView(layout, {}), layout);
  assert.deepEqual(withDriveView(layout, { localStorage: store("3d") }), { ...layout, area1Content: "drive_3d" });
  assert.deepEqual(withDriveView({ ...layout, area1Content: "navigation", area2Content: "vision" }, { localStorage: store("3d") }), { ...layout, area1Content: "navigation", area2Content: "drive_3d" });
});

test("nothing of it is loaded with the page, and no car has a maker's name", () => {
  const index = readFileSync(new URL("index.html", web), "utf8");
  assert.match(index, /id="btnDrive3d"/);
  assert.doesNotMatch(index, /drive3d\.js/);
  assert.deepEqual(readdirSync(new URL("assets/drive3d", web)).sort(), ["clay_car_mesh.bin", "ego_ioniq5_glow.png", "ego_ioniq5_mesh.bin", "ego_ioniq5_skin.jpg"]);
});

class Element {
  constructor() { this.children = []; this.listeners = {}; }
  append(...more) { this.children.push(...more); }
  setAttribute() {}
  addEventListener(name, on) { this.listeners[name] = on; }
  remove() {}
}

test("it draws only while it is shown, and the button gives the camera back", async () => {
  const views = [], localStorage = store("3d");
  let synced = 0;
  const target = { DriveContent, localStorage, document: { createElement: () => new Element() }, DriveWorkspaceRuntime: { sync() { synced += 1; } },
    CarrotDrive3d: { createView: () => { const view = { gone: false, resize() {}, status: () => ({}), destroy() { this.gone = true; } }; views.push(view); return view; } } };
  const content = createDrive3dContent(target), host = new Element();
  content.mount(host);
  for (let i = 0; i < 3; i++) { content.activate(); content.activate(); await new Promise(setImmediate); content.deactivate(); }
  assert.equal(views.length, 3);
  assert.ok(views.every((view) => view.gone));
  content.activate(); content.deactivate();      // gone before it had loaded
  await new Promise(setImmediate);
  assert.equal(views.length, 3);
  const [, controls] = host.children[0].children;
  controls.children[0].listeners.click();
  assert.equal(localStorage.getItem(), null);
  assert.equal(synced, 1);
});

test("one socket while it runs, a new one after it broke, none after it stopped", (t) => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const sockets = [];
  class Socket { constructor(url) { this.url = url; this.closed = false; sockets.push(this); } close() { this.closed = true; } }
  const feed = new Feed({ target: { location: { protocol: "http:", host: "comma" }, WebSocket: Socket }, hear() {}, changed() {} });
  feed.start(); feed.start();
  assert.equal(sockets.length, 1);
  assert.match(sockets[0].url, /^ws:\/\/comma\/ws\/raw_multiplex\?services=carState,.*modelV2,.*&least_ms=100$/);
  sockets[0].onopen(); assert.equal(feed.open, true);
  sockets[0].onclose(); assert.equal(feed.open, false);
  t.mock.timers.tick(1000);
  assert.equal(sockets.length, 2);
  feed.stop(); t.mock.timers.tick(5000);
  assert.equal(sockets[1].closed, true);
  assert.equal(sockets.length, 2);
});

test("a comma that went without a word is asked anew, one that still talks is not", (t) => {
  t.mock.timers.enable({ apis: ["setTimeout"] });
  const sockets = [];
  class Socket { constructor() { this.closed = false; sockets.push(this); } close() { this.closed = true; } }
  const feed = new Feed({ target: { location: { protocol: "http:", host: "comma" }, WebSocket: Socket }, hear() {}, changed() {} });
  feed.start(); sockets[0].onopen();
  for (let i = 0; i < 10; i++) { t.mock.timers.tick(4000); sockets[0].onmessage({ data: "hello" }); }
  assert.equal(sockets.length, 1);
  t.mock.timers.tick(5000);
  assert.deepEqual([feed.open, sockets[0].closed], [false, true]);
  t.mock.timers.tick(1000); assert.equal(sockets.length, 2);
  t.mock.timers.tick(5000); t.mock.timers.tick(1000); assert.equal(sockets.length, 3);      // nor does it wait for one that never answers
  feed.stop(); t.mock.timers.tick(20000);
  assert.equal(sockets.length, 3); assert.ok(sockets.every((socket) => socket.closed));
});
