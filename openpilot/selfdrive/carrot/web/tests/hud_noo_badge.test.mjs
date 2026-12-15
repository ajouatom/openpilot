import assert from "node:assert/strict";
import test from "node:test";

import { deriveVehicleHudPayload, withVehicleHudFields } from "../src/features/drive/contents/vision/hud/data_bridge.js";
import { mapPayload } from "../src/features/drive/contents/vision/hud/index.js";
import { createNooStatus } from "../src/features/drive/contents/vision/hud/noo_status.js";
import { createNooBadge } from "../src/features/drive/contents/vision/hud/widgets/noo_badge.js";

/** A page whose timer only runs when the test says so. */
function page(answer) {
  const asked = [];
  let next = null;
  return {
    asked,
    document: { hidden: false },
    CarrotVisionReplay: null,
    fetch(url) {
      asked.push(url);
      return Promise.resolve().then(() => answer(url));
    },
    setTimeout(run) { next = run; return 1; },
    clearTimeout() { next = null; },
    async tick() {
      const run = next;
      next = null;
      await run?.();
    },
    pending: () => next !== null,
  };
}
const settle = () => new Promise((resolve) => setImmediate(resolve));
const ok = (state) => ({ ok: true, json: async () => ({ state }) });

test("the badge follows the device's state and is hidden without one", () => {
  const node = { attrs: {}, dataset: {}, setAttribute(k, v) { this.attrs[k] = v; },
    toggleAttribute(k, on) { if (on) this.attrs[k] = ""; else delete this.attrs[k]; } };
  const badge = createNooBadge({ createElement: () => node });
  assert.equal("hidden" in node.attrs, true);
  for (const state of ["active", "waiting", "no_map"]) {
    badge.set(state);
    assert.equal("hidden" in node.attrs, false);
    assert.equal(node.dataset.state, state);
  }
  badge.set(null);
  assert.equal("hidden" in node.attrs, true);
});

test("it asks while the HUD shows, says whether carrot is guiding, and stops with the HUD", async () => {
  let state = "active";
  let guided = false;
  const target = page(() => ok(state));
  const seen = [];
  const status = createNooStatus(target, { guided: () => guided, onChange: (next) => seen.push(next) });
  assert.deepEqual(target.asked, []);
  status.start();
  await settle();
  guided = true;
  state = "no_map";
  await target.tick();
  assert.deepEqual(target.asked, ["/api/navigation/noo?guided=0", "/api/navigation/noo?guided=1"]);
  status.stop();
  assert.equal(target.pending(), false);
  assert.deepEqual(seen, ["active", "no_map", null]);
});

test("an answer that arrives after the HUD closed is dropped", async () => {
  const target = page(() => ok("active"));
  const status = createNooStatus(target);
  status.start();
  status.stop();
  await settle();
  assert.equal(status.state(), null);
  assert.equal(target.pending(), false);
});

test("a replay never shows the device's present state", async () => {
  const target = page(() => ok("active"));
  const status = createNooStatus(target);
  status.start();
  await settle();
  assert.equal(status.state(), "active");
  target.CarrotVisionReplay = { isActive: () => true };
  await target.tick();
  assert.equal(status.state(), null);
  assert.equal(target.asked.length, 1);
});

test("one lost answer keeps the badge, a server without the address never shows one", async (t) => {
  t.mock.timers.enable({ apis: ["Date"], now: 10_000 });
  let alive = true;
  const target = page(() => (alive ? ok("active") : { ok: false, status: 404 }));
  const status = createNooStatus(target);
  status.start();
  await settle();
  alive = false;
  t.mock.timers.setTime(11_000);
  await target.tick();
  assert.equal(status.state(), "active");
  t.mock.timers.setTime(14_000);
  await target.tick();
  assert.equal(status.state(), null);
});

test("guidance reaches the HUD payload from carrotMan", () => {
  const guided = (nGoPosDist) => mapPayload(
    withVehicleHudFields({}, deriveVehicleHudPayload({ carrotMan: { nGoPosDist } })),
  ).navigationGuided;
  assert.equal(guided(1200), true);
  assert.equal(guided(0), false);
  assert.equal(guided(undefined), false);
});
