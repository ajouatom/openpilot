import assert from "node:assert/strict";
import test from "node:test";
import { dashcamDownloadBounds, dashcamDownloadFields, openDashcamDownload } from "../src/features/logs/dashcam_download.js";

test("download inputs seed fixed KST dates across midnight with seconds", () => {
  const startEpoch = Date.parse("2026-12-11T14:59:13Z") / 1000;
  const endEpoch = startEpoch + 60;
  assert.deepEqual(dashcamDownloadFields(startEpoch), { date: "2026-12-11", time: "23:59:13" });
  assert.deepEqual(dashcamDownloadFields(endEpoch), { date: "2026-12-12", time: "00:00:13" });
});

test("selected logs seed the first start and last end regardless of order", () => {
  assert.deepEqual(dashcamDownloadBounds([
    { startEpoch: 120, endEpoch: 180 },
    null,
    { startEpoch: 40, endEpoch: 100 },
    { startEpoch: 200, endEpoch: 0 },
  ]), { startEpoch: 40, endEpoch: 180 });
  assert.equal(dashcamDownloadBounds([null]), null);
});

test("disjoint selections show that recordings between the selected segments are included", async (context) => {
  const element = { addEventListener() {}, removeAttribute() {} };
  const dialog = {
    addEventListener(event, handler) { this[event] = handler; },
    querySelector() { return element; },
    setAttribute() {},
    showModal() {},
    remove() {},
  };
  const originalFormData = globalThis.FormData;
  globalThis.FormData = class { get() { return ""; } };
  context.after(() => {
    globalThis.FormData = originalFormData;
    delete globalThis.document;
    delete globalThis.getUIText;
    delete globalThis.escapeHtml;
  });
  globalThis.document = { createElement: () => dialog, body: { append() {} } };
  globalThis.getUIText = (key, fallback) => fallback;
  globalThis.escapeHtml = (value) => value;
  const first = { startEpoch: 40, endEpoch: 100 };
  const bounds = dashcamDownloadBounds([first, { startEpoch: 120, endEpoch: 180 }]);

  const multiple = openDashcamDownload({ bounds, selectedCount: 2 });
  assert.match(dialog.innerHTML, /includes any recordings between the selected segments/);
  dialog.close();
  await multiple;

  const single = openDashcamDownload({ bounds: first, selectedCount: 1 });
  assert.doesNotMatch(dialog.innerHTML, /includes any recordings between the selected segments/);
  dialog.close();
  await single;
});
