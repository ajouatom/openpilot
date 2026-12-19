import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import { DriveContent } from "../src/features/drive/core/content.js";
import { normalizeDriveLayoutContents } from "../src/features/drive/core/layout_spec.js";
import { createDriveContentRegistryFromCatalog } from "../src/features/drive/core/registry.js";
import { createDriveWorkspaceRuntime } from "../src/features/drive/core/workspace_runtime.js";
import { createDriveContentFactories } from "../src/features/drive/factory_catalog.js";

class Element {
  constructor() {
    this.children = [];
  }
  append(...children) {
    this.children.push(...children);
  }
  setAttribute(name, value) {
    this[name] = value;
  }
  removeAttribute(name) {
    delete this[name];
  }
  remove() {
    this.removed = true;
  }
}

function harness({ ignoreAbort = false } = {}) {
  const host = new Element();
  const document = new EventTarget();
  document.createElement = () => new Element();
  document.hidden = false;
  let sequence = 0;
  const requests = [];
  const revoked = [];
  const timers = new Map();
  const target = {
    document,
    DriveContent,
    AbortController,
    URL: {
      createObjectURL: () => "blob:map",
      revokeObjectURL: (url) => revoked.push(url),
    },
    getUIText: (key) => key,
    fetch(path, options) {
      return new Promise((resolve, reject) => {
        if (!ignoreAbort) {
          options.signal.addEventListener("abort", () => reject(options.signal.reason), { once: true });
        }
        requests.push({ path, options, resolve });
      });
    },
    setTimeout(callback, delay) {
      timers.set(++sequence, { callback, delay });
      return sequence;
    },
    clearTimeout(id) { timers.delete(id); },
  };
  const content = createDriveContentFactories(target).mapbox();
  content.mount(host);
  const [panel] = host.children;
  const [[image, status], footer] = panel.children.map((element) => element.children);
  function tick() {
    const [id, refresh] = [...timers].find(([, t]) => t.delay === 500);
    timers.delete(id);
    void refresh.callback();
  }
  return { content, document, requests, image, status, footer, revoked, timers, tick };
}

const settle = () => new Promise((resolve) => setImmediate(resolve));
const response = (status, reason) => ({
  status,
  ok: status < 300,
  headers: new Headers({ "X-Nav-Map-Status": reason }),
  blob: async () => new Blob(),
});

test("Mapbox is a live Area 2 choice and replay restores the existing layout", () => {
  const catalog = JSON.parse(readFileSync(new URL("../src/features/drive/core/content_catalog.json", import.meta.url)));
  const factories = Object.fromEntries(catalog.contents.map(({ id }) => [id, () => null]));
  const registry = createDriveContentRegistryFromCatalog(catalog, factories);
  const saved = { area1: "vision", area2: "mapbox" };
  assert.deepEqual(normalizeDriveLayoutContents(saved, { registry }), saved);
  assert.equal(normalizeDriveLayoutContents(saved, { registry, source: "replay" }).area2, "navigation");
  assert.equal(normalizeDriveLayoutContents({ area1: "mapbox" }, { registry }).area1, "vision");
});

test("the panel displays ready maps and clears the old image when guidance expires", async () => {
  const h = harness();
  assert.equal(h.requests.length, 0);
  h.content.activate();
  assert.equal(h.requests[0].path, "/api/navigation/map.png");
  assert.equal(h.footer[0].href, "/navigation");
  h.requests[0].resolve(response(200, "ready"));
  await settle();
  assert.equal(h.image.src, "blob:map");
  assert.equal(h.image.hidden, false);
  assert.equal(h.status.hidden, true);
  h.tick();
  h.requests[1].resolve(response(204, "offroad"));
  await settle();
  assert.equal(h.image.hidden, true);
  assert.deepEqual(h.revoked, ["blob:map"]);
  assert.equal(h.status.textContent, "drive_mapbox_offroad");
  h.content.destroy();
  assert.equal(h.timers.size, 0);
});

test("hidden tabs and switching away abort requests and stop polling", async () => {
  const h = harness();
  h.content.activate();
  h.document.hidden = true;
  h.document.dispatchEvent(new Event("visibilitychange"));
  assert.equal(h.requests[0].options.signal.aborted, true);
  await settle();
  assert.equal(h.timers.size, 0);
  h.document.hidden = false;
  h.document.dispatchEvent(new Event("visibilitychange"));
  assert.equal(h.requests.length, 2);
  h.content.deactivate({ keepWarm: true });
  assert.equal(h.requests[1].options.signal.aborted, true);
  await settle();
  assert.equal(h.timers.size, 0);
  assert.equal(h.image.hidden, true);
});

test("stock reroute blanks the old route until the replacement preview is ready", async () => {
  const h = harness();
  h.content.activate();
  h.requests[0].resolve(response(200, "ready"));
  await settle();
  h.tick();
  h.requests[1].resolve(response(204, "route_recalculating"));
  await settle();
  assert.equal(h.image.hidden, true);
  assert.equal(h.status.textContent, "drive_mapbox_route_recalculating");
  h.tick();
  h.requests[2].resolve(response(200, "ready"));
  await settle();
  assert.equal(h.image.hidden, false);
  h.content.destroy();
});

test("a stalled map request times out and the panel resumes polling", async () => {
  const h = harness();
  h.content.activate();
  const [, timeout] = [...h.timers].find(([, timer]) => timer.delay === 5000);
  timeout.callback();
  await settle();
  assert.equal(h.requests[0].options.signal.aborted, true);
  assert.equal(h.status.textContent, "drive_mapbox_unavailable");
  h.tick();
  h.requests[1].resolve(response(200, "ready"));
  await settle();
  assert.equal(h.image.hidden, false);
  h.content.destroy();
  assert.equal(h.timers.size, 0);
});

test("a visible panel ignores responses from before it was hidden", async () => {
  const h = harness({ ignoreAbort: true });
  h.document.hidden = true;
  h.content.activate();
  assert.equal(h.requests.length, 0);
  h.document.hidden = false;
  h.document.dispatchEvent(new Event("visibilitychange"));
  h.document.hidden = true;
  h.document.dispatchEvent(new Event("visibilitychange"));
  h.document.hidden = false;
  h.document.dispatchEvent(new Event("visibilitychange"));
  h.requests[0].resolve(response(200, "ready"));
  await settle();
  assert.equal(h.image.hidden, true);
  h.requests[1].resolve(response(200, "route_position"));
  await settle();
  assert.equal(h.status.textContent, "drive_mapbox_route_position");
  h.content.destroy();
});

test("replay loads Vision on demand and restores the Navi and Mapbox live layout", () => {
  const root = { classList: new Set(), dataset: {} };
  root.classList.remove = root.classList.delete.bind(root.classList);
  root.classList.contains = root.classList.has.bind(root.classList);
  const target = {};
  const document = { body: { dataset: { page: "carrot" } } };
  const vision = DriveContent.create("vision");
  const assignments = [];
  const factoryCalls = [];
  let suspended = false;
  let presented;
  const registry = {
    create(id, context) {
      factoryCalls.push({ id, context });
      target.DriveContentVision = vision;
      return vision;
    },
  };
  const runtime = createDriveWorkspaceRuntime({
    target,
    document,
    registry,
    elements: { root, visionRoot: { classList: root.classList } },
    layoutSpec: {
      read: (_, orientation) => ({
        orientation, ratio: 0.5, mode: "split", area1Content: "navigation", area2Content: "mapbox",
      }),
    },
    createWorkspace: () => ({
      setContents(selection) { assignments.push(selection); },
      setOrientation() {},
      setRatio() {},
      setLayout() {},
      setSuspended(value) { suspended = value; },
      setActive() {},
      applyGeometry() {},
      assertDomOwnership() {},
      presentContent(content, host, context) {
        assert.equal(suspended, true);
        assert.equal(host, root);
        assert.equal(context.source, "replay");
        presented = content;
      },
      restorePresentedContent(content) {
        assert.equal(content, presented);
        presented = null;
        return true;
      },
      snapshot: () => ({}),
      destroy() {},
    }),
  });
  assert.equal(factoryCalls.length, 0);
  runtime.setReplayPresentation(true);
  assert.equal(presented, vision);
  assert.deepEqual(factoryCalls, [{
    id: "vision", context: { slot: "primary", source: "replay", fallbackId: "vision", selectedIds: [] },
  }]);
  runtime.setReplayPresentation(false);
  assert.equal(suspended, false);
  assert.equal(presented, null);
  assert.deepEqual(assignments, [
    { primaryId: "navigation", secondaryId: "mapbox" },
    { primaryId: "navigation", secondaryId: "mapbox" },
  ]);
  runtime.destroy();
});
