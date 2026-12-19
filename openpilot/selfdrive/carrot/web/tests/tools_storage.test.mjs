import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

function storage(response) {
  const node = () => ({
    dataset: {}, style: { setProperty() {} }, children: [],
    setAttribute(k, v) { this[k] = v; },
    append(child) { this.children.push(child); },
    replaceChildren() { this.children = []; },
  });
  const button = node(), track = node(), legend = node(), free = node(), total = node();
  const el = {
    hidden: true,
    querySelector: key => ({
      "#storageUnit": button, ".storage-track": track, ".storage-legend": legend,
      strong: free, ".storage-line span": total,
    })[key],
    querySelectorAll: () => legend.children.map(item => item.children[0]),
  };
  const requests = [];
  const context = vm.createContext({
    document: { getElementById: id => id === "toolsStorage" ? el : null, createElement: node },
    getJson: async path => { requests.push(path); return response; },
    getUIText: (key, fallback) => fallback,
  });
  const source = readFileSync(new URL("../src/features/tools/runtime.js", import.meta.url), "utf8");
  vm.runInContext(source.slice(source.indexOf("async function refreshToolsStorage"), source.indexOf("function ensureToolsUpdateAgoTicker")), context);
  return { button, el, free, legend, refresh: context.refreshToolsStorage, requests, total, track };
}

test("Tools shows allocated space and switches units without fetching again", async () => {
  const gib = 2 ** 30;
  const ui = storage({ free: 2*gib, total: 8*gib, sizes: {
    video: 2*gib, logs: gib, screen: 1024, software: 2*gib, carrot: 0,
  } });
  await ui.refresh();
  assert.equal(ui.el.hidden, false);
  assert.equal(ui.free.textContent, "2.0 GiB free");
  assert.equal(ui.total.textContent, "Total 8.0 GiB");
  assert.equal(ui.legend.children.length, 6);
  assert.equal(ui.legend.children[4].children[0].textContent, "<0.1 GiB");
  assert.equal(ui.track.children.at(-1).textContent, "25%");
  assert.equal(ui.track.children.reduce((n, segment) => n + parseFloat(segment.style.width), 0), 100);
  ui.button.onclick();
  assert.equal(ui.total.textContent, "Total 8.6 GB");
  assert.equal(ui.button["aria-label"], "Switch to GiB");
  ui.button.onclick();
  assert.equal(ui.free.textContent, "2.0 GiB free");
  assert.deepEqual(ui.requests, ["/api/tools/storage"]);
});

test("Tools hides incomplete or invalid storage data", async () => {
  for (const response of [{ ok: false }, { total: 8, free: 10 }, { total: 8, free: 0, sizes: {} }]) {
    const ui = storage(response);
    await ui.refresh();
    assert.equal(ui.el.hidden, true);
  }
});
