import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = path => readFileSync(new URL(path, import.meta.url), "utf8");

test("an update that Git reports only as a branch reset asks for the restart", () => {
  const text = read("../src/features/tools/runtime.js");
  const source = text.slice(text.indexOf("function didGitPullUpdate("), text.indexOf("async function confirmText("));
  const asks = result => vm.runInNewContext(`${source}; didGitPullUpdate(result)`, {
    result, normalizeToolsOutText: value => String(value),
  });
  const out = "Reset branch 'joongyu01/carrot-wip-optimized'\nYour branch is up to date with 'origin/joongyu01/carrot-wip-optimized'.";
  assert.equal(asks({ out, update_summary: { updated: true } }), true);
  assert.equal(asks({ out, update_summary: { updated: false } }), false);
  assert.equal(asks({ out: "Updating 1..2\nFast-forward" }), true);
  assert.equal(asks({ out: "Already up to date." }), false);
  assert.match(read("../js/generated/tools.js"), /update_summary\?\.updated\)return!0/);
});
