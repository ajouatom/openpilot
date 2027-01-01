import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const read = path => readFileSync(new URL(path, import.meta.url), "utf8");

test("Git Reset asks once and runs the only mode the server takes", async () => {
  const text = read("../src/features/tools/runtime.js");
  const action = text.slice(text.indexOf("async function runGitResetMode("), text.indexOf('bindOnce("btnGitBranch",'));
  for (const confirm of [false, true]) {
    let click;
    const runs = [];
    vm.runInNewContext(action, {
      LANG: "en", UI_STRINGS: { en: {} },
      bindOnce: (_, handler) => { click = handler; },
      openAppDialog: async () => "soft",
      appConfirm: async () => confirm,
      runTool: async (name, options) => { runs.push([name, options.mode, options.target]); },
    });
    await click();
    assert.deepEqual(runs, confirm ? [["git_reset", "hard", "HEAD"]] : []);
  }
  assert.match(read("../js/generated/tools.js"), /"btnGitReset",\(\)=>\w+\("hard"\)/);
});
