import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

import { normalizeSettingsCatalog } from "../src/features/settings/catalog.js";

test("Tools copies the settings without use on this car too, whoever loads the list", async () => {
  const source = readFileSync(new URL("../src/features/tools/runtime.js", import.meta.url), "utf8");
  const build = source.slice(source.indexOf("  function getAllSettingNames"), source.indexOf('  bindOnce("btnCopySettings"'));
  const server = () => ({
    ok: true,
    categories: [{ id: "car", groups: [{ id: "steer", sections: [{ id: "s", items: ["AlwaysLateral"] }] }] }],
    items_by_group: { steer: [{ name: "AlwaysLateral" }] },
    hidden_items: [{ name: "SpeedFromPCM" }],
  });
  for (const loaded of [null, normalizeSettingsCatalog(server())]) {
    const copy = vm.runInNewContext(`${build}; buildSettingsJsonText`, {
      SETTINGS: loaded, normalizeSettingsCatalog,
      getJson: async () => server(),
      bulkGet: async names => Object.fromEntries(names.map(name => [name, 1])),
    });
    const { text, count } = await copy();
    assert.deepEqual(JSON.parse(text), { AlwaysLateral: 1, SpeedFromPCM: 1 });
    assert.equal(count, 2);
  }
});
