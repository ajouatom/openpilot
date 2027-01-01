import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import test from "node:test";
import vm from "node:vm";

const api = await readFile(new URL("../js/shared/api.js", import.meta.url), "utf8");
const page = await readFile(new URL("../js/pages/setting.js", import.meta.url), "utf8");
const runtime = await readFile(new URL("../js/realtime/app_realtime.js", import.meta.url), "utf8");

test("experimental DM requires acknowledgement before a settings write", async () => {
  const writes = [];
  let accepted = false;
  let prompts = 0;
  const context = vm.createContext({
    window: { CarrotParamCommit: { create: () => ({ commit: async (...args) => writes.push(args) }) } },
    appConfirm: async () => { prompts++; return accepted; },
    getUIText: (_key, fallback) => fallback,
  });
  vm.runInContext(api, context);
  await assert.rejects(context.setParam("DriverMonitoringMode", 1));
  assert.equal(writes.length, 0);
  accepted = true;
  await context.setParam("DriverMonitoringMode", "1");
  assert.equal(writes.length, 1);
  assert.equal(prompts, 2);
  await context.setParam("DriverMonitoringMode", 0);
  await context.setParam("CarrotVisionEnabled", 1);
  assert.equal(prompts, 2);
  assert.equal(writes.length, 3);
  await context.setParam("DriverMonitoringMode", 3);  // work-PDA trial levels ask too
  assert.equal(prompts, 3);
});

test("the default button reports a refused or failed save once, not as restored", async () => {
  const cut = (from, to) => page.slice(page.indexOf(from), page.indexOf(to, page.indexOf(from)) + to.length);
  let fails = true;
  const toasts = [];
  const context = vm.createContext({
    defaultBtn: {}, val: { dataset: { committedValue: "3" } }, p: { default: 5 }, name: "X", group: "g", originGroup: "g",
    profile: null, el: {}, LANG: "en", UI_STRINGS: { en: { set_failed: "failed: " } },
    normalizeSettingValue: Number, formatSettingDisplayValue: String, appConfirm: async () => true,
    getUIText: (_key, fallback) => fallback, showAppToast: (text) => toasts.push(text),
    setParam: async () => { if (fails) throw new Error("no space"); },
    syncSettingControlState() {}, cacheSettingValue() {}, refreshSettingHistory() {},
    document: { querySelectorAll: () => [{ dataset: { settingName: "X" }, querySelector: () => context.val }] },
  });
  vm.runInContext(cut("function applyRestoredSettingValuesToRenderedItems(", "\n}\n") + cut("    async function commitSettingValue(", "\n    }\n") + cut("    defaultBtn.onclick = ", "\n    };\n"), context);
  const press = () => context.defaultBtn.onclick({ stopPropagation() {} });
  await press();
  assert.deepEqual(toasts, ["failed: no space"]);
  assert.equal(context.val.dataset.committedValue, "3");
  fails = false;
  await press();
  assert.deepEqual(toasts.slice(1), ["Restored to default"]);
  await press();
  assert.equal(toasts[2], "Already at default");
  // Another screen stored a value: the button goes by what the device has now.
  context.applyRestoredSettingValuesToRenderedItems({ X: 7 }, { animate: false });
  await press();
  assert.equal(toasts[3], "Restored to default");
  assert.equal(context.val.dataset.committedValue, "5");
});

test("Carrot Vision accepts typed booleans from Params and raw legacy values", () => {
  const start = runtime.indexOf("function normalizeRuntimeBool(");
  const end = runtime.indexOf("let _carrotVisionEnvironmentSignature", start);
  const context = vm.createContext({ CARROT_DEVICE_RUNTIME_STATE: {}, window: {} });
  vm.runInContext(runtime.slice(start, end), context);
  for (const value of [true, 1, "1", "true"]) {
    context.updateCarrotDeviceRuntimeState({ carrotVisionEnabled: value });
    assert.equal(context.CARROT_DEVICE_RUNTIME_STATE.carrotVisionEnabled, 1);
  }
  for (const value of [false, 0, "0", "false"]) {
    context.updateCarrotDeviceRuntimeState({ carrotVisionEnabled: value });
    assert.equal(context.CARROT_DEVICE_RUNTIME_STATE.carrotVisionEnabled, 0);
  }
});
