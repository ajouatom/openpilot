import assert from "node:assert/strict";
import test from "node:test";
import { readFileSync } from "node:fs";
import vm from "node:vm";

import { CarrotEgpuModel } from "../src/features/tools/egpu_model.js";

for (const language of ["ko", "en"]) {
  test(`blocked GPU shows cause, next-boot recovery and gated action (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => { globalThis.document = savedDocument; globalThis.getUIText = savedTranslator; });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const status = { available: true, state: "error", error_code: "rejected", rejection: {
      blocked: true, can_request: false, reason: "device_restart_required", phase: "boot_validation", error: "RuntimeError: Device hang detected",
    } };
    CarrotEgpuModel.render(status);
    assert.ok(elements.get("egpuModelDetail").textContent.includes(strings.egpu_model_blocked_device));
    assert.match(elements.get("egpuModelDetail").textContent, /boot_validation: RuntimeError: Device hang detected/);
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, false);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
    status.rejection.can_request = true;
    CarrotEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, false);
    status.rejection.retry_pending = true;
    CarrotEgpuModel.render(status);
    assert.equal(elements.get("btnEgpuRetryVerification").disabled, true);
    assert.equal(elements.get("egpuModelRecovery").textContent, strings.egpu_model_retry_pending);
    CarrotEgpuModel.render({ ...status, active: true, state: "compiled", error_code: null });
    assert.equal(elements.get("btnEgpuRetryVerification").hidden, true);
  });
}

for (const language of ["ko", "en"]) {
  test(`USB handoff reasons render localized text and retain diagnostic codes (${language})`, (t) => {
    const savedDocument = globalThis.document;
    const savedTranslator = globalThis.getUIText;
    t.after(() => {
      globalThis.document = savedDocument;
      if (savedTranslator === undefined) delete globalThis.getUIText;
      else globalThis.getUIText = savedTranslator;
    });
    let strings;
    vm.runInNewContext(readFileSync(new URL(`../js/translations/${language}.js`, import.meta.url), "utf8"), {
      window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
    });
    const elements = new Map();
    globalThis.document = { getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { remove() {} } });
      return elements.get(id);
    } };
    globalThis.getUIText = (key, fallback) => strings[key] || fallback;
    const codes = ["opt_in_missing", "opt_in_invalid", "controller", "platform", "offroad", "usb_role",
      "gadget_identity", "gadget_functions", "gadget_tree", "controller_changed", "other_owner",
      "lock_invalid", "lock_busy", "udc_attribute", "write_failed", "still_bound", "io_error", "not_root", "helper_failed"];
    for (const code of codes) {
      const reason = `setup_gadget.sh failed: jetlink: [adb-handoff:${code}] observed state`;
      CarrotEgpuModel.render({ available: false, jetlink: { label: "Jetlink", severity: "error", reason } });
      const shown = elements.get("jetlinkHealth").textContent;
      assert.ok(strings[`egpu_model_handoff_${code}`]);
      assert.ok(shown.includes(strings[`egpu_model_handoff_${code}`]));
      assert.ok(shown.includes(reason));
      assert.equal(elements.get("egpuModelState").textContent, strings.egpu_model_host_usb_error);
    }
    CarrotEgpuModel.render({ available: false, jetlink: {
      label: "Jetlink", severity: "error", reason: "[adb-handoff:future_code] future detail",
    } });
    assert.match(elements.get("jetlinkHealth").textContent, /future_code.*future detail/);
  });
}

test("delivery failures explain automatic recovery and installed files do not imply active inference", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  CarrotEgpuModel.render({ available: true, state: "waiting_for_network", error_code: "dns",
    detail: "Temporary failure in name resolution", can_restart: false });
  assert.match(elements.get("egpuModelState").textContent, /automatic retry/);
  assert.match(elements.get("egpuModelDetail").textContent, /resolve.*retry is automatic/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /Temporary failure/);
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "installed", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /next start/);
  assert.doesNotMatch(elements.get("egpuModelState").textContent, /running/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU running");
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "runtime", active: false });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
  for (const [error_code, expected] of [["pcie", /connection could not start/], ["timeout", /too long to respond/], ["usb", /Communication.*interrupted/]]) {
    CarrotEgpuModel.render({ available: true, state: "error", error_code, active: false, compiled: true,
      detail: "Last worker stage: load_model" });
    assert.match(elements.get("egpuModelDetail").textContent, expected);
    assert.match(elements.get("egpuModelDetail").textContent, /internal model is selected/);
    assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /load_model|worker|contains the cause/);
    assert.equal(elements.get("egpuModelState").textContent, "eGPU unavailable");
    assert.equal(elements.get("egpuModelRecovery").hidden, false);
    assert.match(elements.get("egpuModelRecovery").textContent, /parked.*User \/ System.*Reboot once.*screenshot/);
    assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  }
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelRecovery").hidden, true);
  assert.equal(elements.get("egpuModelRecovery").textContent, "");
  CarrotEgpuModel.render({ available: true, state: "recovering", compiled: true, active: false });
  assert.match(elements.get("egpuModelState").textContent, /reconnecting/);
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*three times/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: true, state: "recovery_ready", compiled: true, active: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU READY");
  assert.match(elements.get("egpuModelDetail").textContent, /Test calculations passed.*internal model/);
  CarrotEgpuModel.render({ available: true, state: "recovery_stopped", compiled: true, active: false,
    detail: "GPU load: PCIe link not up (LTSSM=0x00)" });
  assert.match(elements.get("egpuModelDetail").textContent, /internal model.*parked.* · GPU load: PCIe link not up/);
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "future_code", detail: "internal stack trace" });
  assert.match(elements.get("egpuModelDetail").textContent, /screenshot/);
  assert.doesNotMatch(elements.get("egpuModelDetail").textContent, /future_code|stack trace/);
  CarrotEgpuModel.render({ available: true, state: "error", error_code: "rejected", compiled: false, can_restart: false });
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  assert.equal(elements.get("egpuModelDiagnostics").hidden, false);
  assert.match(elements.get("egpuModelDetail").textContent, /download the diagnostics/);
  CarrotEgpuModel.render({ available: true, state: "compiled", compiled: true, active: true });
  assert.equal(elements.get("egpuModelDiagnostics").hidden, true);
});

test("Korean timeout guidance names the actual reboot menu without exposing worker details", (t) => {
  const savedDocument = globalThis.document;
  const savedTranslator = globalThis.getUIText;
  t.after(() => {
    globalThis.document = savedDocument;
    if (savedTranslator === undefined) delete globalThis.getUIText;
    else globalThis.getUIText = savedTranslator;
  });
  let strings;
  vm.runInNewContext(readFileSync(new URL("../js/translations/ko.js", import.meta.url), "utf8"), {
    window: { CarrotTranslations: { register(_language, translation) { strings = translation.strings; } } },
  });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
    return elements.get(id);
  } };
  globalThis.getUIText = (key, fallback) => strings[key] || fallback;
  CarrotEgpuModel.render({ available: true, state: "error", compiled: true, error_code: "timeout",
    detail: "Last worker stage: load_model", can_restart: false });
  assert.equal(elements.get("egpuModelState").textContent, "eGPU 사용 중단");
  assert.equal(elements.get("egpuModelDetail").textContent, "eGPU 응답이 늦어 내부 모델을 선택했습니다.");
  const recovery = elements.get("egpuModelRecovery");
  assert.equal(recovery.hidden, false);
  assert.ok(recovery.textContent.includes(strings.user_system));
  assert.ok(recovery.textContent.includes(strings.reboot));
  assert.match(recovery.textContent, /주차 후.*한 번.*다시 발생하면/);
});

test("model update card shows download progress before compilation is available", (t) => {
  const elements = new Map();
  const previousDocument = Object.getOwnPropertyDescriptor(globalThis, "document");
  t.after(() => {
    if (previousDocument) Object.defineProperty(globalThis, "document", previousDocument);
    else delete globalThis.document;
  });
  globalThis.document = {
    getElementById(id) {
      if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {} } });
      return elements.get(id);
    },
  };
  const status = {
    available: true, state: "downloading", model_id: "new-model", compiled: false, can_restart: false,
    downloaded_bytes: 50 * 1024 * 1024, total_bytes: 200 * 1024 * 1024, progress: 25,
  };
  CarrotEgpuModel.render(status);
  assert.equal(elements.get("egpuModelState").textContent, "Downloading");
  assert.equal(elements.get("egpuModelProgress").hidden, false);
  assert.equal(elements.get("egpuModelProgressBar").style.width, "25%");
  assert.equal(elements.get("egpuModelAmount").textContent, "50.0 MB / 200.0 MB · 25.0%");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  CarrotEgpuModel.render({ ...status, state: "verifying", progress: 100 });
  assert.equal(elements.get("egpuModelState").textContent, "Verifying download");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);

  CarrotEgpuModel.render({ ...status, state: "ready", progress: 100, can_restart: true });
  assert.equal(elements.get("egpuModelState").textContent, "Ready to compile");
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, false);
  assert.equal(elements.get("btnEgpuCompileRestart").disabled, false);
});

test("Jetson-only card shows IP and temperature, clears stale values and cannot compile eGPU", (t) => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  const jetlink = { label: "jetSON", severity: "ok", addresses: ["192.168.0.199"], temp_c: 64.5 };
  CarrotEgpuModel.render({ available: false, jetlink });
  assert.equal(elements.get("egpuModelCard").hidden, false);
  assert.match(elements.get("jetlinkHealth").textContent, /192\.168\.0\.199.*64\.5/);
  assert.equal(elements.get("btnEgpuCompileRestart").hidden, true);
  CarrotEgpuModel.render({ available: false, jetlink: { ...jetlink, severity: "error", addresses: [], temp_c: null } });
  assert.doesNotMatch(elements.get("jetlinkHealth").textContent, /192\.168|64\.5/);
  assert.equal(elements.get("egpuModelCard").dataset.state, "error");
});

test("host reasons use Korean translations while preserving unknown diagnostics", (t) => {
  const savedDocument = globalThis.document;
  const savedTranslator = globalThis.getUIText;
  t.after(() => {
    globalThis.document = savedDocument;
    if (savedTranslator === undefined) delete globalThis.getUIText;
    else globalThis.getUIText = savedTranslator;
  });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { toggle() {}, remove() {} } });
    return elements.get(id);
  } };
  globalThis.getUIText = (key, fallback) => ({
    egpu_model_host_not_connected: "Jetson이 연결되지 않음",
    egpu_model_host_unavailable: "Jetson 연결을 사용할 수 없음",
    egpu_model_host_health_unavailable: "Jetson 상태 정보를 받을 수 없음",
  })[key] || fallback;
  for (const [reason, expected] of [
    ["Host not connected", "Jetson이 연결되지 않음"],
    ["Host connection unavailable", "Jetson 연결을 사용할 수 없음"],
    ["Host health unavailable", "Jetson 상태 정보를 받을 수 없음"],
    ["USB transport failed: EPIPE", "USB transport failed: EPIPE"],
  ]) {
    CarrotEgpuModel.render({ available: false, jetlink: { label: "jetSON", severity: "unknown", reason } });
    assert.ok(elements.get("jetlinkHealth").textContent.endsWith(expected));
  }
});

test('Jetson card describes the connected engine and clears its name on disconnect', t => {
  const saved = globalThis.document;
  t.after(() => { globalThis.document = saved; });
  const elements = new Map();
  globalThis.document = { getElementById(id) {
    if (id === "externalModelLibrary") return null;
    if (!elements.has(id)) elements.set(id, { dataset: {}, style: {}, classList: { remove() {} } });
    return elements.get(id);
  } };
  const library = { effective: 'n16', models: [{ id: 'n16', name: 'N16 Nav' }] };
  const host = {
    label: 'jetSON', state: 'ready', severity: 'ok', addresses: ['10.132.239.70'],
    temp_c: 60.7, sha256: '82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e',
  };
  CarrotEgpuModel.render({ available: false, library, jetlink: host });
  assert.equal(elements.get('egpuModelTitle').textContent, 'jetSON N16 KR v8');
  assert.match(elements.get('jetlinkHealth').textContent, /10\.132\.239\.70.*60\.7 °C/);
  CarrotEgpuModel.render({ available: false, library, jetlink: { ...host, state: 'retrying', severity: 'error' } });
  assert.equal(elements.get('egpuModelTitle').textContent, 'jetSON');
  assert.equal(elements.get('egpuModelCard').dataset.state, 'error');
});
