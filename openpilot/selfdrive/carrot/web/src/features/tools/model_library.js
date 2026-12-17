"use strict";
const EN = {
  title: "External driving model", internal: "Internal model",
  internal_help: "The comma's own driving model, used when no eGPU or Jetlink host runs the model. Applies from the next ignition.",
  internal_saved: "Saved. The internal model changes at the next ignition.",
  internal_running: "Last drive ran", internal_pending: "applies at the next ignition",
  internal_failed: "could not be loaded; the drive ran on CD210", internal_failed_short: "failed",
  internal_unavailable: "not installed",
  scarab_qcom_unavailable: "Scarab QCOM package missing or invalid",
  help: "eGPU and the Jetlink app share the main choice. eGPU applies it after reboot. The app applies it on the next parked connection unless a newer choice was made in the app. Jetson Orin USB has a separate selector. T6w5 and Springbok require an engine prepared on the Jetson.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "eGPU this boot", next: "Model", saved: "Saved. eGPU: reboot to apply. Jetlink host: switches while parked.",
  host_running: "Jetlink host running", host_preparing: "Jetlink host preparing", app_pick: "Sent to Jetlink host",
  app_pick_failed: "download or preparation failed; choose it again to retry",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 supports navigation inputs. Flip Flop, Light speed and Light speed 2 do not.",
  orin_label: "Jetson Orin USB · reconnect after parking", orin_default: "Existing connection",
  orin_trial: "trial", orin_pending: "waiting for reconnect",
  orin_saved: "Saved. Jetson USB applies the model when it reconnects while parked.",
  orin_contract_unverified: "Jetson model contract unverified",
  orin_engine_unavailable: "Prepared engine unavailable on Jetson USB",
  orin_engine_rejected: "Jetson engine failed verification",
  orin_warmup_failed: "Springbok initial inference failed. Switch back to the previous model and select Springbok again.",
  orin_engine_timeout: "Jetson engine preparation timed out",
  orin_engine_error: "Jetson reported an engine preparation error",
  orin_park_required: "Park, stop and disengage before selecting this model.",
  springbok_jetson_only: "Springbok 1.0 is available only through Jetson USB.",
  orin_springbok_noo: "NOO not supported. This model has no navigation map or command input.",
  orin_saved_choice: "Saved Jetson choice",
  ls2_jetson_only: "LS2 Nav v2 A0 requires Jetson Orin USB.",
  ls2_waiting: "Connect a compatible Orin over USB while parked to download and install automatically. Your selection stays unchanged.",
  ls2_downloading: "Downloading model",
  ls2_uploading: "Transferring model to Orin over USB",
  ls2_building: "Building the engine on Orin",
  ls2_failed: "Preparation failed. Check the USB connection and Orin storage while parked.",
  orin_download_failed: "LS2 download or verification failed. Check the internet connection and free space on the comma. Automatic retry on the next parked boot.",
  orin_cache_full: "Automatic installation stopped because Orin already has 6 or more engines. Your selection stays unchanged.",
  ls2_cached: "Engine files found. Loading and initial inference still need verification.",
  ls2_verify: "Verify and use LS2 on the next parked connection",
  ls2_ready: "Ready. Select manually while parked to apply on the next USB connection.",
  ls2_retry: "Initial inference failed. Reconfirm LS2 while parked to retry on the next USB connection.",
  ls2_confirm: "Retry LS2 on next connection",
  t6w5_jetson_only: "N16 KR T6w5 is available only through Jetson USB.",
  orin_t6w5_noo: "In NOO mode 2, Jetlink sends zeroed navigation commands to T6w5. Its auxiliary outputs are excluded from driving control.",
};
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
const SPRINGBOK = "springbok-1-0";
const LS2 = "ls2-nav-v2-a0";
const jetsonOnly = id => id === SPRINGBOK || id === LS2 || id === "n16-kr-t6w5";
const selectable = model => model.id === LS2 ? model.available === true : model.available !== false;
const ORIN_CHOICES = [
  { id: "default" },
  { id: "n16", name: "N16 Nav", sha256: "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a", noo: true },
  { id: "n16-kr-v8", name: "N16 KR v8", sha256: "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e", noo: true },
];
const CINQUE_V2 = "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec";

function orinModels(library) { return (library?.orin_models || ORIN_CHOICES).filter(model => model.id !== "scarab"); }
function unavailableReason(model) {
  if (model.id === LS2) {
    if (model.stage === "cached" && model.can_verify === true) return t("ls2_cached");
    if (model.preparation_error === "orin_download_failed") return t("orin_download_failed");
    if (model.blocked_reason === "orin_cache_full" || model.preparation_error === "orin_cache_full") return t("orin_cache_full");
    if (["downloading", "uploading", "building", "failed"].includes(model.stage)) return t(`ls2_${model.stage}`);
    if (!model.blocked_reason || model.blocked_reason === "orin_engine_unavailable") return t("ls2_waiting");
  }
  return t(Object.hasOwn(EN, model.blocked_reason) ? model.blocked_reason : "internal_unavailable");
}

async function action(kind, model, host = null) {
  try {
    const response = await postJson("/api/egpu/model/library", { action: kind, model });
    renderLibrary(response.library, true, host);
    const savedMessage = { internal: "internal_saved", orin: "orin_saved", verify_ls2: "orin_saved", select: "saved" };
    if (typeof showAppToast === "function") showAppToast(t(savedMessage[kind]));
    globalThis.CarrotEgpuModel?.refresh();
    return true;
  } catch (error) {
    const message = error?.message || String(error);
    const code = error?.payload?.error || message;
    if (typeof showAppToast === "function") showAppToast(Object.hasOwn(EN, code) ? t(code) : message, { tone: "error" });
    return false;
  }
}
export function hostModelName(library, host) {
  const sha = String(host?.sha256 || "").toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(sha)) return "";
  return orinModels(library).find(model => model.sha256 === sha)?.name
    || library?.models?.find(model => model.jetson_sha256 === sha)?.name
    || (sha === CINQUE_V2 ? "Cinque v2" : sha.slice(0, 12));
}
function hostModel(library, host) {
  const name = hostModelName(library, host);
  if (!name) return "";
  const sha = host.sha256.toLowerCase();
  const known = library.models.find(model => model.jetson_sha256 === sha);
  const noo = orinModels(library).find(model => model.sha256 === sha)?.noo
    ?? (known ? Boolean(known.noo) : undefined);
  return typeof noo === "boolean" ? `${name} · ${t(noo ? "noo" : "no_noo")}` : name;
}
function progressText(preparation) {
  if (!preparation?.stage) return "";
  const fraction = Number(preparation.fraction);
  return `${preparation.message || preparation.stage}${Number.isFinite(fraction) && fraction > 0 ? ` · ${(fraction * 100).toFixed(0)}%` : ""}`;
}
// The Jetlink host's running or preparing model, shown both in the summary
// and in the dialog: a phone or tablet switches while parked, so its state
// matters without opening the dialog.
function hostLine(library, host) {
  const running = hostModel(library, host);
  if (!running) return "";
  const peerModel = orinModels(library).find(model => model.sha256 === host.sha256?.toLowerCase());
  const usbOnly = peerModel?.id === SPRINGBOK || peerModel?.id === LS2;
  if (usbOnly && (host.transport !== "usb" || host.severity === "error" || !["ready", "loading"].includes(host.state))) return "";
  const progress = usbOnly && host.state === "ready" ? "" : progressText(host.preparation);
  const preparing = progress || (usbOnly && host.state === "loading");
  return `${t(preparing ? "host_preparing" : "host_running")}: ${running}${progress ? ` · ${progress}` : ""}`;
}
function internalModelName(internal, id) {
  return internal?.models?.find(m => m.id === id)?.name || id || "CD210";
}
// What drivingd loaded on the last start (`internal_model.last`), so a
// choice that failed to load is visible without reading logs.
function internalLastLine(internal) {
  const last = internal?.last;
  if (!last?.running) return "";
  const running = `${t("internal_running")}: ${internalModelName(internal, last.running)}`;
  if (last.error) {
    const model = internal.models.find(model => model.id === last.selected);
    const reason = model?.blocked_reason ? unavailableReason(model) : last.error;
    return `${running} · ${internalModelName(internal, last.selected)} ${t("internal_failed")} (${reason})`;
  }
  const selected = internal.models.find(model => model.id === internal.selected);
  if (selected?.blocked_reason) return `${running} · ${selected.name} (${unavailableReason(selected)})`;
  if (last.selected !== internal.selected) return `${running} · ${internalModelName(internal, internal.selected)} ${t("internal_pending")}`;
  return running;
}
export function renderLibrary(library, force = false, host = null) {
  if (!library?.models) return;
  const root = document.getElementById("externalModelLibrary");
  if (!root) return;
  root.hidden = false;
  const dialog = document.getElementById("modelLibraryDialog");
  const editor = document.getElementById("modelLibraryEditor");
  // Keep the submitted choice stable until its response arrives.
  if (!force && (editor.dataset.busy || editor.querySelector("select")?.disabled)) return;
  const effective = library.models.find(m => m.id === library.effective);
  const selected = library.models.find(m => m.id === library.selected);
  const effectiveName = effective?.name || library.effective_name || library.effective;
  const hostText = hostLine(library, host);
  if (!root.querySelector("button")) {
    const summary = text("div", "");
    summary.className = "model-library__summary";
    summary.append(text("strong", ""), text("p", ""));
    const button = text("button", "");
    button.id = "btnChangeModel";
    button.type = "button";
    button.className = "btn";
    button.setAttribute("aria-haspopup", "dialog");
    button.setAttribute("aria-controls", "modelLibraryDialog");
    button.addEventListener("click", () => dialog.showModal());
    root.append(summary, button);
    document.getElementById("btnCloseModelLibrary").addEventListener("click", () => dialog.close());
  }
  root.querySelector("strong").textContent = selected?.name || library.selected;
  const card = document.getElementById("egpuModelCard");
  const internal = library.internal_model;
  const internalName = internalModelName(internal, internal?.selected);
  const failed = internal?.last?.error && internal.last.selected === internal.selected;
  const choice = internal?.models?.find(model => model.id === internal.selected);
  let internalState = internalName;
  if (failed) internalState = `CD210 · ${internalName} ${t("internal_failed_short")}`;
  else if (choice?.blocked_reason) internalState += ` (${unavailableReason(choice)})`;
  else if (internal?.last?.running && internal.last.selected !== internal.selected) {
    internalState = `${internalModelName(internal, internal.last.running)} · ${internalName} ${t("internal_pending")}`;
  }
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent
    : `${t("internal")}: ${internalState}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = library.reboot_required
    ? `${t("pending_apply")} · ${t("current")} ${effectiveName} · ${state}`
    : [state, amount, hostText].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, library.app_pick, library.orin_model,
    library.orin_models, internal,
    host?.transport, host?.sha256, host?.state, host?.severity, host?.preparation, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  editor.replaceChildren();
  const internalChoices = internal?.models?.filter(model => !jetsonOnly(model.id));
  if (internalChoices?.length) {
    const internalLabel = text("label", t("internal"));
    const internalSelect = document.createElement("select");
    internalSelect.setAttribute("aria-label", t("internal"));
    for (const model of internalChoices) {
      // A bundle that is not on the device cannot run; keep it visible but not selectable.
      const name = model.noo === false ? `${model.name} · ${t("no_noo")}` : model.name;
      const option = text("option", model.available === false ? `${name} (${unavailableReason(model)})` : name);
      if (model.available === false && (model.blocked_reason || model.id !== internal.selected)) option.disabled = true;
      option.value = model.id;
      internalSelect.append(option);
    }
    internalSelect.value = internal.selected;
    internalLabel.append(internalSelect);
    internalSelect.addEventListener("change", async () => {
      if (!internalChoices.some(model => model.id === internalSelect.value && model.available !== false)) {
        internalSelect.value = internal.selected;
        return;
      }
      internalSelect.disabled = true;
      editor.dataset.busy = "1";
      const saved = await action("internal", internalSelect.value);
      delete editor.dataset.busy;
      if (!saved) renderLibrary(library, true, host);
      internalSelect.disabled = false;
    });
    editor.append(internalLabel);
    const lastLine = internalLastLine(internal);
    if (lastLine) editor.append(text("p", lastLine));
    editor.append(text("p", t("internal_help")));
  } else {
    editor.append(text("p", `${t("internal")}: ${internalName}`));
  }
  editor.append(text("h3", t("title")), text("p", t("help")));
  editor.append(text("p", `${t("current")} ${effectiveName} · ${t((effective?.noo ?? library.effective_noo) ? "noo" : "no_noo")}`));
  const label = text("label", t("next"));
  const select = document.createElement("select");
  select.setAttribute("aria-label", t("next"));
  const appChoices = library.models.filter(model => !jetsonOnly(model.id) && model.id !== "scarab");
  for (const model of appChoices) {
    const option = text("option", `${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  select.addEventListener("change", async () => {
    if (!appChoices.some(model => model.id === select.value)) {
      select.value = library.selected;
      return;
    }
    select.disabled = true;
    editor.dataset.busy = "1";
    const saved = await action("select", select.value);
    delete editor.dataset.busy;
    if (!saved) renderLibrary(library, true, host);
    select.disabled = false;
  });
  editor.append(label);
  const choices = orinModels(library);
  const orinChoice = choices.find(model => model.id === library.orin_model);
  if (library.orin_model || library.orin_models) {
    const orinLabel = text("label", t("orin_label"));
    const orin = document.createElement("select");
    orin.setAttribute("aria-label", t("orin_label"));
    for (const model of choices) {
      const { id, name } = model;
      const label = id === "default" ? t("orin_default") : id === SPRINGBOK ? `${name} · ${t("no_noo")}` : name;
      const suffix = !selectable(model) ? unavailableReason(model) : id === "n16-kr-v8" || id === LS2 ? t("orin_trial") : "";
      const option = text("option", suffix ? `${label} (${suffix})` : label);
      option.value = id;
      option.disabled = !selectable(model);
      orin.append(option);
    }
    orin.value = orinChoice?.id || "";
    const saveOrin = async () => {
      if (editor.dataset.busy) return;
      if (!choices.some(model => model.id === orin.value && selectable(model))) {
        orin.value = orinChoice?.id || "";
        return;
      }
      orin.disabled = true;
      editor.dataset.busy = "1";
      const saved = await action("orin", orin.value, host);
      delete editor.dataset.busy;
      if (!saved) renderLibrary(library, true, host);
      orin.disabled = false;
    };
    orin.addEventListener("change", saveOrin);
    orinLabel.append(orin);
    editor.append(orinLabel);
    const ls2 = choices.find(model => model.id === LS2);
    const retry = ls2?.preparation_error === "orin_warmup_failed" && selectable(ls2);
    if (ls2 && (orinChoice !== ls2 || retry)) {
      const ready = retry ? t("ls2_retry") : t("ls2_ready");
      editor.append(text("p", `${ls2.name} · ${selectable(ls2) ? ready : unavailableReason(ls2)}`));
    }
    if (ls2?.stage === "cached" && ls2.can_verify === true && orinChoice !== ls2) {
      const verify = text("button", t("ls2_verify"));
      verify.type = "button";
      verify.className = "btn";
      verify.addEventListener("click", async () => {
        if (editor.dataset.busy) return;
        editor.dataset.busy = "1";
        verify.disabled = true;
        await action("verify_ls2", LS2, host);
        delete editor.dataset.busy;
        verify.disabled = false;
      });
      editor.append(verify);
    }
    if (retry && orinChoice === ls2) {
      const confirm = text("button", t("ls2_confirm"));
      confirm.type = "button";
      confirm.className = "btn";
      confirm.addEventListener("click", saveOrin);
      editor.append(confirm);
    }
    if (orinChoice?.sha256) {
      const usbOnly = orinChoice.id === SPRINGBOK || orinChoice.id === LS2;
      const connected = host?.state === "ready" && host.severity !== "error" && host.sha256?.toLowerCase() === orinChoice.sha256
        && (!usbOnly || host.transport === "usb");
      const pending = connected || (retry && orinChoice === ls2) ? "" : !selectable(orinChoice) ? unavailableReason(orinChoice) : t("orin_pending");
      editor.append(text("p", [`${t(usbOnly ? "orin_saved_choice" : "app_pick")}: ${orinChoice.name}`, pending].filter(Boolean).join(" · ")));
    }
  }
  if (orinChoice?.id === SPRINGBOK) {
    editor.append(text("p", [t("springbok_jetson_only"), t("orin_springbok_noo")].join(" ")));
  }
  if (orinChoice?.id === "n16-kr-t6w5") {
    editor.append(text("p", `${t("t6w5_jetson_only")} ${t("orin_t6w5_noo")}`));
  }
  if (hostText) editor.append(text("p", hostText));
  const picked = library.models.find(m => m.id === library.app_pick?.model);
  if (picked && !orinChoice?.sha256) editor.append(text("p", `${t("app_pick")}: ${picked.name}${library.app_pick.failed ? ` · ${t("app_pick_failed")}` : ""}`));
  editor.append(text("p", t("shared")));
  if (library.reboot_required) editor.append(text("p", t("saved")));
}
