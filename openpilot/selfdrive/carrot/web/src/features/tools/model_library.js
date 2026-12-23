"use strict";
const EN = {
  title: "External driving model", internal: "Internal model",
  internal_help: "The comma's own driving model, used when no eGPU or Jetlink host runs the model. Applies from the next ignition.",
  internal_saved: "Saved. The internal model changes at the next ignition.",
  internal_running: "Last drive ran", internal_pending: "applies at the next ignition",
  internal_failed: "could not be loaded; the drive ran on CD210", internal_failed_short: "failed",
  internal_unavailable: "not installed",
  help: "One choice for eGPU and Jetlink hosts. eGPU applies it after the next reboot. A Jetlink App (phone, tablet, Mac) or Jetson switches to it while parked, at its next connection; if the host lacks the model, the comma downloads it and sends it over the cable. A model chosen later in the App wins over this one.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "eGPU this boot", next: "Model", saved: "Saved. eGPU: reboot to apply. Jetlink host: switches while parked.",
  host_running: "Jetlink host running", host_preparing: "Jetlink host preparing", app_pick: "Sent to Jetlink host",
  app_pick_failed: "download or preparation failed; choose it again to retry",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 Nav and Springbock NOO v8 support navigation inputs. The v8 model requires Jetson; an App runs standard Springbock instead. eGPU does not support either Springbock model yet.",
  no_egpu: "no eGPU support",
  px_changes: "Training changes",
  px_summary: "Since V4.2.6 the model was retrained on more drives and driver takeovers, with corrected heading and takeover labels. Training again includes blinker and reverse predictions. Carrot does not show request alerts for these predictions. Steering and speed predictions may change. The model reads forward and side camera features together. Parallax steering can use highway lane centering assistance.",
  px_watch: "Watch for · The model may drift on highways and does not reliably stop for pedestrians.",
  v8_warning: "⚠ Caution", v8_confirm: "Experimental Jetson model. Steering and acceleration may change. Road performance is unverified. Select only while parked.",
  orin_label: "Jetson Orin USB · reconnect after parking", orin_default: "Existing connection",
  orin_trial: "trial", orin_pending: "waiting for reconnect",

};
const V8_ID = "springbock-noo-v8";
const PARALLAX_NAME = "Springbock + Parallax V4.2.12";
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
const ORIN_CHOICES = [
  ["default", null],
  ["n16", "N16 Nav", "01effc679eb46d6036ce0302673a87fe2dcfcc95a679daeeb929679e53c3647a"],
  ["n16-kr-v8", "N16 KR v8", "82c9330e32bee3909aff9bd34461c51c2b2b4f5434ec06721b2b3b6332a4392e"],
  ["n16-kr-v9", "N16 KR v9", "2cfe2d7873b56a2b7b53b594a9d14fe51afffccdedf6a63dc566c6a25c7f219a"],
  ["ls2-nav-v2-a0", "LS2 Nav v2 A0", "27760d1f4b506c4003d8e9a3b802b5c7eb755762c723b09056dbf0f9ad4cc9f7"],
];
const CINQUE_V2 = "09d080f36965bb2a0790500452bd328aa03c484d0222aa79d1ad9f021a522aec";

async function action(kind, model, host = null, egpu = false) {
  try {
    const response = await postJson("/api/egpu/model/library", { action: kind, model });
    renderLibrary(response.library, true, host, egpu);
    if (typeof showAppToast === "function") showAppToast(t(kind === "internal" ? "internal_saved" : "saved"));
    globalThis.CarrotEgpuModel?.refresh();
    return true;
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    return false;
  }
}
// NOO v8 and Springbock with Parallax run the same graph on a Jetson; this
// boot's model tells them apart.
function sharesV8Graph(library, sha) {
  return library?.effective !== V8_ID
    && library?.models?.some(model => model.id === V8_ID && model.jetson_sha256 === sha);
}
export function hostModelName(library, host) {
  const sha = String(host?.sha256 || "").toLowerCase();
  if (!/^[0-9a-f]{64}$/.test(sha)) return "";
  if (sharesV8Graph(library, sha)) return PARALLAX_NAME;
  return ORIN_CHOICES.find(([, , hash]) => hash === sha)?.[1]
    || library?.models?.find(model => model.jetson_sha256 === sha)?.name
    || (sha === CINQUE_V2 ? "Cinque v2" : sha.slice(0, 12));
}
function hostModel(library, host) {
  const name = hostModelName(library, host);
  if (!name) return "";
  const sha = host.sha256.toLowerCase();
  const known = library.models.find(model => model.jetson_sha256 === sha);
  const noo = ORIN_CHOICES.some(([, , hash]) => hash === sha) || known?.noo && !sharesV8Graph(library, sha);
  return noo || known ? `${name} · ${t(noo ? "noo" : "no_noo")}` : name;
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
  const preparing = progressText(host.preparation);
  return `${t(preparing ? "host_preparing" : "host_running")}: ${running}${preparing ? ` · ${preparing}` : ""}`;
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
  if (last.error) return `${running} · ${internalModelName(internal, last.selected)} ${t("internal_failed")} (${last.error})`;
  if (last.selected !== internal.selected) return `${running} · ${internalModelName(internal, internal.selected)} ${t("internal_pending")}`;
  return running;
}
export function renderLibrary(library, force = false, host = null, egpu = false) {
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
  root.querySelector("strong").textContent = (library.selected === V8_ID ? `${t("v8_warning")} · ` : "") + (selected?.name || library.selected);
  const card = document.getElementById("egpuModelCard");
  const internal = library.internal_model;
  const internalName = internalModelName(internal, internal?.selected);
  const failed = internal?.last?.error && internal.last.selected === internal.selected;
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent
    : `${t("internal")}: ${failed ? `CD210 · ${internalName} ${t("internal_failed_short")}` : internalName}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = library.reboot_required
    ? `${t("pending_apply")} · ${t("current")} ${effectiveName} · ${state}`
    : [state, amount, hostText].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, library.app_pick, library.orin_model, internal,
    host?.sha256, host?.state, host?.severity, host?.preparation, egpu, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  editor.replaceChildren();
  if (internal?.models?.length) {
    const internalLabel = text("label", t("internal"));
    const internalSelect = document.createElement("select");
    internalSelect.setAttribute("aria-label", t("internal"));
    for (const model of internal.models) {
      // A bundle that is not on the device cannot run; keep it visible but not selectable.
      const option = text("option", model.available === false ? `${model.name} (${t("internal_unavailable")})` : model.name);
      if (model.available === false && model.id !== internal.selected) option.disabled = true;
      option.value = model.id;
      internalSelect.append(option);
    }
    internalSelect.value = internal.selected;
    internalLabel.append(internalSelect);
    internalSelect.addEventListener("change", async () => {
      internalSelect.disabled = true;
      editor.dataset.busy = "1";
      const saved = await action("internal", internalSelect.value, null, egpu);
      delete editor.dataset.busy;
      if (!saved) renderLibrary(library, true, host, egpu);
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
  for (const model of library.models) {
    const option = text("option", [model.id === V8_ID && t("v8_warning"), model.name, t(model.noo ? "noo" : "no_noo"),
      model.host_only && t("no_egpu")].filter(Boolean).join(" · "));
    // An eGPU without a Jetlink host cannot run this model at all.
    if (model.host_only && egpu && !host && model.id !== library.selected) option.disabled = true;
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  select.addEventListener("change", async () => {
    if (select.value === V8_ID && library.selected !== V8_ID
        && !window.confirm(`${t("v8_warning")}\n\n${t("v8_confirm")}`)) {
      select.value = library.selected;
      return;
    }
    select.disabled = true;
    editor.dataset.busy = "1";
    const saved = await action("select", select.value, null, egpu);
    delete editor.dataset.busy;
    if (!saved) renderLibrary(library, true, host, egpu);
    select.disabled = false;
  });
  editor.append(label);
  const orinChoice = ORIN_CHOICES.find(([id]) => id === library.orin_model);
  if (orinChoice) {
    const orinLabel = text("label", t("orin_label"));
    const orin = document.createElement("select");
    for (const [id, name] of ORIN_CHOICES) {
      const trial = id === "n16-kr-v8" || id === "n16-kr-v9" || id === "ls2-nav-v2-a0";
      const option = text("option", id === "default" ? t("orin_default") : trial ? `${name} (${t("orin_trial")})` : name);
      option.value = id;
      orin.append(option);
    }
    orin.value = orinChoice[0];
    orin.addEventListener("change", async () => {
      orin.disabled = true;
      editor.dataset.busy = "1";
      const saved = await action("orin", orin.value, host, egpu);
      delete editor.dataset.busy;
      if (!saved) renderLibrary(library, true, host, egpu);
      orin.disabled = false;
    });
    orinLabel.append(orin);
    editor.append(orinLabel);
    const [, name, sha] = orinChoice;
    if (sha) {
      const connected = host?.state === "ready" && host.severity !== "error" && host.sha256 === sha;
      const pending = connected ? "" : ` · ${t("orin_pending")}`;
      editor.append(text("p", `${t("app_pick")}: ${name}${pending}`));
    }
  }
  if (hostText) editor.append(text("p", hostText));
  const picked = library.models.find(m => m.id === library.app_pick?.model);
  if (picked && !orinChoice?.[2]) editor.append(text("p", `${t("app_pick")}: ${picked.name}${library.app_pick.failed ? ` · ${t("app_pick_failed")}` : ""}`));
  editor.append(text("p", t("shared")));
  if ([library.selected, library.effective].some(id => id === V8_ID || id === "springbock")) {
    const details = document.createElement("details");
    details.append(text("summary", `Jetson Parallax V4.2.12 · 87cc950f9617 · ${t("px_changes")}`), text("p", t("px_summary")));
    editor.append(details, text("p", t("px_watch")));
  }
  if (library.selected === V8_ID || library.effective === V8_ID) {
    const warning = text("p", `${t("v8_warning")} · ${t("v8_confirm")}`);
    warning.setAttribute("role", "note");
    editor.append(warning);
  }
  if (library.reboot_required) editor.append(text("p", t("saved")));
}
