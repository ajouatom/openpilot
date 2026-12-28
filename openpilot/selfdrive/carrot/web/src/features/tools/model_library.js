"use strict";
const EN = {
  status_pending: "Selection saved. Checking status again.",
  title: "Driving models", internal: "Internal model", external: "External model",
  internal_help: "Used without an external GPU or when it disconnects. Restart comma to apply. Scarab and K-model Nav compile on first use.",
  internal_saved: "Saved. Restart comma to apply.", failed: "Internal model failed to start. Using CD210.",
  help: "One choice for eGPU and Jetson. Choosing saves the next-boot selection. Reboot comma and Jetson while parked with ignition off and internet available. First use downloads files; Jetson also prepares its engine.",
  change: "Change model", close: "Close", pending_apply: "Apply after restart",
  current: "This boot", next: "Next boot", saved: "Saved. Reboot comma and Jetson to apply.",
  noo: "NOO supported", no_noo: "NOO not supported", shared: "N16 Nav, K-model Nav and Springbock NOO v8 support navigation inputs. The v8 model requires Jetson. An eGPU uses standard Springbock.",
  px_changes: "Training changes",
  px_summary: "Training included 966 additional simulator drives across speeds and turn directions. Extra wide and cabin window inputs are for the optional shadow comparison only. Carrot runs Parallax without a map. NOO v8 keeps its separate route input. Steering and speed predictions may change.",
  px_watch: "Watch for · The model may change lanes or turn unexpectedly and may take an exit from the wrong lane. It may start early at red lights, miss U-turns and fail to stop for pedestrians.",
  v8_warning: "⚠ Caution", v8_confirm: "Experimental Jetson model. Steering and acceleration may change. Road performance is unverified. Select only while parked.",

};
const V8_ID = "springbock-noo-v8";
function t(key) { return typeof getUIText === "function" ? getUIText(`model_library_${key}`, EN[key]) : EN[key]; }
function text(tag, value) { const e = document.createElement(tag); e.textContent = value; return e; }
async function action(kind, model) {
  try {
    const response = await postJson("/api/egpu/model/library", { action: kind, model });
    if (!response.status_pending) renderLibrary(response.library, true);
    const message = response.status_pending ? "status_pending" : (kind === "select" ? "saved" : "internal_saved");
    if (typeof showAppToast === "function") showAppToast(t(message));
    globalThis.CarrotEgpuModel?.refresh();
    return true;
  } catch (error) {
    if (typeof showAppToast === "function") showAppToast(error?.message || String(error), { tone: "error" });
    return false;
  }
}
export function renderLibrary(library, force = false) {
  if (!library?.models) return;
  const root = document.getElementById("externalModelLibrary");
  if (!root) return;
  root.hidden = false;
  const dialog = document.getElementById("modelLibraryDialog");
  const editor = document.getElementById("modelLibraryEditor");
  // Keep the submitted choice stable until its response arrives.
  if (!force && (editor.dataset.saving || editor.querySelector("select")?.disabled)) return;
  const effective = library.models.find(m => m.id === library.effective);
  const selected = library.models.find(m => m.id === library.selected);
  const effectiveName = effective?.name || library.effective_name || library.effective;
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
  root.querySelector("strong").textContent = (library.selected === V8_ID ? t("v8_warning") + " · " : "") + (selected?.name || library.selected);
  const card = document.getElementById("egpuModelCard");
  const state = card && !card.hidden ? document.getElementById("egpuModelState").textContent : "";
  const internal = library.internal_models;
  const current = library.internal || "CD210";
  const next = internal?.[library.internal_selected];
  const local = `${t("internal")} ${current}${next && next !== current ? " → " + next : ""}`;
  const amount = card && !card.hidden ? document.getElementById("egpuModelAmount").textContent : "";
  root.querySelector("p").textContent = [internal || !state ? local : "", library.internal_failed && t("failed"),
    library.reboot_required && `${t("pending_apply")} · ${t("current")} ${effectiveName}`, state, amount].filter(Boolean).join(" · ");
  root.dataset.state = card?.dataset.state || "";
  root.querySelector("button").textContent = t("change");
  document.getElementById("modelLibraryTitle").textContent = t("title");
  document.getElementById("btnCloseModelLibrary").textContent = t("close");
  const signature = JSON.stringify([library.models, library.selected, library.effective,
    library.effective_name, library.effective_noo, library.reboot_required, internal, library.internal_noo, current, next, library.internal_failed, t("title")]);
  if (!force && editor.dataset.signature === signature) return;
  editor.dataset.signature = signature;
  editor.replaceChildren(text("strong", t("external")), text("p", t("help")));
  editor.append(text("p", `${t("current")} ${effectiveName} · ${t((effective?.noo ?? library.effective_noo) ? "noo" : "no_noo")}`));
  const label = text("label", t("next"));
  const select = document.createElement("select");
  select.setAttribute("aria-label", t("next"));
  for (const model of library.models) {
    const option = text("option", `${model.id === V8_ID ? t("v8_warning") + " · " : ""}${model.name} · ${t(model.noo ? "noo" : "no_noo")}`);
    option.value = model.id;
    select.append(option);
  }
  select.value = library.selected;
  label.append(select);
  const controls = [select];
  function save(control, kind) {
    control.addEventListener("change", async () => {
      if (kind === "select" && control.value === V8_ID && library.selected !== V8_ID &&
          !window.confirm(t("v8_warning") + "\n\n" + t("v8_confirm"))) {
        control.value = library.selected;
        return;
      }
      editor.dataset.saving = "1";
      for (const item of controls) item.disabled = true;
      try {
        if (!await action(kind, control.value)) renderLibrary(library, true);
      } finally {
        delete editor.dataset.saving;
        for (const item of controls) item.disabled = false;
      }
    });
  }
  save(select, "select");
  editor.append(label, text("p", t("shared")));
  if ([library.selected, library.effective].some(id => id === V8_ID || id === "springbock")) {
    const card = document.createElement("details");
    card.append(text("summary", "Jetson Parallax V4.4.3 · cc6e7c999612 · " + t("px_changes")),
      text("p", t("px_summary")));
    editor.append(card, text("p", t("px_watch")));
  }
  if (library.selected === V8_ID || library.effective === V8_ID) {
    const warning = text("p", t("v8_warning") + " · " + t("v8_confirm"));
    warning.setAttribute("role", "note");
    editor.append(warning);
  }
  if (library.reboot_required) editor.append(text("p", t("saved")));
  if (!internal) return;
  const internalLabel = text("label", t("internal"));
  const choice = document.createElement("select");
  choice.setAttribute("aria-label", t("internal"));
  for (const [id, name] of Object.entries(internal)) {
    const option = text("option", library.internal_noo?.includes(id) ? `${name} · ${t("noo")}` : name);
    option.value = id;
    choice.append(option);
  }
  choice.value = library.internal_selected;
  controls.push(choice);
  save(choice, "select_internal");
  internalLabel.append(choice);
  editor.append(internalLabel, text("p", `${t("current")} ${current} · ${t("internal_help")}`));
  if (library.internal_failed) editor.append(text("p", t("failed")));
  else if (next !== current) editor.append(text("p", t("internal_saved")));
}
