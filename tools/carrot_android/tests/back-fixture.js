// Load real controls and markup, without starting the vehicle connection or router.
(async () => {
  const source = new DOMParser().parseFromString(await (await fetch("/index.html")).text(), "text/html");
  for (const id of ["externalModelLibrary", "modelLibraryDialog", "btnToolsBluetooth", "btnToolsObdDiag",
                    "appDialog", "appBranchPicker", "appCarPicker"]) {
    document.body.append(source.getElementById(id).cloneNode(true));
  }
  window.writes = 0;
  window.postJson = () => { writes++; throw Error("Unexpected write"); };
  window.getUIText = (_, fallback) => fallback;
  window.escapeHtml = String;
  window.curCarLabelCar = null;
  window.CARS = {makers: {Demo: ["Demo One"]}};
  window.TRAINING_STEP_COUNT = 3;
  const {renderLibrary} = await import("/src/features/tools/model_library.js");
  renderLibrary({models: [{id: "demo", name: "Demo"}], selected: "demo", effective: "demo"});
  const {createDialogController} = await import("/src/ui/components/dialog/dialog.js");
  const controller = createDialogController();
  window.syncModalBodyLock = controller.syncModalBodyLock;
  window.confirmInBluetooth = async () => {
    document.querySelector(".carrot-bt-dialog[open]").append(appDialog);
    window.confirmed = await controller.appConfirm("Continue?");
    document.body.append(appDialog);
  };
  await import("/src/features/tools/bluetooth.js");
  CarrotBluetooth.init();
  await import("/js/pages/obd_diag.js");
  const {createSettingContextPanel} = await import("/src/features/settings/context_panel.js");
  const panel = createSettingContextPanel();
  document.body.append(panel.root);
  panel.activate("history");
  panel.setHistoryContent(document.createElement("div"), document.createElement("div"), {count: 10});
  window.openDownload = (await import("/src/features/logs/dashcam_download.js")).openDashcamDownload;
  // Check the remaining selectors with the real markup and local-only click
  // listeners. Do not start a live stream, replay, or console session.
  window.showControl = (containerId, buttonSelector) => {
    const container = source.getElementById(containerId).cloneNode(true);
    container.hidden = false;
    container.style.display = "block";
    if (containerId === "settingFabMenu") container.classList.add("is-open");
    const button = container.querySelector(buttonSelector);
    if (buttonSelector === ".tools-console-dock") {
      container.classList.add("tools-log-expanded");
      button.dataset.toolsLogDismissBound = "1";
    } else button.setAttribute("aria-expanded", "true");
    button.onclick = () => container.remove();
    document.body.append(container);
  };
  for (const name of ["car", "branch", "setting_device_actions"]) {
    await new Promise((resolve, reject) => {
      const script = document.createElement("script");
      script.onload = resolve;
      script.onerror = reject;
      script.src = "/js/pages/" + name + ".js";
      document.head.append(script);
    });
  }
  window.ready = true;
})().catch(error => { window.fixtureError = String(error) + error.stack; });
