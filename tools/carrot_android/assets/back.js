// Return true when a foreground control consumed Back. Leave the page router
// and its same-URL history untouched in that case.
((hasPrevious) => {
  const visible = selector => Array.from(document.querySelectorAll(selector))
    .find(el => !el.hidden && el.getClientRects().length);
  const dialog = document.activeElement && document.activeElement.closest("dialog[open]")
    || visible("dialog[open]");

  // Bluetooth moves the shared confirmation into its modal. Let the shared
  // controller cancel first, including its own history and progress handling.
  const shared = visible("#appDialog");
  if (shared && (!dialog || dialog.contains(shared))) {
    if (hasPrevious && history.state && history.state.appDialog) return false;
    const backdrop = shared.querySelector("#appDialogBackdrop");
    if (backdrop) backdrop.click();
    return true;
  }
  if (dialog) {
    // Preserve cancel vetoes, focus restoration and close-event cleanup.
    if (typeof dialog.requestClose === "function") dialog.requestClose();
    else if (dialog.dispatchEvent(new Event("cancel", {cancelable: true})) && dialog.open) {
      if (typeof dialog.close === "function") dialog.close();
      else dialog.removeAttribute("open");
    }
    return true;
  }
  if (document.fullscreenElement && document.exitFullscreen) {
    document.exitFullscreen();
    return true;
  }
  // Only use the web UI's explicit previous/close controls. A global Escape
  // can reach multiple independent listeners and close more than one layer.
  for (const selector of [
    "#appCarPicker:not([hidden]) #appCarPickerClose",
    "#appBranchPicker:not([hidden]) #appBranchPickerClose",
    ".device-info-modal [data-device-info-close]",
    ".training-guide-modal [data-training-prev]:enabled",
    ".training-guide-modal [data-training-close]",
    ".dashcam-player-overlay .dashcam-player-close",
    "#introDeck:not([hidden]) .intro-back",
    "#introDeck:not([hidden]) .intro-close",
    '.setting-profile-menu__button[aria-expanded="true"]',
    '#settingFabMenu.is-open #btnSettingSearch[aria-expanded="true"]',
    '#btnSysCmdInfo[aria-expanded="true"]',
    "#pageTools.tools-log-expanded .tools-console-dock[data-tools-log-dismiss-bound='1']",
    "#carrotRtcPerfSummary:not([hidden]) #carrotRtcPerfCloseBtn",
    "#carrotReplayControls:not([hidden]) #btnCarrotReplayClose"
  ]) {
    const control = visible(selector);
    if (control) { control.click(); return true; }
  }
  return false;
})
