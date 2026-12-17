(function () {
  const CARROT_VISION_PHASE = Object.freeze({
    UNAVAILABLE: "unavailable",
    INACTIVE: "inactive",
    STARTING: "starting",
    RTC_CONNECTING: "rtc-connecting",
    TRACK_WAITING: "track-waiting",
    FIRST_FRAME_WAITING: "first-frame-waiting",
    READY: "ready",
    RECOVERING: "recovering",
    BUSY: "busy",
    FAILED: "failed",
  });
  const CARROT_VISION_PHASE_SET = new Set(Object.values(CARROT_VISION_PHASE));
  // Control state = the 5 states code actually reasons about. Display phases
  // above are kept purely as display labels (they drive the status/detail
  // text); each phase maps onto exactly one control state. Consumers should
  // branch on controlState (live / connecting / reconnecting / blocked / idle), not on a
  // specific phase value.
  const CARROT_VISION_CONTROL = Object.freeze({
    IDLE: "idle",
    CONNECTING: "connecting",
    LIVE: "live",
    RECONNECTING: "reconnecting",
    BLOCKED: "blocked",
  });
  const PHASE_TO_CONTROL = Object.freeze({
    [CARROT_VISION_PHASE.UNAVAILABLE]: CARROT_VISION_CONTROL.IDLE,
    [CARROT_VISION_PHASE.INACTIVE]: CARROT_VISION_CONTROL.IDLE,
    [CARROT_VISION_PHASE.FAILED]: CARROT_VISION_CONTROL.IDLE,
    [CARROT_VISION_PHASE.STARTING]: CARROT_VISION_CONTROL.CONNECTING,
    [CARROT_VISION_PHASE.RTC_CONNECTING]: CARROT_VISION_CONTROL.CONNECTING,
    [CARROT_VISION_PHASE.TRACK_WAITING]: CARROT_VISION_CONTROL.CONNECTING,
    [CARROT_VISION_PHASE.FIRST_FRAME_WAITING]: CARROT_VISION_CONTROL.CONNECTING,
    [CARROT_VISION_PHASE.READY]: CARROT_VISION_CONTROL.LIVE,
    [CARROT_VISION_PHASE.RECOVERING]: CARROT_VISION_CONTROL.RECONNECTING,
    [CARROT_VISION_PHASE.BUSY]: CARROT_VISION_CONTROL.BLOCKED,
  });
  function controlStateForPhase(phase) {
    return PHASE_TO_CONTROL[phase] || CARROT_VISION_CONTROL.IDLE;
  }
  const CAMERA_STORAGE_KEY = "carrot_vision_camera";
  const ROAD_CAMERA = "road";
  const WIDE_CAMERA = "wideRoad";
  const DRIVER_CAMERA = "driver";
  const normalizeCamera = (camera) => (
    camera === ROAD_CAMERA || camera === WIDE_CAMERA || camera === DRIVER_CAMERA ? camera : null
  );
  let cameraOverride = null;
  let defaultCamera = ROAD_CAMERA;
  let cameraSwitchPending = false;
  let roadFallback = false;
  try { cameraOverride = normalizeCamera(window.localStorage.getItem(CAMERA_STORAGE_KEY)); } catch {}

  const CARROT_VISION_STATE = {
    camera: cameraOverride || defaultCamera,
    presentedCamera: ROAD_CAMERA,
    active: false,
    available: false,
    phase: CARROT_VISION_PHASE.UNAVAILABLE,
    controlState: CARROT_VISION_CONTROL.IDLE,
    statusText: "",
    detailText: "",
    disabledMessage: getUIText("vision_unavailable_hint", "Enable Carrot Vision in settings."),
    reason: "init",
    updatedAtMs: Date.now(),
    rtc: {
      state: "idle",
      pcLabel: "none",
      trackSeen: false,
      liveTrack: false,
      pending: false,
    },
    raw: {
      hud: "idle",
      overlay: "idle",
    },
    ownership: {
      blocked: false,
      code: "",
    },
    environment: {
      carrotVisionEnabled: null,
      clusterHud: null,
      isOffroad: null,
      isOnroad: null,
      testActive: false,
      testStatus: "stopped",
      testError: "",
    },
  };

  function emitCameraChange(cameraChanged) {
    window.dispatchEvent(new CustomEvent("carrot:visioncamerachange", { detail: { cameraChanged } }));
    requestVisionRender({ reason: "vision camera" });
  }

  function syncSelectedCamera() {
    const camera = cameraOverride || defaultCamera;
    const changed = CARROT_VISION_STATE.camera !== camera;
    CARROT_VISION_STATE.camera = camera;
    if (changed) cameraSwitchPending = true;
    emitCameraChange(changed);
  }

  window.CarrotVisionCamera = Object.freeze({
    override: () => roadFallback ? ROAD_CAMERA : cameraOverride,
    selected: () => CARROT_VISION_STATE.camera,
    presented: () => CARROT_VISION_STATE.presentedCamera,
    setDefault(value) {
      const camera = (value === 1 || value === "1")
        ? WIDE_CAMERA
        : (value === 2 || value === "2")
          ? DRIVER_CAMERA
          : ROAD_CAMERA;
      if (defaultCamera === camera) return;
      defaultCamera = camera;
      if (!cameraOverride) {
        roadFallback = false;
        syncSelectedCamera();
      }
    },
    select(value) {
      const camera = normalizeCamera(value);
      if (cameraOverride === camera && !roadFallback) return;
      roadFallback = false;
      cameraOverride = camera;
      try {
        if (camera) window.localStorage.setItem(CAMERA_STORAGE_KEY, camera);
        else window.localStorage.removeItem(CAMERA_STORAGE_KEY);
      } catch {}
      syncSelectedCamera();
    },
    // The accepted peer or the recovery timer already owns this transition.
    // Keep the saved preference intact and allow an explicit retry.
    fallbackToRoad(expected) {
      if (expected === ROAD_CAMERA || CARROT_VISION_STATE.camera !== expected) return;
      roadFallback = true;
      CARROT_VISION_STATE.camera = ROAD_CAMERA;
      cameraSwitchPending = true;
      emitCameraChange(false);
    },
    notePresented(camera) {
      if (camera !== CARROT_VISION_STATE.camera) return;
      if (!cameraSwitchPending && camera === CARROT_VISION_STATE.presentedCamera) return;
      cameraSwitchPending = false;
      CARROT_VISION_STATE.presentedCamera = camera;
      emitCameraChange(false);
    },
    canProjectRoad(replay = false) {
      return replay || (CARROT_VISION_STATE.camera === ROAD_CAMERA && !cameraSwitchPending);
    },
  });

  function isCarrotVisionActive() {
    return Boolean(CARROT_VISION_STATE.active);
  }

  function getCarrotVisionControlState() {
    return CARROT_VISION_STATE.controlState || CARROT_VISION_CONTROL.IDLE;
  }

  function isCarrotVisionLive() {
    return getCarrotVisionControlState() === CARROT_VISION_CONTROL.LIVE;
  }

  function syncLegacyCarrotVisionFlags() {
    window.CARROT_VISION_ACTIVE = Boolean(CARROT_VISION_STATE.active);
    window.CARROT_VISION_AVAILABLE = Boolean(CARROT_VISION_STATE.available);
    window.CARROT_VISION_DISABLED_MESSAGE = CARROT_VISION_STATE.disabledMessage || "";
  }

  function getCarrotVisionPhaseStatusText(phase) {
    const environment = CARROT_VISION_STATE.environment || {};
    if (environment.testStatus === "error" && environment.testError) {
      return getUIText("vision_test_failed_title", "Camera check stopped");
    }
    if (CARROT_VISION_STATE.active && environment.isOffroad === true && !environment.testActive) {
      if (environment.testStatus === "starting") {
        return getUIText("vision_test_starting_title", "Preparing camera check");
      }
      return getUIText("vision_parked_title", "Vehicle is parked");
    }
    switch (phase) {
      case CARROT_VISION_PHASE.UNAVAILABLE:
        return CARROT_VISION_STATE.disabledMessage || getUIText("vision_unavailable_hint", "Enable Carrot Vision in settings.");
      case CARROT_VISION_PHASE.INACTIVE:
        return getUIText("start_vision_hint", "Tap the start button to enable drive vision.");
      case CARROT_VISION_PHASE.STARTING:
      case CARROT_VISION_PHASE.RTC_CONNECTING:
        return getUIText("connecting", "Connecting...");
      case CARROT_VISION_PHASE.TRACK_WAITING:
        return getUIText("connected_waiting_track", "Connected, waiting track...");
      case CARROT_VISION_PHASE.FIRST_FRAME_WAITING:
        return getUIText("waiting_road_stream", "Waiting road camera stream...");
      case CARROT_VISION_PHASE.READY:
        return getUIText("connected", "Connected");
      case CARROT_VISION_PHASE.RECOVERING:
        return getUIText("reconnecting", "Reconnecting...");
      case CARROT_VISION_PHASE.BUSY:
        return getUIText("vision_stream_busy", "Carrot Vision is active on another device.");
      case CARROT_VISION_PHASE.FAILED:
        return getUIText("carrot_vision_enabled_check_failed", "Could not check the Carrot Vision setting.");
      default:
        return "";
    }
  }

  function getCarrotVisionPhaseDetailText(phase) {
    const environment = CARROT_VISION_STATE.environment || {};
    if (environment.testStatus === "error" && environment.testError) {
      return getUIText("vision_test_failed_detail", "Check the camera test log and try again.");
    }
    if (CARROT_VISION_STATE.active && environment.isOffroad === true && !environment.testActive) {
      if (environment.testStatus === "starting") {
        return getUIText("vision_step_starting", "Preparing the device camera.");
      }
      return getUIText("vision_parked_detail", "The camera will connect automatically when driving starts.");
    }
    switch (phase) {
      case CARROT_VISION_PHASE.UNAVAILABLE:
        return getUIText("vision_step_unavailable", "Enable Carrot Vision in settings.");
      case CARROT_VISION_PHASE.INACTIVE:
        return getUIText("vision_step_inactive", "Ready to start.");
      case CARROT_VISION_PHASE.STARTING:
        return getUIText("vision_step_starting", "Preparing camera and overlay streams.");
      case CARROT_VISION_PHASE.RTC_CONNECTING:
        return getUIText("vision_step_rtc_connecting", "Opening road camera WebRTC stream.");
      case CARROT_VISION_PHASE.TRACK_WAITING:
        return getUIText("vision_step_track_waiting", "Stream connected. Waiting for video track.");
      case CARROT_VISION_PHASE.FIRST_FRAME_WAITING:
        return getUIText("vision_step_first_frame", "Video track received. Waiting for first frame.");
      case CARROT_VISION_PHASE.READY:
        return getUIText("vision_step_ready", "Camera and overlay are live.");
      case CARROT_VISION_PHASE.RECOVERING:
        return getUIText("vision_step_recovering", "Refreshing the stream connection.");
      case CARROT_VISION_PHASE.BUSY:
        return "";
      case CARROT_VISION_PHASE.FAILED:
        return getUIText("vision_step_failed", "Connection check failed. Retrying when available.");
      default:
        return "";
    }
  }

  function publishCarrotVisionState(detail = {}) {
    syncLegacyCarrotVisionFlags();
    window.CarrotVisionState = CARROT_VISION_STATE;
    window.dispatchEvent(new CustomEvent("carrot:visionstatechange", {
      detail: {
        state: CARROT_VISION_STATE,
        ...detail,
      },
    }));
  }

  function setCarrotVisionState(patch = {}, detail = {}) {
    const next = { ...patch };
    if (next.rtc == null) delete next.rtc;
    if (next.raw == null) delete next.raw;
    if (next.ownership == null) delete next.ownership;
    if (next.environment == null) delete next.environment;
    if (next.rtc && typeof next.rtc === "object") {
      Object.assign(CARROT_VISION_STATE.rtc, next.rtc);
      delete next.rtc;
    }
    if (next.raw && typeof next.raw === "object") {
      Object.assign(CARROT_VISION_STATE.raw, next.raw);
      delete next.raw;
    }
    if (next.ownership && typeof next.ownership === "object") {
      Object.assign(CARROT_VISION_STATE.ownership, next.ownership);
      delete next.ownership;
    }
    if (next.environment && typeof next.environment === "object") {
      Object.assign(CARROT_VISION_STATE.environment, next.environment);
      delete next.environment;
    }
    Object.assign(CARROT_VISION_STATE, next);
    CARROT_VISION_STATE.active = Boolean(CARROT_VISION_STATE.active);
    CARROT_VISION_STATE.available = Boolean(CARROT_VISION_STATE.available);
    CARROT_VISION_STATE.updatedAtMs = Date.now();
    if (detail.silent) {
      syncLegacyCarrotVisionFlags();
      window.CarrotVisionState = CARROT_VISION_STATE;
      return;
    }
    publishCarrotVisionState(detail);
  }

  function setRtcStatus(statusText) {
    if (typeof window.rtcStatusSet === "function") {
      window.rtcStatusSet(statusText);
    }
  }

  function requestVisionRender(detail = {}) {
    if (typeof window.requestCarrotVisionRender === "function") {
      window.requestCarrotVisionRender(detail);
    }
  }

  function emitVisionChange(active) {
    if (typeof window.emitCarrotVisionChange === "function") {
      window.emitCarrotVisionChange(active);
    } else {
      window.dispatchEvent(new CustomEvent("carrot:visionchange", { detail: { active: Boolean(active) } }));
    }
  }

  function setCarrotVisionPhase(phase, detail = {}) {
    const nextPhase = CARROT_VISION_PHASE_SET.has(phase) ? phase : CARROT_VISION_PHASE.FAILED;
    const statusText = Object.prototype.hasOwnProperty.call(detail, "statusText")
      ? String(detail.statusText || "")
      : getCarrotVisionPhaseStatusText(nextPhase);
    const detailText = Object.prototype.hasOwnProperty.call(detail, "detailText")
      ? String(detail.detailText || "")
      : getCarrotVisionPhaseDetailText(nextPhase);
    const nextReason = detail.reason || nextPhase;
    if (
      CARROT_VISION_STATE.phase === nextPhase &&
      CARROT_VISION_STATE.statusText === statusText &&
      CARROT_VISION_STATE.detailText === detailText &&
      CARROT_VISION_STATE.reason === nextReason &&
      detail.rtc == null &&
      detail.raw == null
    ) {
      if (detail.updateRtcStatus !== false && statusText) setRtcStatus(statusText);
      return;
    }
    setCarrotVisionState({
      phase: nextPhase,
      controlState: controlStateForPhase(nextPhase),
      statusText,
      detailText,
      reason: nextReason,
      rtc: detail.rtc || undefined,
      raw: detail.raw || undefined,
    }, { phase: nextPhase, reason: nextReason, silent: detail.silent });
    if (detail.updateRtcStatus !== false && statusText) setRtcStatus(statusText);
    if (detail.render !== false) requestVisionRender({ phase: nextPhase });
  }

  function setCarrotVisionAvailable(available, detail = {}) {
    const nextAvailable = Boolean(available);
    const wasActive = CARROT_VISION_STATE.active;
    const disabledMessage = nextAvailable ? "" : (detail.disabledMessage || getUIText("vision_unavailable_hint", "Enable Carrot Vision in settings."));
    const nextPhase = detail.phase || (nextAvailable
      ? (CARROT_VISION_STATE.active ? CARROT_VISION_STATE.phase : CARROT_VISION_PHASE.INACTIVE)
      : CARROT_VISION_PHASE.UNAVAILABLE);
    setCarrotVisionState({
      available: nextAvailable,
      active: nextAvailable ? CARROT_VISION_STATE.active : false,
      disabledMessage,
    }, { reason: detail.reason || "availability" });
    setCarrotVisionPhase(nextPhase, {
      reason: detail.reason || "availability",
      statusText: detail.statusText,
      detailText: detail.detailText,
      updateRtcStatus: detail.updateRtcStatus,
      render: detail.render,
    });
    if (wasActive && !CARROT_VISION_STATE.active) emitVisionChange(false);
  }

  function setCarrotVisionActive(active, detail = {}) {
    const nextActive = Boolean(active);
    const nextPhase = detail.phase || (nextActive
      ? CARROT_VISION_PHASE.STARTING
      : (CARROT_VISION_STATE.available ? CARROT_VISION_PHASE.INACTIVE : CARROT_VISION_PHASE.UNAVAILABLE));
    const changed = CARROT_VISION_STATE.active !== nextActive;
    setCarrotVisionState({
      active: nextActive,
    }, { reason: detail.reason || "active" });
    setCarrotVisionPhase(nextPhase, {
      reason: detail.reason || "active",
      statusText: detail.statusText,
      detailText: detail.detailText,
      updateRtcStatus: detail.updateRtcStatus,
      render: detail.render,
    });
    if (changed) emitVisionChange(nextActive);
  }

  function relocalizeCarrotVisionState() {
    const phase = CARROT_VISION_STATE.phase || CARROT_VISION_PHASE.UNAVAILABLE;
    const disabledMessage = CARROT_VISION_STATE.available
      ? ""
      : getUIText("vision_unavailable_hint", "Enable Carrot Vision in settings.");
    if (disabledMessage) CARROT_VISION_STATE.disabledMessage = disabledMessage;
    setCarrotVisionState({
      statusText: getCarrotVisionPhaseStatusText(phase),
      detailText: getCarrotVisionPhaseDetailText(phase),
      disabledMessage: CARROT_VISION_STATE.disabledMessage,
    }, { reason: "language" });
    if (CARROT_VISION_STATE.statusText) setRtcStatus(CARROT_VISION_STATE.statusText);
    requestVisionRender({ phase });
  }

  window.CarrotVisionPhase = CARROT_VISION_PHASE;
  window.CarrotVisionControl = CARROT_VISION_CONTROL;
  window.getCarrotVisionControlState = getCarrotVisionControlState;
  window.isCarrotVisionLive = isCarrotVisionLive;
  window.CarrotVisionState = CARROT_VISION_STATE;
  window.CarrotVisionSetPhase = setCarrotVisionPhase;
  window.CarrotVisionSetState = setCarrotVisionState;
  window.CarrotVisionSetAvailable = setCarrotVisionAvailable;
  window.CarrotVisionSetActive = setCarrotVisionActive;
  window.CarrotVisionRelocalize = relocalizeCarrotVisionState;
  window.isCarrotVisionActive = isCarrotVisionActive;

  syncLegacyCarrotVisionFlags();
  window.addEventListener("carrot:languagechange", relocalizeCarrotVisionState);
})();
