import {
  createTeslaWorldViewRenderer,
  extractTeslaHudModel,
} from "./renderer.js";

const runtimeSingletons = new WeakMap();
const FRAME_INTERVAL_MS = 33; // ~30 fps smooth tablet HUD without stressing browser main thread

function detectLang(target) {
  const raw = String(
    target.CURRENT_LANG
      || target.localStorage?.getItem?.("carrot_lang")
      || target.document?.documentElement?.lang
      || "ko",
  ).toLowerCase();
  if (raw.startsWith("en")) return "en";
  if (raw.startsWith("zh")) return "zh";
  return "ko";
}

function detectIsMetric(target, providerSnapshot) {
  const paramMetric = providerSnapshot?.liveRuntime?.params?.IsMetric;
  if (paramMetric !== undefined && paramMetric !== null) {
    return String(paramMetric) !== "0" && paramMetric !== false;
  }
  if (typeof target.IS_METRIC === "boolean") return target.IS_METRIC;
  return true;
}

function createDom(documentRoot, target) {
  const root = documentRoot.createElement("section");
  root.className = "tesla-wv";
  root.dataset.controlsVisible = "false";

  const canvas = documentRoot.createElement("canvas");
  canvas.className = "tesla-wv__canvas";
  canvas.setAttribute("aria-label", "Tesla WorldView HUD");

  const controls = documentRoot.createElement("div");
  controls.className = "tesla-wv__controls";

  const fsBtn = documentRoot.createElement("button");
  fsBtn.type = "button";
  fsBtn.className = "tesla-wv__btn";
  fsBtn.setAttribute("aria-pressed", "false");
  fsBtn.textContent = typeof target.getUIText === "function"
    ? target.getUIText("web_tesla_wv_fullscreen", "전체화면")
    : "전체화면";

  controls.appendChild(fsBtn);
  root.appendChild(canvas);
  root.appendChild(controls);
  return Object.freeze({ root, canvas, controls, fsBtn });
}

export function createTeslaWorldViewRuntime(options = {}) {
  const target = options.target || globalThis;
  const documentRoot = options.document || target.document;
  if (!documentRoot?.createElement) return null;

  const dom = options.dom || createDom(documentRoot, target);
  const renderer = options.renderer || createTeslaWorldViewRenderer({ canvas: dom.canvas, target });
  if (!renderer) return null;

  let active = false;
  let destroyed = false;
  let source = "live";
  let dataLease = null;
  let providerUnsub = null;
  let rafId = null;
  let lastRenderMs = 0;
  let lastSnapshot = null;
  let hideControlsTimer = null;
  let resizeObserver = null;

  const raf = options.requestAnimationFrame || target.requestAnimationFrame?.bind(target);
  const caf = options.cancelAnimationFrame || target.cancelAnimationFrame?.bind(target);
  const nowFn = () => Number(target.performance?.now?.() ?? Date.now());

  function showControlsTemporarily() {
    dom.root.dataset.controlsVisible = "true";
    if (hideControlsTimer != null) target.clearTimeout?.(hideControlsTimer);
    hideControlsTimer = target.setTimeout?.(() => {
      dom.root.dataset.controlsVisible = "false";
      hideControlsTimer = null;
    }, 3200);
  }

  function toggleFullscreen() {
    const fsElem = documentRoot.fullscreenElement || documentRoot.webkitFullscreenElement;
    if (fsElem) {
      (documentRoot.exitFullscreen || documentRoot.webkitExitFullscreen)?.call(documentRoot);
      dom.fsBtn.setAttribute("aria-pressed", "false");
    } else if (typeof dom.root.requestFullscreen === "function") {
      dom.root.requestFullscreen().catch(() => {});
      dom.fsBtn.setAttribute("aria-pressed", "true");
    } else if (typeof dom.root.webkitRequestFullscreen === "function") {
      dom.root.webkitRequestFullscreen();
      dom.fsBtn.setAttribute("aria-pressed", "true");
    }
  }

  const onCanvasClick = () => showControlsTemporarily();
  const onFsClick = (e) => {
    e.stopPropagation();
    toggleFullscreen();
  };
  dom.canvas.addEventListener?.("click", onCanvasClick);
  dom.fsBtn.addEventListener?.("click", onFsClick);

  function readProviderSnapshot() {
    const provider = options.provider || target.CarrotDriveLiveStateProvider;
    if (provider && typeof provider.snapshot === "function") {
      return provider.snapshot();
    }
    return lastSnapshot || {
      hudState: target.CarrotHudState || {},
      overlayState: target.CarrotOverlayState || {},
      liveServices: {},
    };
  }

  function drawFrame(force = false) {
    if (destroyed || !active) return;
    if (documentRoot.hidden && !force) return;
    const now = nowFn();
    if (!force && now - lastRenderMs < FRAME_INTERVAL_MS) return;
    lastRenderMs = now;
    const snap = readProviderSnapshot();
    const model = extractTeslaHudModel(snap, {
      isMetric: detectIsMetric(target, snap),
      lang: detectLang(target),
    });
    renderer.render(model, now);
  }

  function scheduleLoop() {
    if (destroyed || !active || rafId != null || typeof raf !== "function") return;
    const tick = () => {
      rafId = null;
      if (destroyed || !active) return;
      drawFrame(false);
      rafId = raf(tick);
    };
    rafId = raf(tick);
  }

  function stopLoop() {
    if (rafId != null && typeof caf === "function") caf(rafId);
    rafId = null;
  }

  function releaseSource() {
    if (typeof providerUnsub === "function") {
      providerUnsub();
      providerUnsub = null;
    }
    if (dataLease && typeof dataLease.release === "function") {
      dataLease.release();
      dataLease = null;
    }
  }

  function acquireSource() {
    releaseSource();
    const activity = options.activity || target.CarrotDriveDataActivity;
    if (activity && typeof activity.acquire === "function") {
      dataLease = activity.acquire({
        owner: "tesla_worldview",
        hud: true,
        overlay: true,
        tracks: true,
        ar: true,
      });
    }
    const provider = options.provider || target.CarrotDriveLiveStateProvider;
    if (provider && typeof provider.subscribe === "function") {
      providerUnsub = provider.subscribe((nextSnap) => {
        lastSnapshot = nextSnap;
      });
    }
  }

  if (typeof target.ResizeObserver === "function") {
    resizeObserver = new target.ResizeObserver(() => {
      if (active && !destroyed) drawFrame(true);
    });
    resizeObserver.observe(dom.root);
  }

  function activate(context = {}) {
    if (destroyed) return false;
    source = String(context.source || source || "live");
    active = true;
    acquireSource();
    drawFrame(true);
    scheduleLoop();
    return true;
  }

  function deactivate() {
    if (destroyed) return false;
    active = false;
    stopLoop();
    releaseSource();
    return true;
  }

  function resize() {
    if (destroyed || !active) return false;
    drawFrame(true);
    return true;
  }

  function status() {
    return Object.freeze({
      active,
      destroyed,
      source,
      hasLiveData: Boolean(lastSnapshot?.hudState?.carState || lastSnapshot?.overlayState?.modelV2),
    });
  }

  function destroy() {
    if (destroyed) return false;
    active = false;
    destroyed = true;
    stopLoop();
    releaseSource();
    if (hideControlsTimer != null) target.clearTimeout?.(hideControlsTimer);
    resizeObserver?.disconnect?.();
    dom.canvas.removeEventListener?.("click", onCanvasClick);
    dom.fsBtn.removeEventListener?.("click", onFsClick);
    if (runtimeSingletons.get(target) === runtime) runtimeSingletons.delete(target);
    return true;
  }

  const runtime = Object.freeze({
    root: dom.root,
    canvas: dom.canvas,
    activate,
    deactivate,
    resize,
    status,
    destroy,
  });
  return runtime;
}

export function getOrCreateTeslaWorldViewRuntime(options = {}) {
  const target = options.target || globalThis;
  const existing = runtimeSingletons.get(target);
  if (existing && !existing.status().destroyed) return existing;
  const runtime = createTeslaWorldViewRuntime({ ...options, target });
  if (runtime) runtimeSingletons.set(target, runtime);
  return runtime;
}

export function installTeslaWorldViewRuntimeFacade(target = globalThis, options = {}) {
  const runtime = getOrCreateTeslaWorldViewRuntime({ ...options, target });
  if (runtime) target.TeslaWorldViewRuntime = runtime;
  return runtime;
}
