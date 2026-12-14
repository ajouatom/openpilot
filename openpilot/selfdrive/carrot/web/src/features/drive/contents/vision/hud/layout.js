"use strict";

/* joongyu01 12-12 (owner): nothing is hidden any more. Below HUD_FIT_SIZE (the smallest size where every zone fits
 * apart, measured with the clock off) the HUD is laid out at that size and the whole overlay is scaled down, so a
 * phone shows the same picture, only smaller. The natural size comes from the stage's --carrot-viewport-* (or the
 * positioned parent), never from the scaled root itself, so the ResizeObserver does not feed back. */
export const HUD_FIT_SIZE = Object.freeze({ width: 480, height: 270 });

export function hudScale(width, height, fit = HUD_FIT_SIZE) {
  if (!(width > 0 && height > 0)) return 1;
  return Math.min(1, width / fit.width, height / fit.height);
}

export function applyHudScale(root, target = globalThis) {
  if (!root?.style) return 1;
  const style = target.getComputedStyle?.(root);
  const px = (name) => parseFloat(style?.getPropertyValue?.(name)) || 0;
  const parent = root.offsetParent || root.parentElement;
  const width = px("--carrot-viewport-width") || parent?.clientWidth || 0;
  const height = px("--carrot-viewport-height") || parent?.clientHeight || 0;
  const scale = hudScale(width, height);
  const scaled = scale < 1;
  root.style.width = scaled ? `${width / scale}px` : "";
  root.style.height = scaled ? `${height / scale}px` : "";
  root.style.transformOrigin = scaled ? "0 0" : "";
  root.style.transform = scaled ? `scale(${scale})` : "";
  return scale;
}

export function createHudLayoutObserver(root, onLayout, target = globalThis) {
  if (!root || typeof onLayout !== "function") return null;
  let frameId = 0;
  let destroyed = false;

  function flush() {
    frameId = 0;
    if (!destroyed) onLayout();
  }

  function schedule() {
    if (destroyed || frameId) return;
    if (typeof target.requestAnimationFrame === "function") {
      frameId = target.requestAnimationFrame(flush);
    } else {
      frameId = target.setTimeout?.(flush, 0) || 0;
    }
  }

  const ResizeObserverCtor = target.ResizeObserver;
  const resizeObserver = typeof ResizeObserverCtor === "function"
    ? new ResizeObserverCtor(schedule)
    : null;
  resizeObserver?.observe(root);

  const fonts = target.document?.fonts;
  fonts?.ready?.then(schedule).catch?.(() => {});
  fonts?.addEventListener?.("loadingdone", schedule);
  for (const image of root.querySelectorAll?.("img") || []) {
    if (!image.complete) image.addEventListener("load", schedule, { once: true });
  }
  schedule();

  function destroy() {
    if (destroyed) return;
    destroyed = true;
    resizeObserver?.disconnect();
    fonts?.removeEventListener?.("loadingdone", schedule);
    if (frameId && typeof target.cancelAnimationFrame === "function") {
      target.cancelAnimationFrame(frameId);
    } else if (frameId) {
      target.clearTimeout?.(frameId);
    }
    frameId = 0;
  }

  return Object.freeze({ destroy, schedule });
}
