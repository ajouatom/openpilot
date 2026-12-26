import { createEffect, createSignal, onCleanup } from 'solid-js';
import { RATIO_MAX, RATIO_MIN, normalizeRatio, stepRatio, type DriveOrientation } from '@/entities/web-settings/layout';

interface DividerOptions {
  orientation: () => DriveOrientation;
  enabled: () => boolean;
  track: () => HTMLDivElement | undefined;
  ratio: () => number;
  commit: (ratio: number) => void;
}

/** Both the layout preview and the live canvas commit one snapped ratio on release. */
export function createDriveDivider(options: DividerOptions) {
  const [draft, setDraft] = createSignal<number | null>(null);
  const [settlingTarget, setSettlingTarget] = createSignal<HTMLElement | null>(null);
  const settling = () => settlingTarget() !== null;
  const ratio = () => draft() ?? options.ratio();
  const percent = () => Math.round(ratio() * 100);
  let cleanup: (() => void) | undefined;

  // Read the actual CSS snap after the DOM commit. No transition runs with
  // reduced motion or in the inline preview, so the readout clears immediately.
  createEffect(settlingTarget, (target) => {
    if (!target) return;
    let current = true;
    const snaps = target.getAnimations?.().filter(animation =>
      'transitionProperty' in animation && (animation.transitionProperty === 'left' || animation.transitionProperty === 'top'),
    ) ?? [];
    void Promise.allSettled(snaps.map(animation => animation.finished)).then(() => {
      if (current) setSettlingTarget(null);
    });
    return () => { current = false; };
  });

  function releaseResources() {
    cleanup?.();
    cleanup = undefined;
  }

  function cancel() {
    releaseResources();
    setSettlingTarget(null);
    setDraft(null);
  }

  const pointerDown = (event: PointerEvent & { currentTarget: HTMLDivElement }) => {
    if (!options.enabled() || cleanup || event.button !== 0) return;
    const pointerId = event.pointerId;
    const target = event.currentTarget;
    const box = options.track();
    if (!box) return;
    event.preventDefault();
    setSettlingTarget(null);
    const activeOrientation = options.orientation();
    const horizontal = activeOrientation === 'horizontal';
    let rect = box.getBoundingClientRect();
    let start = horizontal ? rect.left : rect.top;
    let total = horizontal ? rect.width : rect.height;
    if (total <= 0) return;
    const dividerRect = target.getBoundingClientRect();
    const dividerCenter = horizontal
      ? dividerRect.left + dividerRect.width / 2
      : dividerRect.top + dividerRect.height / 2;
    const pointerPosition = horizontal ? event.clientX : event.clientY;
    const pointerOffset = pointerPosition - dividerCenter;
    const initialRatio = Math.min(
      RATIO_MAX,
      Math.max(RATIO_MIN, (dividerCenter - start) / total),
    );
    let latestRatio = initialRatio;
    let frame: number | undefined;
    const refreshGeometry = () => {
      rect = box.getBoundingClientRect();
      start = horizontal ? rect.left : rect.top;
      total = horizontal ? rect.width : rect.height;
    };
    const queuePoint = (x: number, y: number) => {
      if (total <= 0) return;
      const center = (horizontal ? x : y) - pointerOffset;
      latestRatio = Math.min(RATIO_MAX, Math.max(RATIO_MIN, (center - start) / total));
      if (frame === undefined) {
        frame = window.requestAnimationFrame(() => {
          frame = undefined;
          setDraft(latestRatio);
        });
      }
    };
    const onMove = (moveEvent: PointerEvent) => {
      if (moveEvent.pointerId !== pointerId) return;
      const coalesced = moveEvent.getCoalescedEvents?.();
      const point = coalesced?.length ? coalesced[coalesced.length - 1] : moveEvent;
      queuePoint(point.clientX, point.clientY);
    };
    const onEnd = (end: PointerEvent) => {
      if (end.pointerId !== pointerId) return;
      if (options.orientation() !== activeOrientation || !options.enabled()) return cancel();
      // Pointerup can precede both the next paint and Solid's signal flush.
      const next = latestRatio;
      cancel();
      const snapped = normalizeRatio(next, options.ratio());
      options.commit(snapped);
      if (Math.abs(next - snapped) > 0.001) setSettlingTarget(target);
    };
    const onCancel = (end: PointerEvent) => {
      if (end.pointerId === pointerId) cancel();
    };
    const onResize = () => refreshGeometry();
    try {
      target.setPointerCapture(event.pointerId);
    } catch {
      // Pointer capture is an enhancement; window listeners still complete the drag.
    }
    window.addEventListener('pointermove', onMove);
    window.addEventListener('pointerup', onEnd);
    window.addEventListener('pointercancel', onCancel);
    window.addEventListener('blur', cancel);
    target.addEventListener('lostpointercapture', onCancel);
    window.addEventListener('resize', onResize, { passive: true });
    cleanup = () => {
      if (frame !== undefined) window.cancelAnimationFrame(frame);
      frame = undefined;
      window.removeEventListener('pointermove', onMove);
      window.removeEventListener('pointerup', onEnd);
      window.removeEventListener('pointercancel', onCancel);
      window.removeEventListener('blur', cancel);
      target.removeEventListener('lostpointercapture', onCancel);
      window.removeEventListener('resize', onResize);
      try {
        if (target.hasPointerCapture?.(event.pointerId)) target.releasePointerCapture(event.pointerId);
      } catch {
        // Capture may already be released.
      }
    };
    setDraft(initialRatio);
  };

  const keyDown = (event: KeyboardEvent) => {
    if (!options.enabled() || cleanup) return;
    const horizontal = options.orientation() === 'horizontal';
    const decreaseKey = horizontal ? 'ArrowLeft' : 'ArrowUp';
    const increaseKey = horizontal ? 'ArrowRight' : 'ArrowDown';
    if (event.key === decreaseKey || event.key === increaseKey) {
      event.preventDefault();
      options.commit(stepRatio(options.ratio(), event.key === increaseKey ? 1 : -1));
    } else if (event.key === 'Home') {
      event.preventDefault();
      options.commit(RATIO_MIN);
    } else if (event.key === 'End') {
      event.preventDefault();
      options.commit(RATIO_MAX);
    }
  };

  // A ratio commit also updates the layout object. Only a mode or axis change cancels a snap.
  createEffect(() => options.enabled() && options.orientation(), (next, previous) => {
    if (next !== previous) cancel();
  });
  onCleanup(releaseResources);
  return { ratio, percent, dragging: () => draft() !== null, settling, pointerDown, keyDown, cancel };
}
