import { createEffect, createSignal, onSettled } from 'solid-js';
import { orientationForSize, type DriveOrientation } from '@/entities/web-settings/layout';

const interactive = 'button, a, label, input, select, textarea, summary, [role="button"], [role="option"], [role="combobox"], [role="slider"], [role="separator"], [contenteditable]';
const tapSlop = 8;

interface FullscreenOptions {
  fullscreen?: boolean;
  onFullscreenChange?: (expanded: boolean) => void;
}

export function createDriveFullscreen(orientation: () => DriveOrientation, options: FullscreenOptions) {
  const [localExpanded, setLocalExpanded] = createSignal(false);
  const expanded = () => options.fullscreen ?? localExpanded();
  function setExpanded(value: boolean) {
    if (options.fullscreen === undefined) setLocalExpanded(value);
    options.onFullscreenChange?.(value);
  }

  let entry: { layout: DriveOrientation; viewport: DriveOrientation } | undefined;
  let requested: Promise<void> | undefined;
  let start: { x: number; y: number } | undefined;
  const viewport = () => orientationForSize(window.innerWidth, window.innerHeight);

  // Removing the app bars alone must not switch a nearly square split to another layout.
  function resolveOrientation(width: number, height: number) {
    return entry && entry.viewport === viewport() ? entry.layout : orientationForSize(width, height);
  }

  function exitNative() {
    if (document.fullscreenElement === document.documentElement) {
      void document.exitFullscreen().catch(() => {});
    }
  }

  function releaseNative() {
    const owned = requested;
    requested = undefined;
    if (owned) exitNative();
  }

  // Back may dismiss the controlled view without a click or a native fullscreen event.
  createEffect(expanded, (active) => {
    if (active) return;
    entry = undefined;
    releaseNative();
  });

  function restore() {
    if (expanded()) setExpanded(false);
  }

  function toggle() {
    if (expanded()) return restore();
    entry = { layout: orientation(), viewport: viewport() };
    setExpanded(true);
    if (document.fullscreenEnabled && !document.fullscreenElement) {
      // Keep the CSS view usable in embeds without native fullscreen permission.
      const request = document.documentElement.requestFullscreen();
      requested = request;
      void request.then(() => {
        if (!requested) exitNative();
      }).catch(() => {
        if (requested === request) requested = undefined;
      });
    }
  }

  function pointerDown(event: PointerEvent) {
    start = !event.defaultPrevented && event.isPrimary && event.button === 0 && event.target instanceof Element &&
      !event.target.closest(interactive) ? { x: event.clientX, y: event.clientY } : undefined;
  }

  function cancelTap() {
    start = undefined;
  }

  function pointerMove(event: PointerEvent) {
    if (start && Math.hypot(event.clientX - start.x, event.clientY - start.y) > tapSlop) cancelTap();
  }

  function tap(event: MouseEvent) {
    const origin = start;
    start = undefined;
    if (!origin || event.defaultPrevented || event.button !== 0 || !(event.target instanceof Element) ||
        event.target.closest(interactive) || Math.hypot(event.clientX - origin.x, event.clientY - origin.y) > tapSlop) return;
    toggle();
  }

  onSettled(() => {
    const changed = () => {
      if (requested && !document.fullscreenElement) restore();
    };
    const escape = (event: KeyboardEvent) => {
      if (event.key !== 'Escape' || !expanded() || event.defaultPrevented ||
          document.querySelector('dialog[open], [role="combobox"][aria-expanded="true"]')) return;
      restore();
    };
    document.addEventListener('fullscreenchange', changed);
    window.addEventListener('keydown', escape);
    return () => {
      window.removeEventListener('keydown', escape);
      document.removeEventListener('fullscreenchange', changed);
      releaseNative();
    };
  });

  return { expanded, toggle, tap, pointerDown, pointerMove, cancelTap, resolveOrientation };
}
