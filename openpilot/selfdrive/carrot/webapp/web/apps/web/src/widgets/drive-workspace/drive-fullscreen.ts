import { createSignal, onSettled } from 'solid-js';
import { orientationForSize, type DriveOrientation } from '@/entities/web-settings';

const interactive = 'button, a, label, input, select, textarea, summary, [role="button"], [role="option"], [role="combobox"], [role="slider"], [role="separator"], [contenteditable]';
const tapSlop = 8;

export function createDriveFullscreen(orientation: () => DriveOrientation) {
  const [expanded, setExpanded] = createSignal(false);
  let entry: { layout: DriveOrientation; viewport: DriveOrientation } | undefined;
  let requested = false;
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
    if (requested) exitNative();
    requested = false;
  }

  function restore() {
    entry = undefined;
    setExpanded(false);
    releaseNative();
  }

  function toggle() {
    if (expanded()) return restore();
    entry = { layout: orientation(), viewport: viewport() };
    setExpanded(true);
    if (document.fullscreenEnabled && !document.fullscreenElement) {
      requested = true;
      // Keep the entire drive view usable even in embeds without fullscreen permission.
      void document.documentElement.requestFullscreen().then(() => {
        if (!requested) exitNative();
      }).catch(() => { requested = false; });
    }
  }

  function pointerDown(event: PointerEvent) {
    start = event.isPrimary && event.button === 0 && event.target instanceof Element &&
      !event.target.closest(interactive) ? { x: event.clientX, y: event.clientY } : undefined;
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

  return { expanded, toggle, tap, pointerDown, resolveOrientation };
}
