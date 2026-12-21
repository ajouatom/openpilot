import { onSettled } from 'solid-js';

interface ListPosition<T> {
  key: string;
  scrollY: number;
  context?: T;
}

export function hasListPosition() {
  return Boolean(window.history.state?.listPosition);
}

/** Store the return point on the list entry, leaving the URL shareable. */
export function saveListPosition<T>(key: string, context?: T) {
  const listPosition: ListPosition<T> = { key, context, scrollY: window.scrollY };
  window.history.replaceState({ ...window.history.state, listPosition }, '');
}

/** Restore only the matching row, after its asynchronously loaded DOM exists. */
export function useListPosition<T>(key: string, target: (context?: T) => HTMLElement | undefined) {
  const saved: ListPosition<T> | undefined = window.history.state?.listPosition;
  if (saved?.key !== key) return;
  onSettled(() => {
    const frame = requestAnimationFrame(() => {
      const element = target(saved.context);
      if (!element?.isConnected || !element.getClientRects().length) return;
      // The user may already have tabbed or tapped another control while
      // the returning page was mounting. Do not steal focus or scroll back.
      const active = document.activeElement;
      if (active && active !== document.body && active !== element && !active.contains(element)) return;
      window.scrollTo({ top: saved.scrollY, behavior: 'instant' });
      element.focus({ preventScroll: true });
      element.scrollIntoView({ block: 'nearest', behavior: 'instant' });
    });
    return () => cancelAnimationFrame(frame);
  });
  return saved.context;
}
