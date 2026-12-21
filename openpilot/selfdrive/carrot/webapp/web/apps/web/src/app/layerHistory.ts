import { observeDismissLayers } from '@carrot/ui';

/**
 * Hash routes own their own history. Local overlays share one temporary entry
 * at the same URL, so Back dismisses only the top control and never reloads the
 * underlying page. No dialog contents or actions are serialized.
 */
export function createLayerHistory() {
  const layers: (() => void)[] = [];
  let guardUrl: string | undefined;
  let removing = false;
  let pending: (() => void)[] = [];
  let dismissTimer: number | undefined;

  function release() {
    if (removing) return;
    removing = true;
    history.back();
  }

  function sync() {
    if (removing) return;
    if (guardUrl && guardUrl !== location.href) guardUrl = undefined;
    if (layers.length && !guardUrl) {
      history.pushState({ ...history.state, cwDismiss: true }, '');
      guardUrl = location.href;
    } else if (!layers.length && guardUrl) {
      release();
    }
  }

  function pop() {
    clearTimeout(dismissTimer);
    const samePage = guardUrl === location.href;
    guardUrl = undefined;
    if (removing) {
      removing = false;
      const writes = pending;
      pending = [];
      if (samePage) writes.forEach(write => write());
    } else if (history.state?.cwDismiss) {
      // Forward to an expired entry must never reopen a confirmation.
      guardUrl = location.href;
    } else if (samePage) {
      // Let the browser restore its saved focus first (notably WebKit).
      const top = layers.at(-1);
      dismissTimer = window.setTimeout(() => {
        if (top && top === layers.at(-1)) top();
        queueMicrotask(sync);
      }, 0);
      return;
    }
    queueMicrotask(sync);
  }

  function listen() {
    const unobserve = observeDismissLayers(dismiss => {
      layers.push(dismiss);
      sync();
      return () => {
        const index = layers.indexOf(dismiss);
        if (index >= 0) layers.splice(index, 1);
        // Coalesce a menu closing and its replacement dialog opening.
        queueMicrotask(sync);
      };
    });
    window.addEventListener('popstate', pop);
    if (history.state?.cwDismiss) {
      guardUrl = location.href;
      sync();
    }
    return () => {
      clearTimeout(dismissTimer);
      unobserve();
      window.removeEventListener('popstate', pop);
    };
  }

  function navigate(write: () => void) {
    if (!removing && (!guardUrl || guardUrl !== location.href)) return write();
    // Do not let an outstanding history.back() undo a new selection. Apply
    // pushes and replacements to the real route, preserving its return state.
    pending.push(write);
    release();
  }
  return { listen, navigate };
}
