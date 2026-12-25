import { beginViewTransition } from '../lib/transition';

export type RouteTransitionKind = 'push' | 'pop';

function stripQueryAndHash(raw: string): string {
  const clean = raw.split(/[?#]/, 1)[0] ?? '';
  if (!clean || clean === '/') return '/settings';
  return clean.replace(/\/+$/, '') || '/settings';
}

function sectionOf(path: string): string {
  if (path === '/navigation' || path === '/drive' || path.startsWith('/drive/')) return 'drive';
  if (path === '/logs' || path.startsWith('/logs/')) return 'logs';
  if (path === '/system' || path.startsWith('/system/')) return 'system';
  if (path === '/terminal') return 'terminal';
  return 'settings';
}

function depthOf(path: string): number {
  if (path === '/navigation' || path.startsWith('/logs/replay/')) return 1;
  if (path.startsWith('/logs/trips/')) return 1;
  if (path.startsWith('/system/')) return path.split('/').length - 2;
  return 0;
}

/**
 * Classifies route-to-route navigation for scoped #main-content opaque GPU transitions:
 * - Peer top-level switches (drive <-> logs <-> settings <-> system <-> terminal) -> null (instant content swap + SlidingIndicator)
 * - Hierarchical drill-down (/logs -> /logs/trips/:id, /system -> /system/:task, /logs -> /logs/replay/:segment) -> 'push' / 'pop'
 * - Internal /settings/* updates -> null (handled natively by Settings dual-pane / sidebar)
 */
export function classifyRouteTransition(fromRaw: string, toRaw: string): RouteTransitionKind | null {
  const from = stripQueryAndHash(fromRaw);
  const to = stripQueryAndHash(toRaw);
  if (from === to) return null;

  // The independent destination page also opens from the system connection list.
  if (from === '/system/diagnostics' && to === '/navigation') return 'push';
  if (from === '/navigation' && to === '/system/diagnostics') return 'pop';

  const fromSec = sectionOf(from);
  const toSec = sectionOf(to);

  if (fromSec !== toSec || fromSec === 'settings') return null;

  const fromDepth = depthOf(from);
  const toDepth = depthOf(to);
  if (toDepth > fromDepth) return 'push';
  if (toDepth < fromDepth) return 'pop';
  return null;
}

let active: ViewTransition | undefined;

/** A new destination takes precedence even if the old snapshot has not committed yet. */
export function finishRouteViewTransition() {
  if (!active) return;
  active.skipTransition();
  active = undefined;
  delete document.documentElement.dataset.routeTransition;
}

/** Runs a hierarchical route DOM mutation inside a scoped opaque GPU View Transition on compact viewports (< 820px) only. */
export function runRouteViewTransition(kind: RouteTransitionKind | null, mutate: () => void): void {
  finishRouteViewTransition();
  if (!kind || typeof document === 'undefined') {
    mutate();
    return;
  }

  const reduced = window.matchMedia?.('(prefers-reduced-motion: reduce)').matches;
  const compactViewport = window.matchMedia?.('(max-width: 819px)').matches;
  if (reduced || !compactViewport || typeof document.startViewTransition !== 'function') {
    mutate();
    return;
  }

  const root = document.documentElement;
  root.dataset.routeTransition = kind;

  try {
    const vt = beginViewTransition(() => {
      if (active !== vt) return;
      const from = window.scrollY;
      mutate();
      // The two pages keep their own scroll positions while they pass each other.
      root.style.setProperty('--_cw-vt-shift', `${window.scrollY - from}px`);
    });
    active = vt;
    void vt.finished.finally(() => {
      if (active !== vt) return;
      active = undefined;
      delete root.dataset.routeTransition;
    });
  } catch {
    delete root.dataset.routeTransition;
    mutate();
  }
}
