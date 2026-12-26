import { createSignal } from 'solid-js';
import { beginViewTransition } from '../lib/transition';

export type ThemeMode = 'system' | 'light' | 'dark';
export type ResolvedTheme = 'light' | 'dark';

// Theme mode ('system' | 'light' | 'dark') drives this app. `cw-theme` stores
// the resolved value so the intro template's manual toggle carries over.
const MODE_KEY = import.meta.env.MODE === 'device' ? 'cw-device-theme-mode' : 'cw-theme-mode';
const RESOLVED_KEY = import.meta.env.MODE === 'device' ? 'cw-device-theme' : 'cw-theme';

function isMode(value: unknown): value is ThemeMode {
  return value === 'system' || value === 'light' || value === 'dark';
}

function readStoredMode(): ThemeMode {
  try {
    const mode = localStorage.getItem(MODE_KEY);
    if (isMode(mode)) return mode;
    const resolved = localStorage.getItem(RESOLVED_KEY);
    if (resolved === 'light' || resolved === 'dark') return resolved;
  } catch {
    // Storage can be unavailable.
  }
  return 'system';
}

function systemTheme(): ResolvedTheme {
  try {
    return window.matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark';
  } catch {
    return 'dark';
  }
}

function resolveMode(mode: ThemeMode): ResolvedTheme {
  return mode === 'system' ? systemTheme() : mode;
}

function initialResolved(): ResolvedTheme {
  if (typeof document !== 'undefined') {
    const current = document.documentElement.dataset.theme;
    if (current === 'light' || current === 'dark') return current;
  }
  return resolveMode(readStoredMode());
}

const [themeMode, setThemeModeSignal] = createSignal<ThemeMode>(readStoredMode());
const [resolvedTheme, setResolvedThemeSignal] = createSignal<ResolvedTheme>(initialResolved());

export { themeMode, resolvedTheme };

function applyTheme(next: ResolvedTheme, animate = false): void {
  if (typeof document === 'undefined') return;
  const root = document.documentElement;
  const changed = Boolean(root.dataset.theme && root.dataset.theme !== next);
  const reducedMotion =
    typeof window !== 'undefined' &&
    typeof window.matchMedia === 'function' &&
    window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  if (animate && changed && !reducedMotion && typeof document.startViewTransition === 'function') {
    beginViewTransition(() => {
      root.dataset.theme = next;
      syncMetaThemeColor();
    });
    return;
  }
  root.dataset.theme = next;
}

function syncMetaThemeColor(): void {
  if (typeof document === 'undefined' || typeof window === 'undefined') return;
  const meta = document.querySelector<HTMLMetaElement>('meta[name="theme-color"]');
  if (!meta) return;
  const background = getComputedStyle(document.body).backgroundColor;
  if (background) meta.setAttribute('content', background);
}

function persist(nextMode: ThemeMode, nextResolved: ResolvedTheme): void {
  try {
    localStorage.setItem(MODE_KEY, nextMode);
    localStorage.setItem(RESOLVED_KEY, nextResolved);
  } catch {
    // Preference simply won't persist.
  }
}

export function initTheme(): void {
  const next = resolveMode(themeMode());
  setResolvedThemeSignal(next);
  applyTheme(next);
  persist(themeMode(), next);
  try {
    const media = window.matchMedia('(prefers-color-scheme: light)');
    media.addEventListener('change', () => {
      if (themeMode() !== 'system') return;
      const resolved = systemTheme();
      setResolvedThemeSignal(resolved);
      applyTheme(resolved, true);
      persist('system', resolved);
      syncMetaThemeColor();
    });
  } catch {
    // matchMedia is unavailable in very old engines; the initial theme stands.
  }
  if (typeof requestAnimationFrame === 'function') {
    requestAnimationFrame(syncMetaThemeColor);
  } else {
    syncMetaThemeColor();
  }
}

export function setThemeMode(mode: ThemeMode): void {
  if (!isMode(mode)) return;
  const next = resolveMode(mode);
  setThemeModeSignal(mode);
  setResolvedThemeSignal(next);
  applyTheme(next, true);
  persist(mode, next);
  syncMetaThemeColor();
}

export function toggleTheme(): void {
  setThemeMode(resolvedTheme() === 'dark' ? 'light' : 'dark');
}
