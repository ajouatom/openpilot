import { createSignal } from 'solid-js';

export type ResolvedTheme = 'light' | 'dark';

const STORAGE_KEY = 'cw-theme';

function readStored(): ResolvedTheme | null {
  try {
    const saved = localStorage.getItem('cw-theme-mode') || localStorage.getItem(STORAGE_KEY);
    return saved === 'light' || saved === 'dark' ? saved : null;
  } catch {
    return null;
  }
}

function systemTheme(): ResolvedTheme {
  try {
    return window.matchMedia('(prefers-color-scheme: light)').matches ? 'light' : 'dark';
  } catch {
    return 'dark';
  }
}

function readInitialTheme(): ResolvedTheme {
  if (typeof document !== 'undefined' && document.documentElement.dataset.theme === 'light') return 'light';
  return readStored() ?? systemTheme();
}

const [theme, setThemeSignal] = createSignal<ResolvedTheme>(readInitialTheme());

export { theme };

function applyTheme(next: ResolvedTheme): void {
  if (typeof document !== 'undefined') {
    document.documentElement.dataset.theme = next;
  }
}

export function initTheme(): void {
  applyTheme(theme());
  try {
    const media = window.matchMedia('(prefers-color-scheme: light)');
    media.addEventListener('change', () => {
      // An explicit choice wins; otherwise follow the system setting.
      if (readStored()) return;
      const next: ResolvedTheme = media.matches ? 'light' : 'dark';
      setThemeSignal(next);
      applyTheme(next);
    });
  } catch {
    // matchMedia is unavailable in very old engines; the initial theme stands.
  }
}

export function toggleTheme(): void {
  const next: ResolvedTheme = theme() === 'dark' ? 'light' : 'dark';
  setThemeSignal(next);
  applyTheme(next);
  try {
    localStorage.setItem('cw-theme-mode', next);
    localStorage.setItem(STORAGE_KEY, next);
  } catch {
    // Preference simply won't persist.
  }
}
