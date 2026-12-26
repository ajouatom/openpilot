import type { WebSettingsState } from './types';

/**
 * Local persistence adapter for drive/web preferences. Shapes mirror the
 * legacy server/services/web_settings.py fields so a future HTTP adapter can
 * replace this module without touching UI code.
 */
export const WEB_SETTINGS_STORAGE_KEY = 'cw-web-prefs-v1';

export function loadStoredWebSettings(): unknown {
  try {
    const raw = localStorage.getItem(WEB_SETTINGS_STORAGE_KEY);
    return raw ? JSON.parse(raw) : null;
  } catch {
    return null;
  }
}

export function saveStoredWebSettings(state: WebSettingsState): void {
  try {
    localStorage.setItem(WEB_SETTINGS_STORAGE_KEY, JSON.stringify(state));
  } catch {
    // Storage can be unavailable; the session still works in memory.
  }
}
