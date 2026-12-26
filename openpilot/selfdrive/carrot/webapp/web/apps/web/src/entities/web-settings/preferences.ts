import { createSignal } from 'solid-js';

export const REBOOT_MODES = ['off', 'park', 'disengaged'] as const;
const storageKey = 'cw-demo-preferences-v1';
const defaults = {
  autoUpdate: false,
  reboot: 'off' as typeof REBOOT_MODES[number],
  volume: 1,
  simulateFailure: false,
};
type Preferences = typeof defaults;

function normalize(raw: Partial<Preferences>): Preferences {
  const next = { ...defaults };
  for (const key of Object.keys(next) as (keyof Preferences)[]) {
    const value = raw[key];
    if (typeof next[key] === 'boolean' && typeof value === 'boolean') Object.assign(next, { [key]: value });
  }
  if (raw.reboot && REBOOT_MODES.includes(raw.reboot)) next.reboot = raw.reboot;
  if (typeof raw.volume === 'number' && Number.isFinite(raw.volume)) {
    next.volume = Math.round(Math.max(0, Math.min(1, raw.volume)) * 100) / 100;
  }
  return next;
}

function load(): Preferences {
  try {
    return normalize(JSON.parse(localStorage.getItem(storageKey) ?? '{}'));
  } catch {
    return defaults;
  }
}

const [preferences, setPreferences] = createSignal(load());
export { preferences };

export function setPreference<K extends keyof Preferences>(key: K, value: Preferences[K]): void {
  const next = normalize({ ...preferences(), [key]: value });
  setPreferences(next);
  try {
    localStorage.setItem(storageKey, JSON.stringify(next));
  } catch {
    // Session-only when storage is unavailable.
  }
}

export const uploadAvailable = () => !preferences().simulateFailure;
