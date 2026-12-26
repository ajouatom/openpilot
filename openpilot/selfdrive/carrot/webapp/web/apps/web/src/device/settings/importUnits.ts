import { apiJson, type SettingsSnapshot } from '@carrot/protocol';

// The original WebView kept a per-name cycle index in this origin.
const storageKey = 'carrot.settingUnitIndex.v1';

export async function importLegacyUnits(data: SettingsSnapshot, signal: AbortSignal) {
  const { unit_cycle: cycle, unit_indices: current, versions } = data;
  if (!cycle || !current || !versions) return;
  try {
    const raw = localStorage.getItem(storageKey);
    if (!raw) return;
    const stored = JSON.parse(raw);
    if (!stored || typeof stored !== 'object' || Array.isArray(stored)) return;

    const units: Record<string, number> = {};
    const consumed: string[] = [];
    for (const [name, value] of Object.entries(stored)) {
      if (!Object.hasOwn(versions, name)) continue;
      const item = data.items[name];
      if (typeof item.default !== 'number' || item.options || item.control === 'select'
        || item.control === 'toggle' || (item.min === 0 && item.max === 1)) continue;
      const index = typeof value === 'string' ? Number(value) : value;
      if (typeof index !== 'number' || !Number.isInteger(index) || index <= 0 || index >= cycle.length) continue;
      if (!current[name]) units[name] = index;
      consumed.push(name);
    }
    if (!consumed.length) return;
    const names = Object.keys(units);
    if (names.length) {
      const result = await apiJson('post', '/api/v1/settings/unit/import', { body: { units }, signal });
      if (!names.every(name => {
        const index = result.units[name];
        return Number.isInteger(index) && index >= 0 && index < cycle.length;
      })) return;
      for (const name of names) {
        if (result.units[name]) current[name] = result.units[name];
        else delete current[name];
      }
    }
    // Keep other cars' entries and do not clobber another tab's edits.
    if (signal.aborted || localStorage.getItem(storageKey) !== raw) return;
    for (const name of consumed) delete stored[name];
    if (Object.keys(stored).length) localStorage.setItem(storageKey, JSON.stringify(stored));
    else localStorage.removeItem(storageKey);
  } catch {
    // Unavailable storage or a lost receipt must not prevent opening settings.
  }
}
