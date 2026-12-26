import { createMemo, createSignal } from 'solid-js';
import { t, translatedLabels } from '@/shared/i18n';
import { loadSettingsSnapshot } from './api';
import { appendChanges, verifyChanges } from './audit';
import { readWebMock } from '@/shared/lib';
import { defaultValueOf, defaultValuesFor, normalizeSettingValue, vehicleCatalog } from './model';
import type {
  SettingChangeRecord,
  SettingChangeSource,
  SettingItem,
  SettingProfile,
  SettingValue,
  SettingsCatalog,
} from './types';

export type SettingsStatus = 'idle' | 'loading' | 'ready' | 'error';

export function historySource(source: SettingChangeSource) {
  switch (source) {
    case 'popular': return t('settingsHistorySourcePopular');
    case 'reset_defaults': return t('settingsHistorySourceReset');
    case 'undo': return t('settingsHistorySourceUndo');
    case 'profile': return t('settingsHistorySourceProfile');
    case 'device': return t('settingDepthExternal');
    case 'restore': return t('settingDepthRestore');
    default: return t('settingsHistorySourceWeb');
  }
}

const VALUES_KEY = 'cw-web-settings-v1';
const FAVORITES_KEY = 'cw-web-favorites-v1';
const HISTORY_KEY = 'cw-web-settings-history-v1';
const PROFILES_KEY = 'cw-web-profiles-v1';
const ACTIVE_PROFILE_KEY = 'cw-web-active-profile-v1';
export const DEFAULT_PROFILE_ID = '__default';
export const PROFILE_NAME_MAX_LENGTH = 40;

const [settingsStatus, setSettingsStatus] = createSignal<SettingsStatus>('idle');
const [unfiltered, setSettingsCatalog] = createSignal<SettingsCatalog | null>(null);
const [vehicle, setVehicle] = createSignal({ brand: '', rayPedalControl: false });
const settingsCatalog = createMemo(() => {
  const base = unfiltered();
  return base ? vehicleCatalog(base, vehicle().brand, vehicle().rayPedalControl) : null;
});
export function setSettingsBrand(brand: string, rayPedalControl = false) {
  setVehicle({ brand: brand.toLowerCase().trim(), rayPedalControl });
}
const [settingsValues, setSettingsValues] = createSignal<Record<string, SettingValue>>({});
const [allFavorites, setSettingsFavorites] = createSignal<string[]>([]);
const settingsFavorites = createMemo(() => allFavorites().filter((name) => settingsCatalog()?.itemByName[name]));
const [settingsHistory, setSettingsHistory] = createSignal<SettingChangeRecord[]>([]);
const [settingsProfiles, setSettingsProfiles] = createSignal<SettingProfile[]>([]);
const [activeProfileId, setActiveProfileId] = createSignal<string | null>(null);

// The built-in profile is a view of the loaded catalog, never a writable snapshot.
export const defaultProfile = createMemo<SettingProfile>(() => ({
  id: DEFAULT_PROFILE_ID,
  name: t('settingsProfilesDefault'),
  updatedAt: 0,
  values: defaultValuesFor(settingsCatalog() ?? undefined),
}));

export const currentProfile = createMemo(() =>
  settingsProfiles().find((profile) => profile.id === activeProfileId()) ?? defaultProfile(),
);

export {
  settingsStatus,
  settingsCatalog,
  settingsValues,
  settingsFavorites,
  settingsHistory,
  settingsProfiles,
  activeProfileId,
};

let pending: Promise<void> | null = null;

function readJson(key: string): unknown {
  try {
    const raw = localStorage.getItem(key);
    return raw ? JSON.parse(raw) : null;
  } catch {
    return null;
  }
}

function writeJson(key: string, value: unknown): void {
  try {
    localStorage.setItem(key, JSON.stringify(value));
  } catch {
    // Storage can be unavailable; the session still works in memory.
  }
}

function storedOverrides(): Record<string, unknown> {
  const parsed = readJson(VALUES_KEY);
  return parsed && typeof parsed === 'object' ? (parsed as Record<string, unknown>) : {};
}

function storedFavorites(): string[] | null {
  const parsed = readJson(FAVORITES_KEY);
  return Array.isArray(parsed) ? parsed.filter((value): value is string => typeof value === 'string') : null;
}

function storedHistory(): SettingChangeRecord[] {
  const parsed = readJson(HISTORY_KEY);
  if (!Array.isArray(parsed)) return [];
  return parsed.filter(
    (entry): entry is SettingChangeRecord =>
      Boolean(entry) &&
      typeof entry === 'object' &&
      typeof (entry as SettingChangeRecord).id === 'string' &&
      typeof (entry as SettingChangeRecord).name === 'string' &&
      typeof (entry as SettingChangeRecord).ts === 'number',
  );
}

function storedProfiles(): SettingProfile[] {
  const parsed = readJson(PROFILES_KEY);
  if (!Array.isArray(parsed)) return [];
  return parsed.filter(
    (entry): entry is SettingProfile =>
      Boolean(entry) &&
      typeof entry === 'object' &&
      typeof (entry as SettingProfile).id === 'string' &&
      (entry as SettingProfile).id !== DEFAULT_PROFILE_ID &&
      typeof (entry as SettingProfile).name === 'string' &&
      typeof (entry as SettingProfile).updatedAt === 'number' &&
      Boolean((entry as SettingProfile).values) &&
      typeof (entry as SettingProfile).values === 'object',
  );
}

function storedActiveProfileId(): string | null {
  try {
    return localStorage.getItem(ACTIVE_PROFILE_KEY) || null;
  } catch {
    return null;
  }
}

function persistProfiles(next: SettingProfile[]): void {
  writeJson(PROFILES_KEY, next);
}

function persistActiveProfileId(id: string | null): void {
  try {
    if (id) localStorage.setItem(ACTIVE_PROFILE_KEY, id);
    else localStorage.removeItem(ACTIVE_PROFILE_KEY);
  } catch {
    // Storage can be unavailable; the session still works in memory.
  }
}

export function loadSettings(force = false): Promise<void> {
  if (!force && settingsStatus() === 'ready' && settingsCatalog()) return Promise.resolve();
  if (pending) return pending;
  setSettingsStatus('loading');
  pending = loadSettingsSnapshot()
    .then((snapshot) => {
      const catalog = snapshot.catalog;
      const baseValues: Record<string, SettingValue> = { ...snapshot.values };
      const overrides = storedOverrides();
      for (const [name, rawValue] of Object.entries(overrides)) {
        const item = catalog.itemByName[name];
        if (!item) continue;
        if (typeof rawValue !== 'number' && typeof rawValue !== 'string') continue;
        baseValues[name] = normalizeSettingValue(item, rawValue);
      }
      const persistedFavorites = storedFavorites();
      const favorites = persistedFavorites
        ? persistedFavorites.filter((name) => Boolean(catalog.itemByName[name]))
        : snapshot.favorites.filter((name) => Boolean(catalog.itemByName[name]));
      setSettingsCatalog(catalog);
      setSettingsValues(baseValues);
      setSettingsFavorites(favorites);
      const records = storedHistory();
      if (records.length && records.every((entry) => !entry.hash && !entry.prev_hash)) {
        const migrated = appendChanges([], records);
        persistHistory(migrated);
        setSettingsHistory(migrated);
      } else setSettingsHistory(records);
      const loadedProfiles = storedProfiles();
      setSettingsProfiles(loadedProfiles);
      const savedActiveId = storedActiveProfileId();
      setActiveProfileId(
        savedActiveId && loadedProfiles.some((p) => p.id === savedActiveId) ? savedActiveId : null,
      );
      setSettingsStatus('ready');
      pending = null;
    })
    .catch(() => {
      setSettingsStatus('error');
      pending = null;
    });
  return pending;
}

export function reloadSettings(): Promise<void> {
  return loadSettings(true);
}

const [pendingDeviceValue, stageDeviceValue] = createSignal<number | null>(null);
export { pendingDeviceValue };

export function simulateDriveModeChange() {
  const item = settingsCatalog()?.itemByName.MyDrivingMode;
  if (!item || item.min === null || item.max === null) return;
  const current = pendingDeviceValue() ?? Number(settingValue(item.name));
  stageDeviceValue(current >= item.max ? item.min : current + 1);
}

export async function refreshDeviceValues() {
  const snapshot = await loadSettingsSnapshot();
  const values = { ...snapshot.values, ...storedOverrides() };
  const staged = pendingDeviceValue();
  if (staged !== null) values.MyDrivingMode = staged;
  const catalog = settingsCatalog();
  if (!catalog) return 0;
  const changes = catalog.items.flatMap((item) => {
    const previous = settingValue(item.name) ?? defaultValueOf(item);
    const raw = values[item.name];
    if (typeof raw !== 'string' && typeof raw !== 'number') return [];
    const next = normalizeSettingValue(item, raw);
    return previous === next ? [] : [{ name: item.name, previous, next }];
  });
  commitChanges(changes, 'device');
  stageDeviceValue(null);
  return changes.length;
}

export function settingValue(name: string): SettingValue | undefined {
  return settingsValues()[name];
}

export function settingDefault(item: SettingItem): SettingValue {
  return defaultValueOf(item);
}

function persistValues(next: Record<string, SettingValue>): void {
  writeJson(VALUES_KEY, next);
}

function persistFavorites(next: string[]): void {
  writeJson(FAVORITES_KEY, next);
}

function persistHistory(next: SettingChangeRecord[]): void {
  writeJson(HISTORY_KEY, next);
}

export function verifyStoredHistory() {
  try {
    const raw = localStorage.getItem(HISTORY_KEY);
    const parsed = raw === null ? settingsHistory() : JSON.parse(raw);
    if (Array.isArray(parsed)) return verifyChanges(parsed);
  } catch { /* An unreadable history cannot be verified. */ }
  return { valid: false, checked: 0, broken_at: 0 };
}

function recordSettingChange(
  name: string,
  previous: SettingValue,
  next: SettingValue,
  source: SettingChangeSource,
): void {
  const entry: SettingChangeRecord = {
    id: `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`,
    name,
    previous,
    next,
    ts: Math.floor(Date.now() / 1000),
    source,
  };
  setSettingsHistory((current) => {
    const updated = appendChanges(current, [entry]);
    persistHistory(updated);
    return updated;
  });
}

export function setSettingValue(
  name: string,
  value: SettingValue,
  source: SettingChangeSource = 'web_ui',
): SettingValue | null {
  const catalog = settingsCatalog();
  const item = catalog?.itemByName[name];
  if (!item || (source !== 'device' && settingEditRestriction(name, false))) return null;
  const normalized = normalizeSettingValue(item, value);
  let changedFrom: SettingValue | null = null;
  setSettingsValues((previous) => {
    const prevValue = previous[name] ?? defaultValueOf(item);
    if (prevValue === normalized) return previous;
    changedFrom = prevValue;
    const next = { ...previous, [name]: normalized };
    persistValues(next);
    return next;
  });
  if (changedFrom !== null) {
    recordSettingChange(name, changedFrom, normalized, source);
  }
  return normalized;
}

export function resetSettingValue(name: string): SettingValue | null {
  const catalog = settingsCatalog();
  const item = catalog?.itemByName[name];
  if (!item) return null;
  return setSettingValue(name, defaultValueOf(item), 'reset_defaults');
}

export function settingHistoryFor(name: string, limit = 10): SettingChangeRecord[] {
  return settingsHistory()
    .filter((entry) => entry.name === name)
    .slice(0, limit);
}

export function undoLatestSettingChange(name: string): SettingValue | null {
  const latest = settingHistoryFor(name, 1)[0];
  if (!latest) return null;
  return setSettingValue(name, latest.previous, 'undo');
}

export function isFavorite(name: string): boolean {
  return settingsFavorites().includes(name);
}

export function toggleFavorite(name: string): boolean {
  const catalog = settingsCatalog();
  if (!catalog?.itemByName[name]) return false;
  const current = allFavorites();
  const next = current.includes(name) ? current.filter((entry) => entry !== name) : [...current, name];
  setSettingsFavorites(next);
  persistFavorites(next);
  return next.includes(name);
}

export function profileNameTaken(rawName: string, exceptId?: string): boolean {
  const normalized = rawName.trim().normalize('NFC').toLowerCase();
  if (translatedLabels('settingsProfilesDefault').some((name) => normalized === name.normalize('NFC').toLowerCase())) return true;
  return settingsProfiles().some(
    (profile) => profile.id !== exceptId && profile.name.normalize('NFC').toLowerCase() === normalized,
  );
}

function storeSnapshot(name: string, existing?: SettingProfile): SettingProfile {
  const now = Math.floor(Date.now() / 1000);
  const snapshot: Record<string, SettingValue> = { ...existing?.values };
  for (const item of settingsCatalog()?.items ?? []) {
    if (canRestore(item.name)) snapshot[item.name] = settingsValues()[item.name] ?? defaultValueOf(item);
  }
  const profile: SettingProfile = existing
    ? { ...existing, name, updatedAt: now, values: snapshot }
    : {
        id: `prof-${Date.now()}-${Math.random().toString(36).slice(2, 6)}`,
        name,
        updatedAt: now,
        values: snapshot,
      };
  const next = [profile, ...settingsProfiles().filter((p) => p.id !== profile.id)];
  setSettingsProfiles(next);
  persistProfiles(next);
  setActiveProfileId(profile.id);
  persistActiveProfileId(profile.id);
  return profile;
}

export function saveProfile(rawName: string): SettingProfile | null {
  const name = rawName.trim();
  if (!name || profileNameTaken(name)) return null;
  return storeSnapshot(name);
}

export function overwriteProfile(id: string): SettingProfile | null {
  const existing = settingsProfiles().find((p) => p.id === id);
  if (!existing) return null;
  return storeSnapshot(existing.name, existing);
}

export function renameProfile(id: string, rawName: string): SettingProfile | null {
  const name = rawName.trim();
  if (!name) return null;
  const existing = settingsProfiles().find((p) => p.id === id);
  if (!existing) return null;
  if (profileNameTaken(name, id)) return null;
  const updated: SettingProfile = { ...existing, name };
  const next = settingsProfiles().map((p) => (p.id === id ? updated : p));
  setSettingsProfiles(next);
  persistProfiles(next);
  return updated;
}

// Preview and commit share normalization, including older snapshots with removed keys.
export function profileChanges(profile: SettingProfile) {
  const catalog = settingsCatalog();
  if (!catalog) return [];
  const current = settingsValues();
  return Object.entries(profile.values).flatMap(([name, raw]) => {
    const item = catalog.itemByName[name];
    if (!item || !canRestore(name)) return [];
    const next = normalizeSettingValue(item, raw);
    const previous = current[name] ?? defaultValueOf(item);
    return previous === next ? [] : [{ name, previous, next }];
  });
}

export function profileChangeCount(profile: SettingProfile): number {
  return profileChanges(profile).length;
}

export function canRestore(name: string) {
  return !settingEditRestriction(name, true);
}

// Device-only writes and settings excluded from profile snapshots have different remedies.
export function settingEditRestriction(name: string, inProfile: boolean): 'device' | 'profile' | null {
  if (name === 'DriverMonitoringEnabled') return 'device';
  if (inProfile && (name === 'ModelVSignalDecel' || name === 'CarrotResearchMode')) return 'profile';
  return null;
}

function commitChanges(changes: ReturnType<typeof profileChanges>, source: SettingChangeSource) {
  const next = { ...settingsValues() };
  const now = Math.floor(Date.now() / 1000);
  const newHistory = changes.map((change): SettingChangeRecord => {
    next[change.name] = change.next;
    return { ...change, id: `${Date.now()}-${Math.random().toString(36).slice(2, 7)}`, ts: now, source };
  });
  if (!changes.length) return;
  setSettingsValues(next);
  persistValues(next);
  setSettingsHistory((hist) => {
    const updated = appendChanges(hist, newHistory);
    persistHistory(updated);
    return updated;
  });
}

export function restoreSettings(values: Record<string, SettingValue>) {
  const catalog = settingsCatalog();
  const failed = Object.keys(values).filter((name) => !catalog?.itemByName[name] || !canRestore(name));
  const changes = profileChanges({ ...defaultProfile(), values });
  commitChanges(changes, 'restore');
  return { applied: changes.map((entry) => entry.name), failed };
}

export function applySelectedProfile(id: string, selected?: readonly string[]) {
  const builtin = id === DEFAULT_PROFILE_ID;
  const profile = builtin ? defaultProfile() : settingsProfiles().find((p) => p.id === id);
  if (!settingsCatalog() || !profile) return { count: 0, failed: selected ?? [], complete: false };

  const changes = profileChanges(profile);
  const mock = readWebMock() as { failProfileKeys?: string[] };
  const checked = changes.filter(({ name }) => !selected || selected.includes(name));
  const failed = checked.filter(({ name }) => mock.failProfileKeys?.includes(name)).map(({ name }) => name);
  const applied = checked.filter(({ name }) => !failed.includes(name));
  commitChanges(applied, builtin ? 'reset_defaults' : 'profile');
  const result = { count: applied.length, failed, complete: applied.length === changes.length };
  if (!result.complete) return result;

  const active = builtin ? null : profile.id;
  setActiveProfileId(active);
  persistActiveProfileId(active);
  return result;
}

export function applyProfile(id: string): number {
  return applySelectedProfile(id).count;
}

export function deleteProfile(id: string): SettingProfile | null {
  const target = settingsProfiles().find((p) => p.id === id) ?? null;
  if (!target) return null;
  const next = settingsProfiles().filter((p) => p.id !== id);
  setSettingsProfiles(next);
  persistProfiles(next);
  if (activeProfileId() === id) {
    setActiveProfileId(null);
    persistActiveProfileId(null);
  }
  return target;
}

export function setProfileSettingValue(
  profileId: string,
  name: string,
  value: SettingValue,
): SettingValue | null {
  const catalog = settingsCatalog();
  const item = catalog?.itemByName[name];
  if (!item || !canRestore(name)) return null;
  const normalized = normalizeSettingValue(item, value);
  const now = Math.floor(Date.now() / 1000);
  let found = false;
  const next = settingsProfiles().map((p) => {
    if (p.id !== profileId) return p;
    found = true;
    return {
      ...p,
      updatedAt: now,
      values: { ...p.values, [name]: normalized },
    };
  });
  if (!found) return null;
  setSettingsProfiles(next);
  persistProfiles(next);
  return normalized;
}

export function profileDiffCount(profile: SettingProfile): number {
  const catalog = settingsCatalog();
  if (!catalog) return 0;
  let diff = 0;
  for (const item of catalog.items) {
    if (item.detailParent || item.searchOnly) continue;
    const val = profile.values[item.name] ?? defaultValueOf(item);
    if (val !== defaultValueOf(item)) diff += 1;
  }
  return diff;
}
