import { createEffect, createMemo, createSignal } from 'solid-js';
import {
  supportsFeature, type Capabilities, type FavoritePatch, type paths, type SaveBaseline,
  type SettingChange, type SettingsAudit, type SettingsSnapshot,
} from '@carrot/protocol';

type Failure = 'failed' | 'conflict';
export interface SettingsTools {
  enabled(): boolean;
  audit(): SettingsAudit | undefined;
  busy(): boolean;
  error(): Failure | undefined;
  refresh(): Promise<void>;
  readHistory(): Promise<void>;
  saveBaseline(): Promise<void>;
  setFavorite(name: string, favorite: boolean): Promise<void>;
}

export function validFavorites(value: unknown): value is string[] {
  return Array.isArray(value) && value.every(name => typeof name === 'string');
}

function validAudit(data: SettingsAudit) {
  const code = (v: string) => typeof v === 'string' && /^[0-9a-f]{8}$/i.test(v);
  const value = (v: unknown) => typeof v === 'string' || Number.isSafeInteger(v);
  const changes = (rows: SettingChange[]) => Array.isArray(rows) && rows.every(entry =>
    typeof entry.name === 'string' && value(entry.prev) && value(entry.next)
    && typeof entry.source === 'string' && Number.isSafeInteger(entry.ts));
  return code(data.fingerprint) && Number.isSafeInteger(data.count) && data.count >= 0
    && typeof data.revision === 'string' && !!data.revision && typeof data.can_save === 'boolean'
    && ['missing', 'incompatible', 'same', 'different', 'unavailable'].includes(data.comparison)
    && (data.baseline_code === null || code(data.baseline_code))
    && (data.baseline_ts === null || Number.isSafeInteger(data.baseline_ts))
    && typeof data.history_available === 'boolean' && changes(data.differences) && changes(data.history);
}

export function createSettingsTools(
  features: () => Capabilities | undefined, snapshot: () => SettingsSnapshot | undefined,
  open: () => boolean, saving: () => boolean, updateFavorites: (favorites: string[]) => void,
): SettingsTools {
  const [audit, setAudit] = createSignal<SettingsAudit>();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<Failure>();
  const enabled = createMemo(() => !!snapshot() && supportsFeature(features(), 'settings_audit'));
  let pending: AbortController | undefined;

  async function run(path: keyof paths, patch?: SaveBaseline | FavoritePatch) {
    if (pending) return;
    const controller = pending = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 5000);
    setBusy(true);
    setError(undefined);
    const favorite = patch && 'favorite' in patch;
    try {
      const response = await fetch(new URL(path, location.origin), {
        method: !patch ? 'GET' : favorite ? 'PATCH' : 'POST',
        headers: patch ? { 'Content-Type': 'application/json' } : undefined, body: JSON.stringify(patch),
        mode: 'same-origin', credentials: 'omit', redirect: 'error', cache: 'no-store',
        referrerPolicy: 'no-referrer', signal: controller.signal,
      });
      if (controller !== pending) return;
      if (!response.ok) {
        if (!favorite) setAudit(undefined);
        setError(response.status === 409 ? 'conflict' : 'failed');
        return;
      }
      const data = await response.json();
      if (controller !== pending) return;
      if (favorite) {
        if (!validFavorites(data.favorites) || data.favorites.includes(patch.name) !== patch.favorite)
          throw new Error('Invalid favorites');
        updateFavorites(data.favorites);
      } else {
        if (!validAudit(data)) throw new Error('Invalid comparison');
        if (!supportsFeature(features(), 'save_settings_baseline')) data.can_save = false;
        setAudit(data);
      }
    } catch {
      if (controller === pending) {
        if (!favorite) setAudit(undefined);
        setError('failed');
      }
    } finally {
      clearTimeout(timeout);
      if (controller === pending) {
        pending = undefined;
        setBusy(false);
      }
    }
  }

  async function refresh() {
    if (enabled() && open()) await run('/api/v1/settings/audit');
  }

  createEffect(() => enabled() && open(), visible => {
    pending?.abort();
    pending = undefined;
    setBusy(false);
    setError(undefined);
    setAudit(undefined);
    if (visible) void refresh();
    return () => pending?.abort();
  });

  return {
    enabled, audit, busy: () => busy() || saving(), error, refresh,
    async readHistory() {
      if (enabled() && !open()) await run('/api/v1/settings/audit');
    },
    async saveBaseline() {
      const current = audit();
      if (open() && current?.can_save && !error())
        await run('/api/v1/settings/baseline', { expected_revision: current.revision });
    },
    async setFavorite(name, favorite) {
      if (!saving() && snapshot()?.can_customize && !open())
        await run('/api/v1/settings/favorites', { name, favorite });
    },
  };
}
