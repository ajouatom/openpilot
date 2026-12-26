import { createEffect, createMemo, createSignal } from 'solid-js';
import {
  apiJson, HttpError, supportsFeature, type Capabilities, type FavoritePatch, type SaveBaseline,
  type SettingsAudit, type SettingsSnapshot,
} from '@carrot/protocol';
import { validChanges } from './history';

type Failure = 'failed' | 'conflict';
export type InLine = <T>(task: () => Promise<T>) => Promise<T>;

export interface SettingsTools {
  enabled(): boolean;
  hasHistory(): boolean;
  audit(): SettingsAudit | undefined;
  busy(): boolean;
  error(): Failure | undefined;
  /** Settings the device changed since they were last read, or nothing if either read failed. */
  refresh(): Promise<number | undefined>;
  setOpen(open: boolean): void;
  recordCopy(count: number): void;
  /** True once the device confirmed the new reference. */
  saveBaseline(): Promise<boolean>;
  toggleFavorite(name: string): void;
  /** The setting whose star could not be saved. */
  favoriteError(): string | undefined;
}

export function validFavorites(value: unknown): value is string[] {
  return Array.isArray(value) && value.every(name => typeof name === 'string');
}

function validAudit(data: SettingsAudit) {
  const code = (v: string) => typeof v === 'string' && /^[0-9a-f]{8}$/i.test(v);
  return code(data.fingerprint) && Number.isSafeInteger(data.count) && data.count >= 0
    && typeof data.revision === 'string' && !!data.revision && typeof data.can_save === 'boolean'
    && ['missing', 'incompatible', 'same', 'different', 'unavailable'].includes(data.comparison)
    && (data.baseline_code === null || code(data.baseline_code))
    && (data.baseline_ts === null || Number.isSafeInteger(data.baseline_ts))
    && validChanges(data.differences);
}

export function createSettingsTools(
  features: () => Capabilities | undefined, snapshot: () => SettingsSnapshot | undefined, inLine: InLine,
  source: { favorites: (favorites: string[]) => void; refresh: () => Promise<SettingsSnapshot | undefined> },
): SettingsTools {
  const [open, setOpen] = createSignal(false);
  const [audit, setAudit] = createSignal<SettingsAudit>();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<Failure>();
  const [favoriteError, setFavoriteError] = createSignal<string>();
  const enabled = createMemo(() => !!snapshot() && supportsFeature(features(), 'settings_audit'));
  let pending: AbortController | undefined;
  let stars = 0;

  async function run(options: { patch?: SaveBaseline; reread?: boolean } = {}) {
    if (pending) return;
    const { patch } = options;
    let confirmed: { audit: SettingsAudit; changed: number } | undefined;
    const controller = pending = new AbortController();
    setBusy(true);
    setError(undefined);
    try {
      const { signal } = controller;
      const before = snapshot()?.values;
      const after = options.reread ? await inLine(source.refresh) : undefined;
      const data = await inLine(() => patch ? apiJson('post', '/api/v1/settings/baseline', { signal, body: patch })
        : apiJson('get', '/api/v1/settings/audit', { signal }));
      if (controller !== pending) return;
      if (!validAudit(data)) throw new Error('Invalid comparison');
      if (!supportsFeature(features(), 'save_settings_baseline')) data.can_save = false;
      setAudit(data);
      const names = before && after ? new Set([...Object.keys(before), ...Object.keys(after.values)]) : [];
      confirmed = { audit: data, changed: [...names].filter(name => before?.[name] !== after?.values[name]).length };
    } catch (error) {
      if (controller === pending) {
        setAudit(undefined);
        setError(error instanceof HttpError && error.status === 409 ? 'conflict' : 'failed');
      }
    } finally {
      if (controller === pending) {
        pending = undefined;
        setBusy(false);
      }
    }
    return confirmed;
  }

  // Closing aborts a comparison. The page and any write in line stay as they are.
  createEffect(() => enabled() && open(), visible => {
    pending?.abort();
    pending = undefined;
    setBusy(false);
    setError(undefined);
    setAudit(undefined);
    if (visible) void run();
    return () => pending?.abort();
  });

  return {
    enabled, hasHistory: () => !!snapshot() && supportsFeature(features(), 'settings_history'),
    audit, busy, error, setOpen, favoriteError,
    async refresh() {
      return enabled() && open() ? (await run({ reread: true }))?.changed : undefined;
    },
    recordCopy(count) {
      // Clipboard feedback stays local even if the optional history is offline.
      if (supportsFeature(features(), 'record_job_notice')) {
        void apiJson('post', '/api/v1/jobs/notice', { body: { action: 'settings_copied', count } }).catch(() => {});
      }
    },
    async saveBaseline() {
      const current = audit();
      if (!open() || !current?.can_save || error()) return false;
      return (await run({ patch: { expected_revision: current.revision } }))?.audit.comparison === 'same';
    },
    toggleFavorite(name) {
      const data = snapshot();
      if (!data?.favorites || !data.can_customize) return;
      const favorite = !data.favorites.includes(name);
      source.favorites(favorite ? [...data.favorites, name] : data.favorites.filter(id => id !== name));
      setFavoriteError(undefined);
      const body: FavoritePatch = { name, favorite };
      stars++;
      void inLine(async () => {
        try {
          const { favorites } = await apiJson('patch', '/api/v1/settings/favorites', { body });
          if (!validFavorites(favorites) || favorites.includes(name) !== favorite) throw new Error('Invalid favorites');
          // Later taps are already on screen. The last response settles the list.
          if (stars === 1) source.favorites(favorites);
        } catch {
          setFavoriteError(name);
          source.favorites(data.favorites!);
          await source.refresh().catch(() => undefined);
        } finally {
          stars--;
        }
      });
    },
  };
}
