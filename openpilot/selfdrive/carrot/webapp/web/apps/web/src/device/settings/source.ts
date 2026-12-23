import { createEffect, createMemo, createSignal } from 'solid-js';
import { apiJson, supportsFeature, updateSetting, type Capabilities, type SettingsSnapshot, type paths } from '@carrot/protocol';
import { importLegacyUnits } from './importUnits';
import { createProfileTools } from './profiles';
import { createSettingsTools, validFavorites } from './tools';
import type { SaveSetting, SaveUnit } from './SettingEditor';

const path = '/api/v1/settings/snapshot' satisfies keyof paths;
type Status = 'settingsLoading' | 'settingsFailed' | 'settingsUnsupported';

function validSnapshot(data: SettingsSnapshot) {
  const text = (v: SettingsSnapshot['items'][string]['title']) =>
    [v.ko, v.en, v.zh].every(s => typeof s === 'string');
  const validValue = (value: unknown) => typeof value === 'string' || Number.isSafeInteger(value);
  const validItem = (name: string) => {
    const item = data.items[name];
    return item && text(item.title) && text(item.description) && validValue(item.default)
      && Array.isArray(item.unit_sentinels)
      && (!item.options || [item.options.ko, item.options.en, item.options.zh]
        .every(list => Array.isArray(list) && list.every(label => typeof label === 'string')));
  };
  if (data.favorites !== undefined && !validFavorites(data.favorites)) return false;
  if (data.unit_indices !== undefined || data.unit_cycle !== undefined) {
    const { unit_cycle: cycle, unit_indices: units } = data;
    if (!Array.isArray(cycle) || cycle[0] !== 1
      || !cycle.every((v, i) => Number.isSafeInteger(v) && (!i || v > cycle[i - 1]))
      || !units || typeof units !== 'object' || Array.isArray(units)
      || !Object.entries(units).every(([name, index]) => validItem(name)
        && Number.isInteger(index) && index >= 0 && index < cycle.length)) return false;
  }
  if (data.versions !== undefined && (!data.versions || typeof data.versions !== 'object' || Array.isArray(data.versions)
    || !Object.entries(data.versions).every(([name, version]) => validItem(name)
      && typeof version === 'string' && !!version && validValue(data.values[name])
      && typeof data.values[name] === typeof data.items[name].default))) return false;
  return (typeof data.is_metric === 'boolean' || data.is_metric === null)
    && Object.values(data.values).every(validValue)
    && data.categories.every(c => text(c.labels) && c.groups.every(g => text(g.labels)
      && g.sections.every(s => (!s.labels || text(s.labels)) && s.items.every(validItem))));
}

// One read per visit. Moving within settings or refining a search reuses that read.
export function createSettingsSource(wanted: () => boolean, auditOpen: () => boolean) {
  const [capabilities, setCapabilities] = createSignal<Capabilities>();
  const [snapshot, setSnapshot] = createSignal<SettingsSnapshot>();
  const [status, setStatus] = createSignal<Status>();
  const active = createMemo(wanted);
  const [saving, setSaving] = createSignal(false);
  let visit: AbortController | undefined;
  let writing: Promise<unknown> | undefined;

  async function catalog(signal?: AbortSignal, options: { timeoutMs?: number } = {}) {
    const data = await apiJson('get', path, { signal, ...options });
    signal?.throwIfAborted();
    if (!validSnapshot(data)) throw new Error('Invalid settings snapshot');
    return data;
  }

  async function sync(signal: AbortSignal, options?: { timeoutMs?: number }) {
    const data = await catalog(signal, options);
    if (!supportsFeature(capabilities(), 'update_setting')) delete data.versions;
    if (!supportsFeature(capabilities(), 'update_setting_unit')) {
      delete data.unit_indices;
      delete data.unit_cycle;
    } else if (!snapshot() && supportsFeature(capabilities(), 'import_setting_units')) {
      await importLegacyUnits(data, signal);
      signal.throwIfAborted();
    }
    if (!supportsFeature(capabilities(), 'set_setting_favorite')) delete data.can_customize;
    setSnapshot(data);
    setStatus(undefined);
    return data;
  }

  const profiles = createProfileTools(capabilities, snapshot, sync);

  async function refresh(controller: AbortController) {
    // A quick return to Settings must not race a write already sent on the previous visit.
    if (writing) await writing;
    if (controller !== visit) return;
    try {
      return await sync(controller.signal);
    } catch {
      if (controller === visit) {
        setSnapshot(undefined);
        setStatus('settingsFailed');
      }
    }
  }

  createEffect(() => active() && capabilities(), features => {
    setSnapshot(undefined);
    setStatus(undefined);
    if (!features) return;
    if (!supportsFeature(features, 'settings_snapshot')) {
      setStatus('settingsUnsupported');
      return;
    }
    const controller = visit = new AbortController();
    setStatus('settingsLoading');
    void refresh(controller);
    return () => {
      profiles.close();
      visit = undefined;
      controller.abort();
    };
  });

  const tools = createSettingsTools(capabilities, snapshot, auditOpen, saving, favorites =>
    setSnapshot(prev => prev && { ...prev, favorites }));

  const save: SaveSetting = async (name, value, version) => {
    const controller = visit;
    if (!controller || writing || tools.busy() || snapshot()?.versions?.[name] !== version) return 'failed';
    setSaving(true);
    const request = updateSetting({ name, value, expected_version: version });
    writing = request;
    const result = await request;
    writing = undefined;
    const data = await refresh(controller);
    setSaving(false);
    if (!data) return 'unknown';
    if (typeof result === 'string') return result;
    if (!data.versions?.[name]) return 'unknown';
    if (data.versions[name] !== result.version || data.values[name] !== value) return 'conflict';
    return result.history_failed ? 'historyFailed' : 'saved';
  };

  const saveUnit: SaveUnit = async (name, index, expected) => {
    const controller = visit;
    const units = snapshot()?.unit_indices;
    if (!controller || writing || tools.busy() || !units || (units[name] ?? 0) !== expected) return false;
    setSaving(true);
    const request = apiJson('patch', '/api/v1/settings/unit', { body: { name, index, expected_index: expected } })
      .then(saved => saved?.name === name && saved.index === index, () => false);
    writing = request;
    const saved = await request;
    writing = undefined;
    if (controller === visit && saved) {
      setSnapshot(prev => {
        if (!prev?.unit_indices) return prev;
        const next = { ...prev.unit_indices };
        if (index) next[name] = index;
        else delete next[name];
        return { ...prev, unit_indices: next };
      });
    } else if (!saved) await refresh(controller);
    setSaving(false);
    return saved;
  };
  function reload() {
    if (visit) void refresh(visit);
  }
  return { capabilities, setCapabilities, snapshot, status, save, saveUnit, tools, profiles, catalog, reload };
}
