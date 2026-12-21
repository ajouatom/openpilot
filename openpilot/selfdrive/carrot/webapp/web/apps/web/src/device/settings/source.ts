import { createEffect, createMemo, createSignal } from 'solid-js';
import { apiJson, supportsFeature, updateSetting, type Capabilities, type SettingsSnapshot, type paths } from '@carrot/protocol';
import { createProfileTools } from './profiles';
import { createSettingsTools, validFavorites } from './tools';
import type { SaveSetting } from './NumberEditor';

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
  if (data.versions !== undefined && (!data.versions || typeof data.versions !== 'object' || Array.isArray(data.versions)
    || !Object.entries(data.versions).every(([name, version]) => validItem(name)
      && typeof version === 'string' && !!version && Number.isSafeInteger(data.values[name])))) return false;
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
  let writing: ReturnType<typeof updateSetting> | undefined;

  async function sync(signal: AbortSignal, options: { timeoutMs?: number } = {}) {
    const data = await apiJson('get', path, { signal, ...options });
    signal.throwIfAborted();
    if (!validSnapshot(data)) throw new Error('Invalid settings snapshot');
    if (!supportsFeature(capabilities(), 'update_setting')) delete data.versions;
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
    writing = updateSetting({ name, value, expected_version: version });
    const result = await writing;
    writing = undefined;
    const data = await refresh(controller);
    setSaving(false);
    if (!data) return 'unknown';
    if (typeof result === 'string') return result;
    if (!data.versions?.[name]) return 'unknown';
    return data.versions[name] === result.version && data.values[name] === value ? 'saved' : 'conflict';
  };
  return { capabilities, setCapabilities, snapshot, status, save, tools, profiles };
}
