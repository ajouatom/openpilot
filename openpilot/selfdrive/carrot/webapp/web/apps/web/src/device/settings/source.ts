import { createEffect, createMemo, createSignal } from 'solid-js';
import { supportsFeature, type Capabilities, type SettingsSnapshot, type paths } from '@carrot/protocol';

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
  return (typeof data.is_metric === 'boolean' || data.is_metric === null)
    && Object.values(data.values).every(validValue)
    && data.categories.every(c => text(c.labels) && c.groups.every(g => text(g.labels)
      && g.sections.every(s => (!s.labels || text(s.labels)) && s.items.every(validItem))));
}

async function readSettings(signal: AbortSignal): Promise<SettingsSnapshot> {
  const response = await fetch(new URL(path, location.origin), {
    mode: 'same-origin', credentials: 'omit', redirect: 'error', cache: 'no-store', referrerPolicy: 'no-referrer', signal,
  });
  if (!response.ok) throw new Error('Settings unavailable');
  const data: SettingsSnapshot = await response.json();
  if (!validSnapshot(data)) throw new Error('Invalid settings snapshot');
  return data;
}

// One read per visit. Moving within settings or refining a search reuses that read.
export function createSettingsSource(wanted: () => boolean) {
  const [capabilities, setCapabilities] = createSignal<Capabilities>();
  const [snapshot, setSnapshot] = createSignal<SettingsSnapshot>();
  const [status, setStatus] = createSignal<Status>();
  const active = createMemo(wanted);
  createEffect(() => active() && capabilities(), features => {
    setSnapshot(undefined);
    setStatus(undefined);
    if (!features) return;
    if (!supportsFeature(features, 'settings_snapshot')) {
      setStatus('settingsUnsupported');
      return;
    }
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 5000);
    let disposed = false;
    setStatus('settingsLoading');
    void readSettings(controller.signal).then(data => {
      if (disposed) return;
      setSnapshot(data);
      setStatus(undefined);
    }, () => {
      if (!disposed) setStatus('settingsFailed');
    }).finally(() => clearTimeout(timeout));
    return () => {
      disposed = true;
      clearTimeout(timeout);
      controller.abort();
    };
  });
  return { setCapabilities, snapshot, status };
}
