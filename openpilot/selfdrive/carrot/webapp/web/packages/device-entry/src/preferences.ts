import { createEffect, createSignal } from 'solid-js';
import {
  apiJson, supportsFeature, type Capabilities, type WebPreferences, type WebPreferencesPatch, type paths,
} from '@carrot/protocol';

const path = '/api/v1/web-settings' satisfies keyof paths;
type Status = 'loading' | 'ready' | 'saving' | 'saved' | 'loadError' | 'saveError';

function valid(data: WebPreferences) {
  // Additional preference groups are validated by the consuming feature.
  return !!data && typeof data === 'object'
    && ['', 'ko', 'en', 'zh'].includes(data.web_language)
    && typeof data.web_sound_enabled === 'boolean'
    && typeof data.web_sound_volume === 'string' && /^(0\.\d{2}|1\.00)$/.test(data.web_sound_volume)
    && ['normal', 'fit', 'crop'].includes(data.vision_display_mode)
    && typeof data.replay_hud_visible === 'boolean'
    && ['events', 'graphs', 'sensors', 'advanced'].includes(data.replay_insights_tab);
}

async function read(signal: AbortSignal) {
  const result = await apiJson('get', path, { signal }).catch(() => undefined);
  return result && valid(result) ? result : undefined;
}

export function createPreferences(features: () => Capabilities | undefined) {
  const supported = () => supportsFeature(features(), 'read_preferences');
  const writable = () => supported() && supportsFeature(features(), 'update_preferences');
  const [data, setData] = createSignal<WebPreferences>();
  const [status, setStatus] = createSignal<Status>('loading');
  const [lastField, setLastField] = createSignal<keyof WebPreferences>();
  let reading: AbortController | undefined;
  let writing: AbortController | undefined;

  function refresh() {
    if (!supported() || writing) return;
    reading?.abort();
    const request = reading = new AbortController();
    setLastField(undefined);
    setStatus('loading');
    void read(request.signal).then(result => {
      if (reading !== request) return;
      reading = undefined;
      setData(result);
      setStatus(result ? 'ready' : 'loadError');
    });
  }

  createEffect(features, () => {
    setData(undefined);
    setLastField(undefined);
    setStatus('loading');
    if (!supported()) return;
    refresh();
    const resume = () => { if (!document.hidden) refresh(); };
    document.addEventListener('visibilitychange', resume);
    return () => {
      document.removeEventListener('visibilitychange', resume);
      reading?.abort();
      reading = undefined;
      writing?.abort();
      writing = undefined;
    };
  });

  function save<K extends keyof WebPreferences>(key: K, value: WebPreferences[K]) {
    return saveFields({ [key]: value });
  }

  // A swap or reset must reach the server as one patch. Compare every
  // submitted field with the receipt before reporting success.
  async function saveFields(body: WebPreferencesPatch): Promise<boolean> {
    const current = data();
    const fields = Object.keys(body) as (keyof WebPreferences)[];
    if (!fields.length || writing || !writable() || !current || !valid({ ...current, ...body })) return false;
    const matches = (result?: WebPreferences) => !!result && valid(result)
      && fields.every(key => result[key] === body[key]);
    reading?.abort();
    reading = undefined;
    const request = writing = new AbortController();
    setLastField(() => fields[0]);
    setStatus('saving');
    let result = await apiJson('patch', path, { body, signal: request.signal }).catch(() => undefined);
    if (writing !== request) return false;
    // A missing or inconsistent receipt permits a read, never a second PATCH.
    if (!matches(result)) result = await read(request.signal);
    if (writing !== request) return false;
    writing = undefined;
    const confirmed = matches(result);
    setData(result);
    setStatus(confirmed ? 'saved' : 'saveError');
    return confirmed;
  }

  return { supported, writable, data, status, lastField, refresh, save, saveFields };
}

export type PreferencesSource = ReturnType<typeof createPreferences>;
