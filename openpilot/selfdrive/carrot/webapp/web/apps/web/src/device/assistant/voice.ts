import { supportsFeature } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { catalogLinks, searchSettings } from '../settings/queries';
import type { createSettingsSource } from '../settings';
import { validToken } from './session';
import { assignSetting, direction, spokenTitle } from './voice-command';

export type PhoneSearch = { id: string; text: string; rows: ReturnType<typeof searchSettings> };
type VoiceHost = {
  settings: ReturnType<typeof createSettingsSource>;
  locale: () => Locale;
  search: () => string | PhoneSearch | undefined;
  show: (search: PhoneSearch) => void;
  navigate: (href: string) => void;
};

// MainActivity evaluates these methods synchronously, then polls result(id).
// Keep the Android nonce for the final write, including a repeated delivery.
export function installVoice(host: VoiceHost) {
  const replies = new Map<string, { expires: number; value: unknown }>();
  let busy = false;
  // Legacy WebView deadlines and lane-command repeat interval.
  const windowMs = 5000;
  const repeatMs = 10000;
  let lastDirection = -Infinity;
  let generation = 0;
  const invalidate = () => { generation++; };
  function start(id: string, expires: number, run: (current: () => boolean) => Promise<unknown>) {
    const now = Date.now();
    if (document.hidden || !validToken(id) || !Number.isSafeInteger(expires) || expires <= now || expires - now > windowMs) return false;
    if (replies.has(id)) return true;
    if (busy) return false;
    for (const [key, reply] of replies) if (reply.expires <= now) replies.delete(key);
    const page = location.href;
    const search = host.search();
    const epoch = generation;
    const current = () => epoch === generation && !document.hidden && Date.now() < expires
      && location.href === page && host.search() === search;
    const reply: { expires: number; value: unknown } = { expires, value: '' };
    replies.set(id, reply);
    busy = true;
    void run(current).then(result => { reply.value = result; }, () => { reply.value = 'unverified'; })
      .finally(() => { busy = false; });
    return true;
  }

  function change(name: string, value: number, id: string, expires: number, language?: string) {
    return start(id, expires, async current => {
      if (!supportsFeature(host.settings.capabilities(), 'assistant_settings')) return { status: 'unverified' };
      const result = await assignSetting(host.settings.catalog, name, value, id, expires, current, language);
      if (result.status === 'applied') host.settings.reload();
      return result;
    });
  }

  const bridge = Object.freeze({
    findSettings(text: string, id: string, expires: number) {
      if (typeof text !== 'string' || !text.trim() || text.length > 80) return false;
      return start(id, expires, async current => {
        const data = await host.settings.catalog();
        if (!current()) return 'unavailable';
        const rows = searchSettings(data, text, host.locale());
        host.show({ id, text, rows });
        const first = rows[0]?.name;
        return {
          status: 'found', total: rows.length,
          firstKo: first ? spokenTitle(data, first, 'ko') : '',
          firstEn: first ? spokenTitle(data, first, 'en') : '',
        };
      });
    },
    setResultValue(searchId: string, position: number, value: number, language: string, id: string, expires: number) {
      if (!validToken(searchId) || !Number.isSafeInteger(position) || position < 1 || !Number.isSafeInteger(value)
        || (language !== 'ko' && language !== 'en')) return false;
      const search = host.search();
      const name = typeof search === 'object' && search.id === searchId && search.rows[position - 1]?.name;
      return name ? change(name, value, id, expires, language) : start(id, expires, async () => ({ status: 'no_result' }));
    },
    setValue(name: string, value: number, id: string, expires: number) {
      if (typeof name !== 'string' || !name.trim() || name.length > 100 || !Number.isSafeInteger(value)) return false;
      return change(name, value, id, expires);
    },
    start(action: string, id: string, expires: number) {
      if (!['lane_left', 'lane_right', 'blinker_settings'].includes(action)) return false;
      return start(id, expires, async current => {
        if (action === 'blinker_settings') {
          const link = catalogLinks(await host.settings.catalog()).get('AutoBlinkerControl');
          if (!current() || !link) return 'unavailable';
          host.navigate(link);
          await new Promise(resolve => requestAnimationFrame(resolve));
          return location.pathname + location.search === link && !document.hidden ? 'opened' : 'unavailable';
        }
        if (Date.now() - lastDirection < repeatMs) return 'duplicate';
        if (!supportsFeature(host.settings.capabilities(), 'assistant_drive')) return 'unavailable';
        const sent = Date.now();
        const result = await direction(action, id, expires);
        if (result !== 'permission') lastDirection = sent;
        return result;
      });
    },
    result(id: string) { return replies.get(id)?.value ?? 'unverified'; },
  });

  const web = window as Window & { CarrotLocalVoice?: typeof bridge };
  web.CarrotLocalVoice = bridge;
  document.addEventListener('visibilitychange', invalidate);
  return () => {
    invalidate();
    document.removeEventListener('visibilitychange', invalidate);
    if (web.CarrotLocalVoice === bridge) delete web.CarrotLocalVoice;
  };
}
