import { createEffect, createMemo, createSignal } from 'solid-js';
import { apiJson, type paths, type SettingChange, type SettingsHistory } from '@carrot/protocol';

const path = '/api/v1/settings/history' satisfies keyof paths;
const faults = ['unreadable', 'unlinked', 'altered'];

const count = (value: unknown) => Number.isSafeInteger(value) && (value as number) >= 0;

export function validChanges(rows: SettingChange[]) {
  const value = (v: unknown) => typeof v === 'string' || Number.isSafeInteger(v);
  return Array.isArray(rows) && rows.every(entry => typeof entry.name === 'string' && value(entry.prev) && value(entry.next)
    && typeof entry.source === 'string' && Number.isSafeInteger(entry.ts));
}

function validCheck({ checked, broken_at: at, reason }: SettingsHistory['check']) {
  return count(checked) && (at === null ? reason === null : count(at) && at > 0 && faults.includes(reason ?? ''));
}

async function read(name: string | undefined, signal: AbortSignal) {
  const data = await apiJson('get', path, { signal, query: name ? { name, limit: 500 } : { limit: 500 } });
  signal.throwIfAborted();
  if (!validChanges(data.changes) || !count(data.total) || data.total < data.changes.length
    || !Array.isArray(data.sources) || !data.sources.every(source => typeof source === 'string')
    || !validCheck(data.check) || typeof data.recorded !== 'boolean'
    || !Array.isArray(data.restarts) || !data.restarts.every(row => count(row.ts) && validCheck(row.check)))
    throw new Error('Invalid settings history');
  return data;
}

/** Read again whenever the key changes. The rows on screen stay until the new answer arrives. */
export function createHistory(request: () => { key: string; name?: string } | undefined) {
  const [data, setData] = createSignal<{ name?: string; history: SettingsHistory }>();
  const [status, setStatus] = createSignal<'loading' | 'failed'>();
  const [attempt, setAttempt] = createSignal(0);
  const target = createMemo(() => {
    const wanted = request();
    return wanted && JSON.stringify([wanted.name ?? null, wanted.key, attempt()]);
  });
  createEffect(target, wanted => {
    if (!wanted) return;
    const name = (JSON.parse(wanted) as [string | null])[0] ?? undefined;
    const controller = new AbortController();
    setStatus('loading');
    setData(previous => previous?.name === name ? previous : undefined);
    void read(name, controller.signal).then(history => {
      setData({ name, history });
      setStatus(undefined);
    }).catch(() => {
      if (controller.signal.aborted) return;
      setData(undefined);
      setStatus('failed');
    });
    return () => controller.abort();
  });
  return { data: () => data()?.history, status, reload: () => setAttempt(n => n + 1) };
}
export type History = ReturnType<typeof createHistory>;
