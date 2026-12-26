import { createEffect, createMemo, createSignal } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type GitCommit, type SettingsSnapshot, type SystemSnapshot } from '@carrot/protocol';
import { catalogLinks } from '../settings/queries';
import { needsRestart } from '../update/describe';
import type { UpdateSource } from '../update/source';

/** What the user should know beside the finished jobs. It stays until it no longer holds or the user clears it. */
export type News = { id: string } & (
  | { kind: 'restart' }
  /** Commits ready to install. */
  | { kind: 'update'; before: string; after: string; count: number; commits: readonly GitCommit[] }
  /** What an update did to the list of settings, as this browser last saw it. */
  | { kind: 'settings'; added: readonly string[]; removed: readonly string[] }
);

type Started = Pick<SystemSnapshot, 'software' | 'failed_fields'>;

/** The software in use against the files. One answer for each state of the files, shared by a page that reads the system. */
function createRestart(features: () => Capabilities | undefined, updates: UpdateSource, shared: () => Started | 'reading' | undefined) {
  const [started, setStarted] = createSignal<Started>();
  let answered: unknown;
  createEffect(() => ({ caps: features(), report: updates.report(), page: shared() }), ({ caps, report, page }) => {
    if (!report || page === 'reading') return;
    if (page) {
      answered = report;
      setStarted(page);
      return;
    }
    if (answered === report || !supportsFeature(caps, 'system_status')) return;
    const request = new AbortController();
    void apiJson('get', '/api/v1/system/status', { signal: request.signal, timeoutMs: 6000 }).then(data => {
      if (request.signal.aborted) return;
      answered = report;
      setStarted(data);
    }, () => undefined);
    return () => request.abort();
  });
  return () => {
    const report = updates.report();
    const software = started();
    return !!report && !!software && needsRestart(software, report);
  };
}

const storageKey = 'cw-device-settings-known-v1';
type Known = { names: string[]; added: string[]; removed: string[]; at: number };
const isNames = (value: unknown): value is string[] => Array.isArray(value) && value.every(name => typeof name === 'string');

function readKnown(): Known | undefined {
  try {
    const data = JSON.parse(localStorage.getItem(storageKey) ?? 'null');
    if (data && [data.names, data.added, data.removed].every(isNames) && Number.isFinite(data.at)) return data;
  } catch { /* Without storage there is nothing to compare with. */ }
}

function createSettingsNews(snapshot: () => SettingsSnapshot | undefined) {
  const [known, setKnown] = createSignal(readKnown());
  createEffect(snapshot, data => {
    if (!data) return;
    const names = [...catalogLinks(data).keys()];
    const before = readKnown();
    const added = before ? names.filter(name => !before.names.includes(name)) : [];
    const removed = before ? before.names.filter(name => !names.includes(name)) : [];
    if (before && !added.length && !removed.length) return;
    const next = { names, added, removed, at: Date.now() };
    try { localStorage.setItem(storageKey, JSON.stringify(next)); } catch { return; }
    setKnown(next);
  });
  return known;
}

export function createNews(features: () => Capabilities | undefined, updates: UpdateSource, shared: () => Started | 'reading' | undefined,
  snapshot: () => SettingsSnapshot | undefined) {
  const restart = createRestart(features, updates, shared);
  const settings = createSettingsNews(snapshot);
  return createMemo<News[]>(() => {
    const head = updates.report()?.head;
    const update = updates.notice();
    const change = settings();
    return [
      ...(restart() && head ? [{ kind: 'restart' as const, id: 'restart:' + head }] : []),
      ...(update ? [{ kind: 'update' as const, id: 'update:' + update.after, ...update }] : []),
      ...(change && (change.added.length || change.removed.length)
        ? [{ kind: 'settings' as const, id: 'settings:' + change.at, added: change.added, removed: change.removed }] : []),
    ];
  });
}
