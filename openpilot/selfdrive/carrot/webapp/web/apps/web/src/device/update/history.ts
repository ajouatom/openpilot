import { createEffect, createSignal, onCleanup } from 'solid-js';
import type { GitCommit, UpdateReport } from '@carrot/protocol';
import type { labels } from './labels';
import { HistoryConflict, type UpdateSource } from './source';

export function createHistory(source: UpdateSource, t: () => typeof labels.ko) {
  const [commits, setCommits] = createSignal<(GitCommit & { committedAt: string })[]>([]);
  const [next, setNext] = createSignal<number | null>(0);
  const [loading, setLoading] = createSignal(true);
  const [failed, setFailed] = createSignal(false);
  const [shallow, setShallow] = createSignal(source.report()?.shallow);
  let active: AbortController | undefined;
  let timer: number | undefined;
  let filters = { query: '', date: '' };
  let cursor: string | undefined;
  let base: UpdateReport | undefined;
  let refresh = false;

  function cancel() {
    window.clearTimeout(timer);
    active?.abort();
    active = undefined;
  }
  onCleanup(cancel);

  function reset() {
    base = undefined;
    cursor = undefined;
    setNext(0);
    setCommits([]);
  }

  async function load() {
    const offset = next();
    if (active || offset == null) return;
    const controller = active = new AbortController();
    setLoading(true);
    setFailed(false);
    try {
      if (refresh) {
        const report = await source.retry();
        if (active !== controller) return;
        if (!report) throw new Error('Status unavailable');
        refresh = false;
      }
      base ??= source.report();
      if (!base) throw new HistoryConflict();
      const page = await source.history({ ...filters, head: base.head, offset, cursor }, controller);
      if (active !== controller) return;
      cursor = page.next_cursor ?? undefined;
      const rows = page.commits.map(item => ({ ...item, committedAt: item.committed_at }));
      setCommits(previous => previous.concat(rows));
      setShallow(page.shallow);
      setNext(page.next_offset ?? null);
    } catch (error) {
      if (active !== controller) return;
      if (error instanceof HistoryConflict) {
        reset();
        refresh = true;
      }
      setFailed(true);
    } finally {
      if (active === controller) {
        active = undefined;
        setLoading(false);
      }
    }
  }

  function filter(query: string, date: string) {
    cancel();
    filters = { query: query.trim(), date };
    reset();
    setFailed(false);
    setLoading(true);
    timer = window.setTimeout(load, query ? 200 : 0);
  }

  // A check or install can finish while the history dialog remains open.
  createEffect(source.report, report => {
    if (base && (base.head !== report?.head || base.branch !== report.branch || base.shallow !== report.shallow)) {
      filter(filters.query, filters.date);
    }
  });

  const status = () => failed() ? t().historyError : loading() ? t().loadingHistory
    : t().shown(commits().length) + (shallow() ? ' · ' + t().shallow : '');
  return { commits, filter, status, loading, retry: () => failed() ? t().retry : undefined,
    more: () => next() != null && next() !== 0, load };
}
