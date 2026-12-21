import { createSignal, onCleanup } from 'solid-js';
import type { GitCommit } from '@carrot/protocol';
import type { labels } from './labels';
import type { UpdateSource } from './source';

export function createHistory(source: UpdateSource, t: () => typeof labels.ko) {
  const [commits, setCommits] = createSignal<(GitCommit & { committedAt: string })[]>([]);
  const [next, setNext] = createSignal<number | null>(0);
  const [loading, setLoading] = createSignal(true);
  const [failed, setFailed] = createSignal(false);
  const [shallow, setShallow] = createSignal(source.report()?.shallow);
  let active: AbortController | undefined;
  let timer: number | undefined;
  let filters = { query: '', date: '' };

  function cancel() {
    window.clearTimeout(timer);
    active?.abort();
    active = undefined;
  }
  onCleanup(cancel);

  async function load() {
    const offset = next();
    const head = source.report()?.head;
    if (active || offset == null || !head) return;
    const controller = active = new AbortController();
    setLoading(true);
    setFailed(false);
    try {
      const page = await source.history({ ...filters, head, offset }, controller);
      if (active !== controller) return;
      const rows = page.commits.map(item => ({ ...item, committedAt: item.committed_at }));
      setCommits(previous => previous.concat(rows));
      setShallow(page.shallow);
      setNext(page.next_offset ?? null);
    } catch {
      if (active === controller) setFailed(true);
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
    setCommits([]);
    setNext(0);
    setFailed(false);
    setLoading(true);
    timer = window.setTimeout(load, query ? 200 : 0);
  }

  const status = () => failed() ? t().historyError : loading() ? t().loadingHistory
    : t().shown(commits().length) + (shallow() ? ' · ' + t().shallow : '');
  return { commits, filter, status, loading, retry: () => failed() ? t().retry : undefined,
    more: () => next() != null && next() !== 0, load };
}
