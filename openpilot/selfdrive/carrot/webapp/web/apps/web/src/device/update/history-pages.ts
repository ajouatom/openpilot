import { createSignal, onSettled } from 'solid-js';
import type { HistorySession } from './history-session';
import type { labels } from './labels';
import { HistoryConflict, type UpdateSource } from './source';

export function createHistory(source: UpdateSource, session: HistorySession, t: () => typeof labels.ko) {
  const [results, setResults] = createSignal(session.results);
  const [loading, setLoading] = createSignal(!session.results);
  const [failed, setFailed] = createSignal(false);
  const commits = () => results()?.commits ?? [];
  const [days, setDays] = createSignal(session.days);
  let active: AbortController | undefined;
  let timer: number | undefined;

  function cancel() {
    window.clearTimeout(timer);
    active?.abort();
    active = undefined;
  }
  onSettled(() => {
    if (!session.results) void load();
    return cancel;
  });

  function save(value: HistorySession['results']) {
    session.results = value;
    setResults(value);
  }

  async function load() {
    const previous = session.results;
    if (active || previous?.next === null) return;
    const controller = active = new AbortController();
    setLoading(true);
    setFailed(false);
    try {
      if (session.refresh) {
        const report = await source.retry();
        if (active !== controller || session !== source.historySession()) return;
        if (!report) throw new Error('Status unavailable');
        session.refresh = false;
      }
      const { query, date } = session.view;
      const page = await source.history({ query: query.trim(), date, head: session.head,
        offset: previous?.next ?? 0, cursor: previous?.cursor }, controller);
      if (active !== controller || session !== source.historySession()) return;
      const rows = page.commits.map(item => ({ ...item, committedAt: item.committed_at }));
      const commits = previous ? previous.commits.concat(rows) : rows;
      const more = page.next_offset != null;
      if (!query.trim() && !date && !(session.total && session.total.count >= commits.length)) {
        session.total = { count: commits.length, more };
      }
      session.days = [...new Set([...session.days, ...rows.map(item => item.committed_at.slice(0, 10))])].sort().reverse();
      setDays(session.days);
      save({ commits, next: page.next_offset ?? null, cursor: page.next_cursor ?? undefined });
    } catch (error) {
      if (active !== controller) return;
      if (error instanceof HistoryConflict) {
        save(undefined);
        session.total = undefined;
        session.view.scrollTop = 0;
        session.refresh = true;
      }
      setFailed(true);
    } finally {
      if (active === controller) {
        active = undefined;
        setLoading(false);
      }
    }
  }

  function filter() {
    cancel();
    save(undefined);
    setFailed(false);
    setLoading(true);
    timer = window.setTimeout(load, session.view.query ? 200 : 0);
  }

  const amount = (count: number, more: boolean) => count + (more ? '+' : '');
  const status = () => {
    if (failed()) return t().historyError;
    if (loading() && !results()) return t().loadingHistory;
    const next = results()?.next != null;
    const shown = commits().length;
    const total = session.total ? amount(Math.max(session.total.count, shown), session.total.more) : amount(shown, next);
    return amount(shown, next) + ' / ' + total + (session.shallow ? ' · ' + t().shallow : '');
  };
  return { commits, days, filter, status, loading, retry: () => failed() ? t().retry : undefined,
    more: () => results()?.next != null, load };
}
