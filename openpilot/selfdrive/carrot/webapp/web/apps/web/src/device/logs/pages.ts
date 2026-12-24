import { createSignal, onCleanup } from 'solid-js';
import { HttpError } from '@carrot/protocol';
import { validatePage, type Page } from './snapshot';

type FetchPage<T> = (offset: number, limit: number, signal: AbortSignal) => Promise<Page<T>>;

export function createPages<T>(limit: number, id: (item: T) => string, invalidate?: () => void) {
  const [page, setPage] = createSignal<Page<T>>();
  const [loading, setLoading] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const seen = new Set<string>();
  let request: AbortController | undefined;
  let pending: Promise<void> | undefined;
  onCleanup(() => request?.abort());

  function clear() {
    request?.abort();
    request = undefined;
    seen.clear();
    setPage(undefined);
    setFailed(false);
    setLoading(false);
  }

  /** Settles with the request in flight, so an action can wait for the first page. */
  function load(fetchPage: FetchPage<T>, restart = false) {
    if (restart) clear();
    if (!request) pending = read(fetchPage, restart ? undefined : page());
    return pending;
  }

  async function read(fetchPage: FetchPage<T>, previous: Page<T> | undefined) {
    const offset = previous?.items.length ?? 0;
    if (previous && offset >= previous.total) return;
    const active = request = new AbortController();
    setLoading(true);
    setFailed(false);
    try {
      const next = await fetchPage(offset, limit, active.signal);
      if (active.signal.aborted) return;
      validatePage(next, offset, limit, previous, () => {
        seen.clear();
        setPage(undefined);
        invalidate?.();
      });
      const ids = next.items.map(id);
      if (new Set(ids).size !== ids.length || ids.some(key => seen.has(key))) throw new HttpError('invalid');
      for (const key of ids) seen.add(key);
      const items = previous ? previous.items.concat(next.items) : next.items;
      setPage({ ...next, items });
    } catch {
      if (!active.signal.aborted) setFailed(true);
    } finally {
      if (request === active) {
        request = undefined;
        setLoading(false);
      }
    }
  }

  const items = () => page()?.items ?? [];
  const total = () => page()?.total ?? 0;
  return { page, items, total, loading, failed, more: () => items().length < total(), has: (key: string) => seen.has(key), load, clear };
}
