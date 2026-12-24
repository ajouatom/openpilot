import { createSignal, onCleanup } from 'solid-js';
import { createMemory, HttpError } from '@carrot/protocol';
import { validatePage, type Page } from './snapshot';

type FetchPage<T> = (offset: number, limit: number, signal: AbortSignal) => Promise<Page<T>>;

export type PageMemory<T> = ReturnType<typeof createMemory<Page<T>>>;

export function createPages<T>(limit: number, id: (item: T) => string, invalidate?: () => void) {
  const [page, setPage] = createSignal<Page<T>>();
  const [loading, setLoading] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  // The rows are from the last visit. Their new reading is on its way.
  const [remembered, setRemembered] = createSignal(false);
  const seen = new Set<string>();
  let request: AbortController | undefined;
  let pending: Promise<void> | undefined;
  // The end of the remembered rows came into view meanwhile.
  let wanted: FetchPage<T> | undefined;
  onCleanup(() => request?.abort());

  function clear() {
    request?.abort();
    request = undefined;
    wanted = undefined;
    seen.clear();
    setPage(undefined);
    setFailed(false);
    setLoading(false);
    setRemembered(false);
  }

  /** Settles with the request in flight, so an action can wait for the first page. */
  function load(fetchPage: FetchPage<T>, restart = false, memory?: PageMemory<T>) {
    if (restart) clear();
    if (!request) pending = read(fetchPage, restart ? undefined : page(), memory);
    else if (remembered()) wanted = fetchPage;
    return pending;
  }

  async function read(fetchPage: FetchPage<T>, previous: Page<T> | undefined, memory: PageMemory<T> | undefined) {
    const offset = previous?.items.length ?? 0;
    if (previous && offset >= previous.total) return;
    const active = request = new AbortController();
    const first = previous ? undefined : memory;
    const last = first?.recall();
    const kept = last?.items.length ? last : undefined;
    const mark = first?.mark() ?? 0;
    if (kept) setPage(kept);
    setRemembered(!!kept);
    setLoading(!kept);
    setFailed(false);
    let latest: Page<T> | undefined;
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
      first?.keep(next, mark);
      // Equal rows stay as they are, with whatever was opened in them meanwhile.
      latest = kept && JSON.stringify(kept) === JSON.stringify(next) ? kept
        : { ...next, items: previous ? previous.items.concat(next.items) : next.items };
      if (latest !== kept) setPage(latest);
    } catch {
      if (active.signal.aborted) return;
      if (kept) setPage(undefined);
      setFailed(true);
    } finally {
      if (request === active) {
        request = undefined;
        setLoading(false);
        setRemembered(false);
        const more = wanted;
        wanted = undefined;
        if (more && latest) pending = read(more, latest, undefined);
      }
    }
  }

  const items = () => page()?.items ?? [];
  const total = () => page()?.total ?? 0;
  return { page, items, total, loading, failed, remembered, more: () => items().length < total(), has: (key: string) => seen.has(key), load, clear };
}
