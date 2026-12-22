import { createSignal, onCleanup, onSettled } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type Capabilities, type DashcamRoute, type DashcamSegment } from '@carrot/protocol';

type Order = 'asc' | 'desc';
type Page<T> = { revision: string; total: number; items: T[] };
type FetchPage<T> = (offset: number, limit: number, signal: AbortSignal) => Promise<Page<T>>;
const sortKey = 'cw-logs-segment-sort-v1';

function savedOrder(): Order {
  try { return localStorage.getItem(sortKey) === 'desc' ? 'desc' : 'asc'; } catch { return 'asc'; }
}

function createPages<T>(limit: number, id: (item: T) => string, invalidate: () => void) {
  const [page, setPage] = createSignal<Page<T>>();
  const [loading, setLoading] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const seen = new Set<string>();
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  function clear() {
    request?.abort();
    request = undefined;
    seen.clear();
    setPage(undefined);
    setFailed(false);
    setLoading(false);
  }

  async function load(fetchPage: FetchPage<T>, restart = false) {
    if (restart) clear();
    const previous = restart ? undefined : page();
    const offset = previous?.items.length ?? 0;
    if (request || (previous && offset >= previous.total)) return;
    const active = request = new AbortController();
    setLoading(true);
    setFailed(false);
    try {
      const next = await fetchPage(offset, limit, active.signal);
      if (active.signal.aborted) return;
      if (!next || typeof next.revision !== 'string' || !next.revision || !Number.isSafeInteger(next.total)
        || next.total < 0 || !Array.isArray(next.items)) throw new HttpError('invalid');
      // Offsets are only meaningful within a single snapshot.
      if (previous && (previous.revision !== next.revision || previous.total !== next.total)) {
        seen.clear();
        setPage(undefined);
        invalidate();
        throw new HttpError('invalid');
      }
      if (next.items.length > limit || offset + next.items.length > next.total
        || (!next.items.length && offset < next.total)) throw new HttpError('invalid');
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

function validTime(item: DashcamRoute | DashcamSegment) {
  return Number.isFinite(item.start) && item.start >= 0 && Number.isFinite(item.end) && item.end >= 0
    && typeof item.video === 'boolean';
}

function routeId(item: DashcamRoute) {
  if (!validTime(item) || typeof item.route !== 'string' || !item.route || !Number.isSafeInteger(item.count)
    || item.count < 1 || typeof item.cover !== 'string' || !item.cover) throw new HttpError('invalid');
  return item.route;
}

function segmentId(item: DashcamSegment) {
  if (!validTime(item) || typeof item.segment !== 'string' || !item.segment || !Number.isSafeInteger(item.index)
    || item.index < 0) throw new HttpError('invalid');
  return item.segment;
}

// In all mode the set contains exclusions, including after a page or sort change.
type Selection = { revision: string; all: boolean; ids: Set<string> };

export function createLogCatalog(features: Capabilities, initialSort?: string | null) {
  const supported = supportsFeature(features, 'read_dashcam_routes') && supportsFeature(features, 'read_dashcam_segments');
  const canPlay = supportsFeature(features, 'read_dashcam_sources') && supportsFeature(features, 'read_dashcam_file');
  const [player, setPlayer] = createSignal<DashcamSegment>();
  const canRead = supportsFeature(features, 'read_dashcam_recent');
  const canMark = canRead && supportsFeature(features, 'mark_dashcam_recent');
  const [expanded, setExpanded] = createSignal<DashcamRoute>();
  const [order, changeOrder] = createSignal<Order>(initialSort === 'newest' ? 'desc' : initialSort === 'oldest' ? 'asc' : savedOrder());
  const [recent, setRecent] = createSignal('');
  const [recentError, setRecentError] = createSignal(false);
  const [markingRecent, setMarkingRecent] = createSignal(false);
  let recentRequest: AbortController | undefined;
  const [selections, setSelections] = createSignal(new Map<string, Selection>());
  const segments = createPages(20, segmentId, () => saveSelection(undefined));
  const routes = createPages(6, routeId, collapse);

  function collapse() {
    segments.clear();
    // Retain checks for unchanged trips. selection() validates the segment revision on reopen.
    setExpanded(undefined);
  }

  function loadRoutes(restart = false) {
    if (!supported) return;
    return routes.load((offset, limit, signal) => apiJson('get', '/api/v1/logs/routes', {
      query: { offset, limit }, signal,
    }), restart);
  }

  function loadSegments(route = expanded(), sort = order(), restart = false) {
    if (!supported || !route) return;
    return segments.load((offset, limit, signal) => apiJson('get', '/api/v1/logs/routes/{route}/segments', {
      path: { route: route.route }, query: { offset, limit, order: sort }, signal,
    }), restart);
  }

  function toggleRoute(route: DashcamRoute) {
    if (!routes.has(route.route)) return;
    const next = route.route === expanded()?.route ? undefined : route;
    setExpanded(next);
    if (next) void loadSegments(next, order(), true);
    else segments.clear();
  }

  function setOrder(next: Order) {
    if (next === order()) return;
    changeOrder(next);
    try { localStorage.setItem(sortKey, next); } catch { /* Tab only. */ }
    void loadSegments(expanded(), next, true);
  }

  function selection() {
    const route = expanded();
    const value = route && selections().get(route.route);
    return value && value.revision === segments.page()?.revision ? value : undefined;
  }

  function saveSelection(value: Selection | undefined) {
    const route = expanded();
    if (!route) return;
    setSelections(previous => {
      const next = new Map(previous);
      if (value) next.set(route.route, value);
      else next.delete(route.route);
      return next;
    });
  }

  function selectedCount() {
    const value = selection();
    return value?.all ? segments.total() - value.ids.size : value?.ids.size ?? 0;
  }

  function allSelected(): boolean | 'mixed' {
    const count = selectedCount();
    return count === 0 ? false : count === segments.total() ? true : 'mixed';
  }

  function selected(item: DashcamSegment) {
    const value = selection();
    return !!value && value.all !== value.ids.has(item.segment);
  }

  function toggleSegment(item: DashcamSegment) {
    const page = segments.page();
    if (!page || !segments.has(item.segment)) return;
    const current = selection();
    const ids = new Set<string>(current?.ids);
    if (!ids.delete(item.segment)) ids.add(item.segment);
    saveSelection({ revision: page.revision, all: current?.all ?? false, ids });
  }

  function toggleAll() {
    const page = segments.page();
    if (page?.total) saveSelection(allSelected() === true ? undefined : { revision: page.revision, all: true, ids: new Set() });
  }

  async function updateRecent(item?: DashcamSegment) {
    if (!supported || !canRead || (item && (!canMark || markingRecent() || !segments.has(item.segment)))) return;
    recentRequest?.abort();
    const { signal } = recentRequest = new AbortController();
    setMarkingRecent(!!item);
    setRecentError(false);
    try {
      const data = item
        ? await apiJson('patch', '/api/v1/logs/recent', { signal, body: { segment: item.segment } })
        : await apiJson('get', '/api/v1/logs/recent', { signal });
      if (signal.aborted) return;
      if (typeof data?.segment !== 'string' || (item && data.segment !== item.segment)) throw new HttpError('invalid');
      setRecent(data.segment);
    } catch {
      if (!signal.aborted) setRecentError(true);
    } finally {
      if (!signal.aborted) setMarkingRecent(false);
    }
  }

  function refresh() {
    collapse();
    setRecent('');
    void loadRoutes(true);
    void updateRecent();
  }
  onSettled(refresh);
  onCleanup(() => recentRequest?.abort());

  return {
    canPlay, player, play: (item: DashcamSegment) => setPlayer(item), closePlayer: () => setPlayer(undefined),
    supported, canMark, expanded, toggleRoute, order, setOrder, refresh,
    routes: routes.items, routeTotal: routes.total, loadingRoutes: routes.loading, routeError: routes.failed,
    hasMoreRoutes: routes.more, loadRoutes: () => loadRoutes(),
    segments: segments.items, segmentTotal: segments.total, loadingSegments: segments.loading, segmentError: segments.failed,
    hasMoreSegments: segments.more, loadSegments: () => loadSegments(),
    selected, selectedCount, allSelected, toggleSegment, toggleAll,
    recent, recentError, markingRecent, markRecent: (item: DashcamSegment) => updateRecent(item),
  };
}

export type LogCatalog = ReturnType<typeof createLogCatalog>;
