import { createSignal, onCleanup } from 'solid-js';
import { apiJson, HttpError, supportsFeature, type Capabilities, type DashcamRoute, type DashcamSegment } from '@carrot/protocol';

import type { UploadSource } from './upload/session';
import { routeId, segmentId, segmentPage, type Order, type SegmentSelection } from './snapshot';
import { createPages } from './pages';

const sortKey = 'cw-logs-segment-sort-v1';

function savedOrder(): Order {
  try { return localStorage.getItem(sortKey) === 'desc' ? 'desc' : 'asc'; } catch { return 'asc'; }
}

// In all mode the set contains exclusions, including after a page or sort change.
type Selection = { revision: string; all: boolean; ids: Set<string> };

export function createLogCatalog(features: Capabilities, initialSort?: string | null) {
  const supported = supportsFeature(features, 'read_dashcam_routes') && supportsFeature(features, 'read_dashcam_segments');
  const canPlay = supportsFeature(features, 'read_dashcam_sources') && supportsFeature(features, 'read_dashcam_file');
  const canDownload = supportsFeature(features, 'preview_dashcam_download') && supportsFeature(features, 'download_dashcam');
  const [download, setDownload] = createSignal<SegmentSelection>();
  const [upload, setUpload] = createSignal<UploadSource>();
  const canUpload = (['preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload', 'cancel_job'] as const)
    .every(feature => supportsFeature(features, feature));
  const [trip, setTrip] = createSignal<DashcamRoute>();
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
    return segments.load((offset, limit, signal) => segmentPage(route.route, sort, offset, limit, signal), restart);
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

  function capture(item?: DashcamSegment): SegmentSelection | undefined {
    const route = expanded()?.route;
    const revision = segments.page()?.revision;
    const value = selection();
    if (!route || !revision || (item ? !segments.has(item.segment) : !selectedCount())) return;
    const ids = item ? [item.segment] : Array.from(value?.ids ?? []);
    return {
      route, revision, count: item ? 1 : selectedCount(), all: !item && !!value?.all,
      ids: ids.map(name => name.slice(route.length + 2)),
    };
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
  onCleanup(() => recentRequest?.abort());

  return {
    canDownload, download, openDownload: (item?: DashcamSegment) => setDownload(capture(item)),
    closeDownload: () => setDownload(undefined),
    canUpload, upload, openUpload: (item?: DashcamSegment) => setUpload(capture(item)),
    sendRecent: () => setUpload({ recent: 2 }), closeUpload: () => setUpload(undefined),
    trip, openTrip: () => setTrip(expanded()), closeTrip: () => setTrip(undefined),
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
