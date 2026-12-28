import { createSignal, onCleanup } from 'solid-js';
import { apiJson, createMemory, supportsFeature, type Capabilities, type DashcamRoute } from '@carrot/protocol';

import { spanOf, type TimeSpan } from './download/by-time';
import type { UploadSource } from './upload/session';
import { routeId, type Order, type SegmentSelection } from './snapshot';
import { createPages, type PageMemory } from './pages';
import { createPlaylist } from './playlist';
import { createRecent } from './recent';
import { createSegments, type Selection } from './segments';

const sortKey = 'cw-logs-segment-sort-v1';
// The template's card puts segments beside the preview from this width.
const wideQuery = '(min-width: 900px)';

const memory: Record<Order, PageMemory<DashcamRoute>> = { asc: createMemory(), desc: createMemory() };

function savedOrder(): Order {
  try { return localStorage.getItem(sortKey) === 'asc' ? 'asc' : 'desc'; } catch { return 'desc'; }
}

/** `done` runs after the transfer was accepted, never when the dialog is dismissed. */
export type Transfer<T> = { source: T; label?: string; done?: () => void;
  /** Opened from one segment, so its files can also be saved one by one. */
  single?: boolean };

export function createLogCatalog(features: Capabilities, sort: () => Order, video: () => string | undefined) {
  const supported = supportsFeature(features, 'read_dashcam_routes') && supportsFeature(features, 'read_dashcam_segments');
  const canPlay = supportsFeature(features, 'read_dashcam_sources') && supportsFeature(features, 'read_dashcam_file');
  const canDownload = supportsFeature(features, 'preview_dashcam_download') && supportsFeature(features, 'download_dashcam');
  const canConvert = supportsFeature(features, 'dashcam_video');
  const [download, setDownload] = createSignal<Transfer<SegmentSelection>>();
  const [upload, setUpload] = createSignal<Transfer<UploadSource>>();
  const [sent, setSent] = createSignal<{ id: string; drive: boolean }>();
  const canUpload = (['preview_log_upload', 'start_log_upload', 'read_log_upload', 'retry_log_upload', 'cancel_job'] as const)
    .every(feature => supportsFeature(features, feature));
  const [trip, setTrip] = createSignal<DashcamRoute>();
  const [byTime, setByTime] = createSignal<{ span?: TimeSpan }>();
  const canRead = supportsFeature(features, 'read_dashcam_recent');
  const canMark = canRead && supportsFeature(features, 'mark_dashcam_recent');
  const [order, changeOrder] = createSignal<Order>(savedOrder());
  const history = createRecent(supported && canRead, canMark);
  const playback = createPlaylist(() => supported && canPlay ? video() : undefined, history.mark);
  const [selections, setSelections] = createSignal(new Map<string, Selection>());
  const routes = createPages(6, routeId);

  const media = window.matchMedia(wideQuery);
  const [wide, setWide] = createSignal(media.matches);
  const resize = () => setWide(media.matches);
  media.addEventListener('change', resize);
  onCleanup(() => media.removeEventListener('change', resize));

  function loadRoutes(restart = false) {
    if (!supported) return;
    return routes.load((offset, limit, signal) => apiJson('get', '/api/v1/logs/routes', {
      query: { offset, limit, order: sort() }, signal,
    }), restart, memory[sort()]);
  }

  function setOrder(next: Order) {
    if (next === order()) return;
    changeOrder(next);
    try { localStorage.setItem(sortKey, next); } catch { /* Tab only. */ }
  }

  function segmentsOf(item: DashcamRoute) {
    const key = item.route;
    return createSegments(item, order, () => selections().get(key), value => setSelections(previous => {
      const next = new Map(previous);
      if (value) next.set(key, value);
      else next.delete(key);
      return next;
    }));
  }

  /** From the first to the last ticked segment of all drives. A drive ticked as a whole counts from end to end. */
  function selectedSpan() {
    return spanOf([...selections()].flatMap(([id, { all, ids }]): readonly TimeSpan[] =>
      all ? routes.items().filter(item => item.route === id) : [...ids.values()]));
  }

  function refresh() {
    void loadRoutes(true);
    history.refresh();
  }

  return {
    canDownload, download, openDownload: (transfer: Transfer<SegmentSelection>) => { setDownload(transfer); }, closeDownload: () => setDownload(undefined),
    canUpload, upload, openUpload: (transfer: Transfer<UploadSource>) => { setUpload(transfer); }, closeUpload: () => setUpload(undefined),
    /** The transfer that was just started, by its job. */
    sent, openSent: (id: string, drive = false) => { setSent({ id, drive }); }, closeSent: () => setSent(undefined),
    byTime, openByTime: (span: TimeSpan | undefined = selectedSpan()) => { setByTime({ span }); }, closeByTime: () => setByTime(undefined),
    trip, openTrip: setTrip, closeTrip: () => setTrip(undefined),
    canPlay, canConvert, playback, supported, wide, order, setOrder, refresh, segmentsOf,
    routes: routes.items, routeTotal: routes.total, loadingRoutes: routes.loading, routeError: routes.failed,
    hasMoreRoutes: routes.more, loadRoutes: () => { void loadRoutes(); },
    recent: history.recent, recentError: history.recentError,
  };
}

export type LogCatalog = ReturnType<typeof createLogCatalog>;
