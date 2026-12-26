import { createSignal, onCleanup } from 'solid-js';
import { apiJson, supportsFeature, type Capabilities, type DashcamRoute, type DashcamSegment, type ScreenRecording } from '@carrot/protocol';
import { formatDashcamTimeRange, formatLocalDateTime, routeTitle } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { recordingId } from '../logs/recordings/catalog';
import { labels as logs } from '../logs/labels';
import { labels as menus } from '../menus';
import { routeId, validatePage, wholeRoute, type Page } from '../logs/snapshot';
import { createIndex, type Entry, type Result } from './rank';

const pageSize = 100;
// Clips are listed on the device one trip at a time, so only read them once the query names a few trips.
const clipTrips = 8;

async function readAll<T>(id: (item: T) => string, read: (offset: number, signal: AbortSignal) => Promise<Page<T>>, signal: AbortSignal) {
  const items = new Map<string, T>();
  let page: Page<T> | undefined;
  let offset = 0;
  do {
    const next = await read(offset, signal);
    validatePage(next, offset, pageSize, page);
    for (const item of next.items) items.set(id(item), item);
    offset += next.items.length;
    page = next;
  } while (offset < page.total);
  return [...items.values()];
}

const dates = (range: string) => [range.replaceAll('.', '-'), range.replaceAll('.', '')];

function tripEntry(item: DashcamRoute, locale: Locale): Entry {
  const range = formatDashcamTimeRange(item.start, item.end);
  return {
    title: menus[locale].navDrive + ' · ' + routeTitle(item.route), href: '/logs?video=' + encodeURIComponent(item.cover),
    detail: [range, logs[locale].segments(item.count)].filter(Boolean).join(' · '),
    terms: [menus[locale].logsFilterDashcam, item.route, ...dates(range)],
  };
}

function clipEntry(item: DashcamSegment, locale: Locale): Entry {
  const range = formatDashcamTimeRange(item.start, item.end);
  return {
    title: [logs[locale].segment(item.index + 1), item.start > 0 && formatLocalDateTime(item.start)].filter(Boolean).join(' · '),
    href: '/logs?video=' + encodeURIComponent(item.segment), detail: item.segment,
    terms: [menus[locale].logsFilterDashcam, range, ...dates(range)],
  };
}

function screenEntry(item: ScreenRecording, locale: Locale): Entry {
  const date = formatLocalDateTime(item.modified);
  return {
    title: item.name, href: '/logs?filter=screen&video=' + item.id,
    detail: menus[locale].logsFilterScreen + ' · ' + date, terms: [date.replaceAll('-', '.')],
  };
}

export function createRecordSearch(features: () => Capabilities | undefined, locale: () => Locale) {
  const [status, setStatus] = createSignal<'idle' | 'loading' | 'ready' | 'error'>('idle');
  const [trips, setTrips] = createSignal<DashcamRoute[]>([]);
  const [screens, setScreens] = createSignal<ScreenRecording[]>([]);
  const [clips, setClips] = createSignal(new Map<string, DashcamSegment[]>());
  let request: AbortController | undefined;
  const reading = new Set<string>();

  function clear() {
    request?.abort();
    request = undefined;
    reading.clear();
    setStatus('idle');
    setTrips([]);
    setScreens([]);
    setClips(new Map());
  }

  /** Once per visit to the search. The list can change between two visits. */
  async function load() {
    const caps = features();
    if (!caps || request) return;
    const { signal } = request = new AbortController();
    setStatus('loading');
    try {
      const [routes, files] = await Promise.all([
        supportsFeature(caps, 'read_dashcam_routes') && supportsFeature(caps, 'read_dashcam_segments')
          ? readAll(routeId, (offset, signal) =>
            apiJson('get', '/api/v1/logs/routes', { query: { offset, limit: pageSize, order: 'desc' }, signal }), signal) : [],
        supportsFeature(caps, 'read_screen_recordings') ? readAll(recordingId, (offset, signal) =>
          apiJson('get', '/api/v1/logs/recordings', { query: { offset, limit: pageSize, order: 'desc' }, signal }), signal) : [],
      ]);
      if (signal.aborted) return;
      setTrips(routes.filter(route => route.video));
      setScreens(files);
      setStatus('ready');
    } catch {
      if (!signal.aborted) setStatus('error');
    }
  }

  function retry() {
    clear();
    void load();
  }

  async function readClips(routes: string[]) {
    const signal = request?.signal;
    if (!signal) return;
    for (const route of routes) {
      if (reading.has(route)) continue;
      reading.add(route);
      try {
        const items = await wholeRoute(route, signal);
        if (signal.aborted) return;
        setClips(previous => new Map(previous).set(route, items.filter(item => item.video)));
      } catch {
        // The trip itself stays in the list. Its clips are only a shortcut.
        if (signal.aborted) return;
      }
    }
  }

  const tripRoutes = new WeakMap<Entry, string>();
  function index() {
    const entries = trips().map(trip => {
      const entry = tripEntry(trip, locale());
      tripRoutes.set(entry, trip.route);
      return entry;
    });
    return createIndex([...entries, ...screens().map(item => screenEntry(item, locale()))]);
  }
  function clipIndex() {
    return createIndex([...clips().values()].flat().map(item => clipEntry(item, locale())));
  }

  /** Trips a date or a file name points at. A plain word never asks the device for clips. */
  function tripsNamed(query: string, found: Result[]) {
    if (!/\d{2}/.test(query)) return [];
    const named = found.flatMap(item => tripRoutes.get(item) ?? []);
    const routes = named.length ? named : trips().map(trip => trip.route).filter(route => query.includes(route));
    return routes.length <= clipTrips ? routes : [];
  }

  onCleanup(() => request?.abort());
  return { status, load, retry, clear, index, clipIndex, tripsNamed, readClips };
}
