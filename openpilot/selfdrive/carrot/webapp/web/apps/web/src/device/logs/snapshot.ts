import { apiJson, HttpError, type DashcamRoute, type DashcamSegment } from '@carrot/protocol';

// An all-selection stores exact exclusions. Transfers never fill gaps by time.
export type SegmentSelection = {
  route: string; revision: string; count: number; all: boolean; ids: readonly string[];
};

export type Order = 'asc' | 'desc';
export type Page<T> = { revision: string; total: number; items: T[] };

export function validatePage<T>(page: Page<T>, offset: number, limit: number, previous?: Page<T>, invalidate?: () => void) {
  if (!page || typeof page.revision !== 'string' || !page.revision || !Number.isSafeInteger(page.total)
    || page.total < 0 || !Array.isArray(page.items)) throw new HttpError('invalid');
  // Offsets are only meaningful within a single snapshot.
  if (previous && (previous.revision !== page.revision || previous.total !== page.total)) {
    invalidate?.();
    throw new HttpError('invalid');
  }
  if (page.items.length > limit || offset + page.items.length > page.total
    || (!page.items.length && offset < page.total)) throw new HttpError('invalid');
}

export function capture(route: string, page: Page<DashcamSegment>, item?: DashcamSegment): SegmentSelection {
  return item
    ? { route, revision: page.revision, count: 1, all: false, ids: [item.segment.slice(route.length + 2)] }
    : { route, revision: page.revision, count: page.total, all: true, ids: [] };
}

export function segmentPage(route: string, order: Order, offset: number, limit: number, signal: AbortSignal) {
  return apiJson('get', '/api/v1/logs/routes/{route}/segments', {
    path: { route }, query: { offset, limit, order }, signal,
  });
}

function validTime(item: DashcamRoute | DashcamSegment) {
  return Number.isFinite(item.start) && item.start >= 0 && Number.isFinite(item.end) && item.end >= 0
    && typeof item.video === 'boolean';
}

export function routeId(item: DashcamRoute) {
  if (!validTime(item) || typeof item.route !== 'string' || !item.route || !Number.isSafeInteger(item.count)
    || item.count < 1 || typeof item.cover !== 'string' || !item.cover) throw new HttpError('invalid');
  return item.route;
}

export function segmentId(item: DashcamSegment) {
  if (!validTime(item) || typeof item.segment !== 'string' || !item.segment || !Number.isSafeInteger(item.index)
    || item.index < 0) throw new HttpError('invalid');
  return item.segment;
}

// Fetch independently of the visible list. Selection, scroll position and
// newest-first sorting must not change which segments contribute to a trip.
export async function wholeRoute(
  route: string, signal: AbortSignal, fetchPage = segmentPage, expected?: Page<DashcamSegment>,
) {
  const limit = 100;
  const unique = new Map<number, DashcamSegment>();
  let page = expected;
  let offset = 0;
  do {
    signal.throwIfAborted();
    const next = await fetchPage(route, 'asc', offset, limit, signal);
    validatePage(next, offset, limit, page);
    for (const item of next.items) {
      const name = segmentId(item);
      const suffix = name.slice(route.length + 2);
      if (!name.startsWith(route + '--') || !/^\d+$/.test(suffix) || Number(suffix) !== item.index)
        throw new HttpError('invalid');
      // Numeric aliases (e.g. --01 and --1) describe one logical segment.
      if (!unique.has(item.index) || suffix === String(item.index)) unique.set(item.index, item);
    }
    page = next;
    offset += next.items.length;
  } while (offset < page.total);
  return [...unique.values()].sort((a, b) => a.index - b.index);
}
