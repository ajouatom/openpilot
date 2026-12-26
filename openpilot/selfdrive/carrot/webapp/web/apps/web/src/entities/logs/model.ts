import type {
  LogRecord,
  LogClip,
  LogsFilter,
  LogsSnapshot,
  LogsSort,
  LogTransferRequest,
} from './types';

export const RECENT_LIMITS = [2, 5, 10] as const;
export const CATALOG_PAGE_SIZE = 6;

export function normalizeLogsFilter(value: unknown): LogsFilter {
  const raw = Array.isArray(value) ? value[0] : value;
  return raw === 'screen' ? 'screen' : 'dashcam';
}

export function normalizeLogsSort(value: unknown): LogsSort {
  const raw = Array.isArray(value) ? value[0] : value;
  return raw === 'oldest' ? 'oldest' : 'newest';
}

export function filterLogs(snapshot: LogsSnapshot, filter: LogsFilter): readonly LogRecord[] {
  return snapshot.records.filter((record) => record.kind === filter);
}

/** Snapshot records are stored newest first; oldest-first reverses that curated order. */
export function sortLogs(records: readonly LogRecord[], sort: LogsSort): readonly LogRecord[] {
  return sort === 'oldest' ? [...records].reverse() : records;
}

/** Dashcam navigation stays within one trip. Recordings follow the visible sort. */
export function playbackQueue(records: readonly LogRecord[], id: string): LogClip[] {
  if (!id) return [];
  const videos: LogClip[] = [];
  for (const record of records) {
    if (record.kind === 'screen') {
      videos.push({
        id: record.id, name: record.name, url: record.videoUrl,
        poster: record.thumbnailUrl, startEpoch: record.startEpoch,
      });
    } else if (record.segments.some((segment) => segment.videoId === id)) {
      return record.segments.map((segment) => ({
        id: segment.videoId, name: segment.folder + '.mp4', url: segment.videoUrl,
        segmentFolder: segment.folder,
        poster: segment.thumbnailUrl, startEpoch: segment.startEpoch,
        replaySegmentId: segment.replaySegmentId,
      }));
    }
  }
  return videos;
}

/** 7000 /dashcam/recent ignores the active route sort. Only finished folders qualify. */
export function recentSegments(snapshot: LogsSnapshot | null, limit: typeof RECENT_LIMITS[number]) {
  const segments = (snapshot?.records ?? [])
    .flatMap((record) => record.kind === 'dashcam' ? record.segments : [])
    .filter((segment) => segment.endEpoch > segment.startEpoch && segment.files.length)
    .sort((a, b) => b.endEpoch - a.endEpoch)
    .slice(0, limit).map(({ folder }) => folder);
  return { requested: limit, count: segments.length, segments };
}

/** Local equivalent of offset/limit/total/nextOffset/hasMore for both catalogs. */
export function catalogPage(records: readonly LogRecord[], offset: number, limit: number) {
  const total = records.length;
  const end = Math.min(total, offset + limit);
  return {
    records: records.slice(offset, end), total, offset, limit,
    nextOffset: end < total ? end : null, hasMore: end < total,
  };
}

export function findLog(snapshot: LogsSnapshot | null, id: string): LogRecord | null {
  if (!snapshot || !id) return null;
  return snapshot.records.find((record) => record.id === id) ?? null;
}

export const DEFAULT_UPLOAD_KINDS = ['qcamera', 'rlog'] as const;

/** Simulate the legacy preflight from the matching folders, not the number of selected rows. */
export function summarizeTransfer(snapshot: LogsSnapshot | null, request: LogTransferRequest) {
  const selected = new Set(request.segments);
  if (!snapshot || !selected.size) return null;
  const summaries = [];
  for (const record of snapshot.records) {
    if (record.kind !== 'dashcam') continue;
    for (const segment of record.segments) {
      if (!selected.delete(segment.folder)) continue;
      const included = segment.files.filter((name) => request.includeAllFiles ||
        DEFAULT_UPLOAD_KINDS.some((kind) => name === kind || name.startsWith(kind + '.')));
      if (!included.length) return null;
      summaries.push({
        segment: segment.folder, route: record.route, segmentIndex: segment.index, files: included,
      });
    }
  }
  if (selected.size) return null;
  const files = summaries.reduce((sum, row) => sum + row.files.length, 0);
  return { summaries, count: summaries.length, files };
}
