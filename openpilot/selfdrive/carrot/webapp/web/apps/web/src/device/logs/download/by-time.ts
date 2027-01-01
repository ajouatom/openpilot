import { readLegacy } from '../../legacy.ts';

/** Epoch seconds. */
export type TimeSpan = { start: number; end: number };
type Epochs = { startEpoch: number; endEpoch: number };

/** The files of the installed server's TAR, under the names this web shows them by. */
export const rangeKinds = { front: 'road', wide: 'wide', rlog: 'rlog' } as const;
export type RangeKind = keyof typeof rangeKinds;

export type RangePlan = {
  segments: { files: Record<string, string> }[]; included: Epochs[]; gaps: Epochs[];
  missing: Partial<Record<(typeof rangeKinds)[RangeKind], number>>;
  untimedCount: number; fileCount: number; bytes: number;
};

const pad = (value: number) => String(value).padStart(2, '0');

/** Date and time in this browser's zone. */
export function localFields(epoch: number) {
  const local = new Date(epoch * 1000);
  return {
    date: `${local.getFullYear()}-${pad(local.getMonth() + 1)}-${pad(local.getDate())}`,
    time: `${pad(local.getHours())}:${pad(local.getMinutes())}:${pad(local.getSeconds())}`,
  };
}

export function utcOffset(date = new Date()) {
  const minutes = -date.getTimezoneOffset();
  return `${minutes < 0 ? '-' : '+'}${pad(Math.floor(Math.abs(minutes) / 60))}:${pad(Math.abs(minutes) % 60)}`;
}

export function localToday(now = Date.now()): TimeSpan {
  const start = new Date(now).setHours(0, 0, 0, 0) / 1000;
  return { start, end: start + 24 * 60 * 60 };
}

/** Nothing when none of them has a known time. */
export function spanOf(items: readonly TimeSpan[]): TimeSpan | undefined {
  const known = items.filter(({ start, end }) => start > 0 && end > start);
  return known.length ? { start: Math.min(...known.map(item => item.start)), end: Math.max(...known.map(item => item.end)) } : undefined;
}

const label = (epoch: number) => Object.values(localFields(epoch)).join(' ');
export const spanLabel = ({ startEpoch, endEpoch }: Epochs) => label(startEpoch) + ' – ' + label(endEpoch);

/** Nothing when the end is not after the start. */
export function rangeQuery(from: string, until: string, kinds: readonly RangeKind[]) {
  // Each boundary carries its own offset, so a range across a DST change keeps both.
  const start = new Date(from), end = new Date(until);
  if (!(start.getTime() < end.getTime())) return;
  const query = new URLSearchParams({ start: from + utcOffset(start), end: until + utcOffset(end) });
  for (const kind of kinds) query.append('kind', rangeKinds[kind]);
  return query.toString();
}

export const previewRange = (query: string, signal: AbortSignal) =>
  readLegacy<RangePlan>('/api/dashcam/download-preview?' + query, signal);
export const rangeUrl = (query: string) => '/api/dashcam/download-range?' + query;
