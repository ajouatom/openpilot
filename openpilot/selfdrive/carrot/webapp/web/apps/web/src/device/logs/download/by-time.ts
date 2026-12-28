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

/** Korean date and time, wherever the phone is. */
export function kstFields(epoch: number) {
  const local = new Date((epoch + 9 * 60 * 60) * 1000).toISOString();
  return { date: local.slice(0, 10), time: local.slice(11, 19) };
}

export function kstToday(now = Date.now()): TimeSpan {
  const start = Date.parse(kstFields(now / 1000).date + 'T00:00:00+09:00') / 1000;
  return { start, end: start + 24 * 60 * 60 };
}

/** Nothing when none of them has a known time. */
export function spanOf(items: readonly TimeSpan[]): TimeSpan | undefined {
  const known = items.filter(({ start, end }) => start > 0 && end > start);
  return known.length ? { start: Math.min(...known.map(item => item.start)), end: Math.max(...known.map(item => item.end)) } : undefined;
}

const label = (epoch: number) => Object.values(kstFields(epoch)).join(' ');
export const spanLabel = ({ startEpoch, endEpoch }: Epochs) => label(startEpoch) + ' – ' + label(endEpoch);

/** Nothing when the end is not after the start. */
export function rangeQuery(from: string, until: string, kinds: readonly RangeKind[]) {
  if (!(Date.parse(from + '+09:00') < Date.parse(until + '+09:00'))) return;
  const query = new URLSearchParams({ start: from, end: until });
  for (const kind of kinds) query.append('kind', rangeKinds[kind]);
  return query.toString();
}

export const previewRange = (query: string, signal: AbortSignal) =>
  readLegacy<RangePlan>('/api/dashcam/download-preview?' + query, signal);
export const rangeUrl = (query: string) => '/api/dashcam/download-range?' + query;
