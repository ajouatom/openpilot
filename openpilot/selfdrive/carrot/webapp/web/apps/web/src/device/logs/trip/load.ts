import { LogReader } from '../replay/session';
import { wholeRoute } from '../snapshot';
import type { TripState } from './totals';
import type { TripTotals } from './types';

export type TripResult = { totals?: TripTotals; included: number; total: number };

export async function loadTrip(route: string, signal: AbortSignal,
  progress: (done: number, total: number) => void): Promise<TripResult> {
  const items = await wholeRoute(route, signal);
  const reader = new LogReader();
  let totals: TripState | undefined;
  let included = 0;
  let failure: unknown;
  try {
    // Only one log is in flight. Never keep a route's raw logs or replay samples.
    progress(0, items.length);
    for (const [index, item] of items.entries()) {
      signal.throwIfAborted();
      try {
        const next = await reader.accumulate(item, totals, signal);
        if (next) {
          totals = next;
          included++;
        }
      } catch (error) {
        signal.throwIfAborted();
        failure = error;
      }
      progress(index + 1, items.length);
    }
  } finally {
    reader.close();
  }
  if (!totals && failure) throw failure;
  // Count gaps between observed indices without inventing missing time or
  // implying that anything preceded the first retained segment.
  const total = items.length ? items[items.length - 1].index - items[0].index + 1 : 0;
  return { totals, included, total };
}
