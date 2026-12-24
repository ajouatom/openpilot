import { createMemo } from 'solid-js';
import type { GitCommit, UpdateReport } from '@carrot/protocol';

export type HistorySession = Pick<UpdateReport, 'head' | 'branch' | 'shallow'> & {
  build: string;
  paged: boolean;
  view: { query: string; date: string; limit?: number; scrollTop: number };
  results?: {
    commits: (GitCommit & { committedAt: string })[];
    next: number | null;
    cursor?: string;
  };
  /** Days seen so far, for the date list. */
  days: string[];
  /** Commits read without a filter, and whether older ones remain. */
  total?: { count: number; more: boolean };
  refresh: boolean;
};

// Keep one search in the tab's update source, even while its route is unmounted.
export function createHistorySession(report: () => UpdateReport | undefined, buildId: () => string | undefined,
  pagedHistory: () => boolean) {
  return createMemo<HistorySession | undefined>(previous => {
    const build = buildId();
    const paged = pagedHistory();
    const data = report();
    if (!build) return;
    if (previous?.build === build && previous.paged === paged && (!data ||
      (previous.head === data.head && previous.branch === data.branch && previous.shallow === data.shallow))) return previous;
    if (!data) return;
    return { build, paged, head: data.head, branch: data.branch, shallow: data.shallow,
      view: { query: '', date: '', scrollTop: 0 }, days: [], refresh: false };
  });
}
