import { createSignal } from 'solid-js';

const recentKey = 'cw-logs-read-v1';
const deletedKey = 'cw-logs-hidden-v1';
const segmentSortKey = 'cw-logs-segment-sort-v1';

function readSegmentSort() {
  try { return localStorage.getItem(segmentSortKey) === 'desc'; } catch { return false; }
}

function readRecent(): string {
  try { return localStorage.getItem(recentKey) ?? ''; } catch { return ''; }
}

function readDeleted(): ReadonlySet<string> {
  try {
    const data: unknown = JSON.parse(sessionStorage.getItem(deletedKey) ?? '[]');
    if (Array.isArray(data)) return new Set(data.filter((id) => typeof id === 'string'));
  } catch { /* Storage is optional. */ }
  return new Set();
}

const [recentSegment, setRecent] = createSignal(readRecent());
const [deletedRecordings, setDeleted] = createSignal(readDeleted());
const [newestSegmentFirst, setNewestSegmentFirst] = createSignal(readSegmentSort());
export { recentSegment, deletedRecordings, newestSegmentFirst };

export function toggleSegmentSort() {
  const next = !newestSegmentFirst();
  setNewestSegmentFirst(next);
  try { localStorage.setItem(segmentSortKey, next ? 'desc' : 'asc'); } catch { /* In-memory only. */ }
}

export function markRecentSegment(folder: string) {
  if (!folder || folder === recentSegment()) return;
  setRecent(folder);
  try { localStorage.setItem(recentKey, folder); } catch { /* In-memory only. */ }
}

function changeDeleted(ids: ReadonlySet<string>) {
  setDeleted(ids);
  try { sessionStorage.setItem(deletedKey, JSON.stringify([...ids])); } catch { /* In-memory only. */ }
}

// Only remove the catalog entry from this tab. Bundled clips can be shared by several records.
export function deleteRecording(id: string) {
  changeDeleted(new Set([...deletedRecordings(), id]));
}

export function restoreRecordings() {
  changeDeleted(new Set());
}
