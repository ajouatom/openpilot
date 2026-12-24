import { onCleanup } from 'solid-js';
import { apiJson, createMemory, HttpError, type ScreenRecording } from '@carrot/protocol';
import { createPages, type PageMemory } from '../pages';
import type { Order } from '../snapshot';

export { recordingUrl } from '@carrot/protocol';

export function recordingId(file: ScreenRecording) {
  if (!file || typeof file.id !== 'string' || !/^[0-9a-f]{32}$/.test(file.id)
    || typeof file.name !== 'string' || !file.name || typeof file.ext !== 'string'
    || typeof file.active !== 'boolean' || !Number.isSafeInteger(file.size) || file.size <= 0
    || !Number.isSafeInteger(file.modified) || file.modified < 0
    || (file.duration_ms != null && (!Number.isSafeInteger(file.duration_ms) || file.duration_ms < 0)))
    throw new HttpError('invalid');
  return file.id;
}

export async function readInfo(id: string, signal: AbortSignal) {
  const info = await apiJson('get', '/api/v1/logs/recordings/{id}/info', { path: { id }, signal });
  if (recordingId(info?.recording) !== id || (info.codec != null && typeof info.codec !== 'string')
    || [info.fps, info.width, info.height, info.frames].some(n => n != null && (!Number.isFinite(n) || n <= 0)))
    throw new HttpError('invalid');
  return info;
}

const memory: Record<Order, PageMemory<ScreenRecording>> = { asc: createMemory(), desc: createMemory() };

export function createRecordingCatalog(sort: () => Order) {
  const files = createPages(80, recordingId);
  let deleting = false;
  let disposed = false;
  onCleanup(() => { disposed = true; });

  const load = (restart = false) => files.load((offset, limit, signal) =>
    apiJson('get', '/api/v1/logs/recordings', { query: { offset, limit, order: sort() }, signal }), restart, memory[sort()]);

  async function remove(id: string) {
    if (deleting || !files.items().some(item => item.id === id && !item.active)) throw new HttpError('invalid');
    const visible = files.items().length;
    deleting = true;
    try {
      await apiJson('delete', '/api/v1/logs/recordings/{id}', { path: { id }, expectedStatus: 204 });
      if (disposed) return;
      // Offsets belong to the old revision. Reload through the visible page so
      // keyboard focus can return to the adjacent recording, even after scrolling.
      await load(true);
      while (!disposed && files.more() && !files.failed() && !files.loading() && files.items().length < visible - 1)
        await load();
    } finally {
      deleting = false;
    }
  }

  return {
    items: files.items, total: files.total, loading: files.loading, failed: files.failed, more: files.more,
    loaded: () => !!files.page() && !files.remembered(),
    load: () => { void load(); }, refresh: () => { void load(true); }, remove,
  };
}

export type RecordingCatalog = ReturnType<typeof createRecordingCatalog>;
