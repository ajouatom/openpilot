import { createSignal, onCleanup } from 'solid-js';
import { apiJson, HttpError } from '@carrot/protocol';

// Explicit marks outlive the view. A new catalog reads after the last queued write.
let writes = Promise.resolve();

function enqueue(segment: string) {
  const result = writes.then(() => apiJson('patch', '/api/v1/logs/recent', { body: { segment } }));
  writes = result.then(() => undefined, () => undefined);
  return result;
}

export function createRecent(canRead: boolean, canMark: boolean) {
  const [recent, setRecent] = createSignal('');
  const [recentError, setRecentError] = createSignal(false);
  const [markingRecent, setMarkingRecent] = createSignal(false);
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  async function update(segment?: string) {
    if (!canRead || (segment !== undefined && (!canMark || !segment))) return;
    request?.abort();
    const { signal } = request = new AbortController();
    setMarkingRecent(!!segment);
    setRecentError(false);
    try {
      if (!segment) {
        setRecent('');
        await writes;
        if (signal.aborted) return;
      }
      const data = segment
        ? await enqueue(segment)
        : await apiJson('get', '/api/v1/logs/recent', { signal });
      if (signal.aborted) return;
      if (typeof data?.segment !== 'string' || (segment && data.segment !== segment)) throw new HttpError('invalid');
      setRecent(data.segment);
    } catch {
      if (!signal.aborted) setRecentError(true);
    } finally {
      if (!signal.aborted) setMarkingRecent(false);
    }
  }

  return {
    recent, recentError, markingRecent,
    refresh: () => void update(),
    mark: (segment: string) => void update(segment),
  };
}
