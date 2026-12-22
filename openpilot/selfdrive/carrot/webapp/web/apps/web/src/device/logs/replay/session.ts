import { apiJson, dashcamFileUrl, HttpError, type DashcamFile, type DashcamSources } from '@carrot/protocol';
import type { ReplayData } from './data';

export type Input = Pick<DashcamSources, 'segment' | 'index'> & { file: DashcamFile };
type LogKind = 'qlog' | 'rlog';

export async function getSources(segment: string, signal: AbortSignal) {
  const sources = await apiJson('get', '/api/v1/logs/segments/{segment}/sources', { path: { segment }, signal });
  if (sources.segment !== segment || !Number.isSafeInteger(sources.index) || sources.index < 0
      || !Array.isArray(sources.files) || new Set(sources.files.map(file => file.kind)).size !== sources.files.length
      || !sources.files.every(file => Number.isSafeInteger(file.size) && file.size > 0))
    throw new HttpError('invalid');
  return sources;
}

// A segment switch or a closed player must stop even a synchronous decompressor.
// Each worker owns its fetch. No stream, raw records or worker survive the request.
async function run<T extends ReplayData | Blob>(worker: Worker, input: Input, signal: AbortSignal) {
  let timer: ReturnType<typeof setTimeout> | undefined;
  let abort: () => void = () => {};
  try {
    signal.throwIfAborted();
    return await new Promise<T>((resolve, reject) => {
      abort = () => reject(signal.reason);
      signal.addEventListener('abort', abort, { once: true });
      timer = setTimeout(() => reject(new HttpError('timeout')), 90_000);
      const invalid = () => reject(new HttpError('invalid'));
      worker.onmessage = (message: MessageEvent<T | null>) => message.data === null ? invalid() : resolve(message.data);
      worker.onmessageerror = invalid;
      worker.onerror = invalid;
      worker.postMessage(input);
    });
  } finally {
    clearTimeout(timer);
    signal.removeEventListener('abort', abort);
    worker.terminate();
  }
}

export async function readTimeline(sources: DashcamSources, mode: 'replay' | 'summary', signal: AbortSignal) {
  const order: LogKind[] = mode === 'summary' ? ['qlog', 'rlog'] : ['rlog', 'qlog'];
  const { segment, index } = sources;
  let error: unknown;
  for (const kind of order) {
    signal.throwIfAborted();
    const file = sources.files.find(item => item.kind === kind);
    if (!file) continue;
    try {
      const worker = new Worker(new URL('./log.worker.ts', import.meta.url), { type: 'module' });
      const timeline = await run<ReplayData>(worker, { segment, index, file }, signal);
      return { kind, timeline };
    } catch (cause) {
      signal.throwIfAborted();
      error = cause;
    }
  }
  if (error) throw error;
  return undefined;
}

/** The owner aborts the signal on close or before changing segments. */
export async function attachVideo(video: HTMLVideoElement, sources: DashcamSources, signal: AbortSignal) {
  signal.throwIfAborted();
  const { segment, index } = sources;
  const file = sources.files.find(item => item.kind === 'video');
  if (!file || (file.format !== 'mp4' && file.format !== 'mpegts')) throw new HttpError('invalid');
  let local: string | undefined;
  if (file.format === 'mpegts') {
    const worker = new Worker(new URL('./video.worker.ts', import.meta.url), { type: 'module' });
    const blob = await run<Blob>(worker, { segment, index, file }, signal);
    signal.throwIfAborted();
    local = URL.createObjectURL(blob);
  }
  const src = local ?? dashcamFileUrl(segment, 'video');
  const release = () => {
    if (video.getAttribute('src') === src) {
      video.pause();
      video.removeAttribute('src');
      video.load();
    }
    if (local) URL.revokeObjectURL(local);
  };
  signal.addEventListener('abort', release, { once: true });
  video.src = src;
}
