import { apiJson, dashcamFileUrl, HttpError, prepareDashcamVideo, type DashcamFile, type DashcamSegment, type DashcamSources } from '@carrot/protocol';
import type { TripState } from '../trip/totals';
import type { ReplayData } from './data';

type SummaryInput = { item: DashcamSegment; previous?: TripState };
export type Input = Pick<DashcamSources, 'segment' | 'index'> & { file: DashcamFile; summary?: SummaryInput };
export type VideoInput = Pick<Input, 'segment' | 'file'> | { id: string; size: number };
type LogKind = 'qlog' | 'rlog';

export async function getSources(segment: string, signal: AbortSignal) {
  const sources = await apiJson('get', '/api/v1/logs/segments/{segment}/sources', { path: { segment }, signal });
  if (sources.segment !== segment || !Number.isSafeInteger(sources.index) || sources.index < 0
      || !Array.isArray(sources.files) || new Set(sources.files.map(file => file.kind)).size !== sources.files.length
      || !sources.files.every(file => Number.isSafeInteger(file.size) && file.size > 0))
    throw new HttpError('invalid');
  return sources;
}

async function exchange<T extends ReplayData | TripState | Blob>(worker: Worker, input: Input | VideoInput, signal: AbortSignal) {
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
    worker.onmessage = worker.onerror = worker.onmessageerror = null;
  }
}

// One reader per open player or trip. Requests are serialized so the worker can
// be reused between files and terminated immediately on cancellation or timeout.
export class LogReader {
  private worker?: Worker;

  close() {
    this.worker?.terminate();
    this.worker = undefined;
  }

  private async read<T extends TripState | ReplayData>(
    sources: DashcamSources, signal: AbortSignal, summary?: SummaryInput,
  ) {
    const order: LogKind[] = summary ? ['qlog', 'rlog'] : ['rlog', 'qlog'];
    const { segment, index } = sources;
    let error: unknown;
    for (const kind of order) {
      signal.throwIfAborted();
      const file = sources.files.find(item => item.kind === kind);
      if (!file) continue;
      try {
        this.worker ??= new Worker(new URL('./log.worker.ts', import.meta.url), { type: 'module' });
        const data = await exchange<T>(this.worker, { segment, index, file, summary }, signal);
        return { kind, data };
      } catch (cause) {
        this.close();
        signal.throwIfAborted();
        error = cause;
      }
    }
    if (error) throw error;
  }

  async replay(sources: DashcamSources, signal: AbortSignal) {
    const result = await this.read<ReplayData>(sources, signal);
    if (result) return { kind: result.kind, timeline: result.data };
  }

  async accumulate(item: DashcamSegment, previous: TripState | undefined, signal: AbortSignal) {
    const sources = await getSources(item.segment, signal);
    if (sources.index !== item.index) throw new HttpError('invalid');
    // postMessage clones the last good state. A truncated file can never mutate
    // the starting point for its fallback or for the next segment.
    const result = await this.read<TripState>(sources, signal, { item, previous });
    return result?.data;
  }
}

export async function readTimeline(sources: DashcamSources, signal: AbortSignal) {
  const reader = new LogReader();
  try {
    return await reader.replay(sources, signal);
  } finally {
    reader.close();
  }
}

/** The owner aborts the signal on close or before changing segments. */
export async function attachVideo(video: HTMLVideoElement, sources: DashcamSources, convert: boolean, signal: AbortSignal) {
  signal.throwIfAborted();
  const { segment } = sources;
  const file = sources.files.find(item => item.kind === 'video');
  if (!file || (file.format !== 'mp4' && file.format !== 'mpegts')) throw new HttpError('invalid');
  if (file.format === 'mp4') return attachSource(video, dashcamFileUrl(segment, 'video'), signal);
  // The device keeps the audio track and has no size limit. The worker covers a device that cannot convert now.
  const url = convert ? await prepareDashcamVideo(segment, signal).catch(() => undefined) : undefined;
  return attachSource(video, url ?? { segment, file }, signal);
}

export async function attachSource(video: HTMLVideoElement, source: string | VideoInput, signal: AbortSignal) {
  signal.throwIfAborted();
  let src: string;
  if (typeof source === 'string') src = source;
  else {
    const worker = new Worker(new URL('./video.worker.ts', import.meta.url), { type: 'module' });
    const blob = await exchange<Blob>(worker, source, signal).finally(() => worker.terminate());
    signal.throwIfAborted();
    src = URL.createObjectURL(blob);
  }
  const release = () => {
    if (video.getAttribute('src') === src) {
      video.pause();
      video.removeAttribute('src');
      video.load();
    }
    if (typeof source !== 'string') URL.revokeObjectURL(src);
  };
  signal.addEventListener('abort', release, { once: true });
  video.src = src;
}
