import { createEffect, createMemo, createSignal, onCleanup } from 'solid-js';
import { apiJson, HttpError, requestRecording, supportsFeature, type Capabilities } from '@carrot/protocol';
import { formatScreenDuration } from '@/entities/logs/presentation';
import { fresh } from '../drive/frame-sync';
import type { DeviceStream } from '../stream';

type Failure = 'refused' | 'timeout' | 'unknown';
type Request = { enabled: boolean; after?: string; failure?: Failure };
const confirmationMs = 5000;

// The first uiDebug sample can precede FFmpeg's first write. Read the newest
// file on entry and retry briefly, then advance only on fresh device samples.
function createElapsed(epoch: () => string | undefined, sampleTime: () => string | undefined) {
  const [start, setStart] = createSignal<bigint>();
  createEffect(epoch, current => {
    setStart(undefined);
    if (!current) return;
    const controller = new AbortController();
    const { signal } = controller;
    let retry: ReturnType<typeof setTimeout> | undefined;
    async function read(attempt: number) {
      try {
        const result = await apiJson('get', '/api/v1/logs/recordings', { query: { offset: 0, limit: 1 }, signal });
        if (signal.aborted) return;
        const file = result.items[0];
        const elapsed = file?.elapsed_ms;
        const time = sampleTime();
        if (time && file?.active === true && /^\d{8}-\d{6}\.mp4$/i.test(file.name)
          && elapsed != null && Number.isSafeInteger(elapsed) && elapsed >= 0) {
          setStart(BigInt(time) - BigInt(elapsed) * 1_000_000n);
          return;
        }
      } catch {
        // A missing catalog never invalidates the recorder's own status.
      }
      if (!signal.aborted && attempt < 2) retry = setTimeout(() => void read(attempt + 1), 500 * (attempt + 1));
    }
    void read(0);
    return () => {
      controller.abort();
      clearTimeout(retry);
    };
  });
  return createMemo(() => {
    const origin = start();
    const time = sampleTime();
    if (!epoch() || origin === undefined || !time) return;
    const elapsed = BigInt(time) - origin;
    if (elapsed >= 0n) return formatScreenDuration(Number(elapsed / 1_000_000_000n));
  });
}

/** Owned by the shell so leaving Drive never replays or forgets a pending request. */
export function createRecording(features: () => Capabilities | undefined, stream: DeviceStream) {
  const supported = () => supportsFeature(features(), 'request_recording');
  const sample = () => stream()?.states.uiDebug;
  const active = createMemo(() => {
    const data = fresh(sample());
    return data && 'recording' in data && typeof data.recording === 'boolean' ? data.recording : undefined;
  });
  const epoch = createMemo(() => active() && supportsFeature(features(), 'read_screen_recordings')
    ? stream()?.hello.stream_epoch : undefined);
  const elapsed = createElapsed(epoch, () => sample()?.source_monotonic_time);
  const [request, setRequest] = createSignal<Request>();
  const pending = () => !!request() && !request()?.failure;
  const message = (): Failure | 'starting' | 'stopping' | undefined => {
    const current = request();
    return current && (current.failure ?? (current.enabled ? 'starting' : 'stopping'));
  };
  let controller: AbortController | undefined;
  let timer: ReturnType<typeof setTimeout> | undefined;

  function finish(failure?: Failure) {
    clearTimeout(timer);
    controller?.abort();
    controller = undefined;
    setRequest(current => failure && current ? { ...current, failure } : undefined);
  }

  // A full WS frame can repeat the previous uiDebug sample, including on resubscription.
  createEffect(() => {
    const current = request();
    if (!current || active() !== current.enabled) return false;
    const time = sample()?.source_monotonic_time;
    return time !== undefined && (current.after === undefined || BigInt(time) > BigInt(current.after));
  }, confirmed => { if (confirmed) finish(); });

  // A start can reach the UI while its status feed is missing. Keep an explicit
  // stop available in that case without turning the receipt into a REC indicator.
  function canWithdraw() {
    const current = request();
    return active() === undefined && current?.enabled
      && (current.failure === 'timeout' || current.failure === 'unknown');
  }

  async function send(enabled: boolean) {
    if (!supported() || controller) return;
    const attempt = controller = new AbortController();
    setRequest({ enabled, after: sample()?.source_monotonic_time });
    timer = setTimeout(() => finish('timeout'), confirmationMs);
    try {
      await requestRecording(enabled, attempt.signal);
      // The receipt acknowledges delivery only. Wait for the device observation.
    } catch (error) {
      if (attempt !== controller) return;
      if (error instanceof HttpError && error.kind === 'timeout') finish('timeout');
      else if (error instanceof HttpError && error.status && error.status >= 400 && error.status < 500) finish('refused');
      else finish('unknown');
    }
  }

  onCleanup(() => {
    clearTimeout(timer);
    controller?.abort();
  });
  return {
    supported, active, elapsed, pending, message, canWithdraw,
    starting: () => request()?.enabled === true,
    toggle: () => send(active() !== true),
    withdraw: () => { if (canWithdraw()) void send(false); },
    dismiss: () => { if (!pending()) finish(); },
  };
}

export type Recording = ReturnType<typeof createRecording>;
