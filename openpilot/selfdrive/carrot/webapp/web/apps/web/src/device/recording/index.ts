import { createEffect, createMemo, createSignal, onCleanup } from 'solid-js';
import { HttpError, requestRecording, supportsFeature, type Capabilities } from '@carrot/protocol';
import { fresh } from '../drive/frame-sync';
import type { DeviceStream } from '../stream';

type Failure = 'refused' | 'timeout' | 'unknown';
type Request = { enabled: boolean; after?: string; failure?: Failure };
const confirmationMs = 5000;

/** Owned by the shell so leaving Drive never replays or forgets a pending request. */
export function createRecording(features: () => Capabilities | undefined, stream: DeviceStream) {
  const supported = () => supportsFeature(features(), 'request_recording');
  const sample = () => stream()?.states.uiDebug;
  const active = createMemo(() => {
    const data = fresh(sample());
    return data && 'recording' in data && typeof data.recording === 'boolean' ? data.recording : undefined;
  });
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
    supported, active, pending, message, canWithdraw,
    toggle: () => send(active() !== true),
    withdraw: () => { if (canWithdraw()) void send(false); },
    dismiss: () => { if (!pending()) finish(); },
  };
}

export type Recording = ReturnType<typeof createRecording>;
