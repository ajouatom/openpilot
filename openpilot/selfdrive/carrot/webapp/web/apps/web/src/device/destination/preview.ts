import { createSignal, onSettled } from 'solid-js';
import { navigationPreview } from '@carrot/protocol';

const reasons = ['waiting', 'offroad', 'route', 'position', 'instruction', 'tiles', 'slow', 'stale'] as const;
export type PreviewReason = typeof reasons[number] | 'mapError';

// These say nothing about the frame already on screen. Keep it until it expires.
const passing: readonly PreviewReason[] = ['waiting', 'slow', 'mapError'];

/** Polls the device map while the owner is on screen and the page is visible. */
export function createPreview(intervalMs: number) {
  const [reason, setReason] = createSignal<PreviewReason>('waiting');
  const [url, setUrl] = createSignal<string>();
  let current: string | undefined;
  let latest: PreviewReason = 'stale';
  let expiry: number | undefined;

  function clear(status: PreviewReason) {
    clearTimeout(expiry);
    if (current) URL.revokeObjectURL(current);
    current = undefined;
    setUrl(undefined);
    setReason(status);
  }

  function show(image: Blob) {
    clearTimeout(expiry);
    const previous = current;
    current = URL.createObjectURL(image);
    setUrl(current);
    if (previous) URL.revokeObjectURL(previous);
    latest = 'stale';
    // Keep the device's two-second freshness limit even if the next request stalls.
    expiry = window.setTimeout(() => clear(latest), 2000);
  }

  function report(status: PreviewReason) {
    latest = status;
    if (!current || !passing.includes(status)) clear(status);
  }

  onSettled(() => {
    let session: AbortController | undefined;
    let timer: number | undefined;
    async function poll(signal: AbortSignal) {
      try {
        const { status, image } = await navigationPreview(signal);
        if (signal.aborted) return;
        if (status === 'ready' && image) show(image);
        else report(reasons.find(reason => reason === status) ?? 'mapError');
      } catch {
        if (signal.aborted) return;
        report('mapError');
      }
      timer = window.setTimeout(() => void poll(signal), intervalMs);
    }

    function stop() {
      session?.abort();
      session = undefined;
      clearTimeout(timer);
      clear('waiting');
    }

    function resume() {
      if (document.hidden) return stop();
      if (session) return;
      session = new AbortController();
      void poll(session.signal);
    }

    document.addEventListener('visibilitychange', resume);
    window.addEventListener('pagehide', stop);
    window.addEventListener('pageshow', resume);
    resume();
    return () => {
      document.removeEventListener('visibilitychange', resume);
      window.removeEventListener('pagehide', stop);
      window.removeEventListener('pageshow', resume);
      stop();
    };
  });

  /** The browser could not decode the frame it was given. */
  const reject = (src: string) => { if (src === current) clear('mapError'); };
  return { url, reason, reject };
}

export type Preview = ReturnType<typeof createPreview>;
