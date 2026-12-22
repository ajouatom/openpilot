import { createSignal, onSettled, Show } from 'solid-js';
import { navigationPreview } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';

const reasons = ['waiting', 'offroad', 'route', 'position', 'instruction', 'tiles', 'slow', 'stale'] as const;
type Reason = typeof reasons[number] | 'mapError';

export function DestinationMap(props: { locale: Locale }) {
  const [reason, setReason] = createSignal<Reason>('waiting');
  const [url, setUrl] = createSignal<string>();
  const t = () => labels[props.locale];
  let current: string | undefined;
  let expiry: number | undefined;

  function display(status: Reason, image?: Blob) {
    clearTimeout(expiry);
    if (current) URL.revokeObjectURL(current);
    current = image && URL.createObjectURL(image);
    setUrl(current);
    setReason(status);
    // Keep the device's two-second freshness limit even if the next request stalls.
    if (current) expiry = window.setTimeout(() => display('stale'), 2000);
  }

  onSettled(() => {
    let session: AbortController | undefined;
    let timer: number | undefined;
    async function poll(signal: AbortSignal) {
      try {
        const { status, image } = await navigationPreview(signal);
        if (signal.aborted) return;
        if (status === 'ready' && image) display('waiting', image);
        else display(reasons.find(reason => reason === status) ?? 'mapError');
      } catch {
        if (signal.aborted) return;
        display('mapError');
      }
      timer = window.setTimeout(() => void poll(signal), 1000);
    }

    function stop() {
      session?.abort();
      session = undefined;
      clearTimeout(timer);
      display('waiting');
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

  return (
    <div class="destination-map" data-status={url() ? 'ready' : reason()}>
      <Show when={url()}>{src =>
        <img src={src()} alt={t().preview} onError={event => {
          if (event.currentTarget.src === current) display('mapError');
        }} />
      }</Show>
      <span role="status" class="cw-supporting-text">{url() ? '' : t()[reason()]}</span>
    </div>
  );
}
