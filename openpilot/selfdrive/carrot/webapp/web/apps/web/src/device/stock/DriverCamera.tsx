import { createSignal, onSettled, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { roadCopy } from '../drive/road-copy';
import { createFeed, type FeedStatus } from '../drive/video';
import type { Labels } from './labels';

// The car cannot start driving while the cameras run for this preview. A page that
// somebody left open must not keep them running.
const limitMs = 3 * 60_000;
const waiting: readonly FeedStatus[] = ['connecting', 'retrying', 'starting'];

/** The driver camera while the car is off, mirrored as on the device. */
export function DriverCamera(props: { t: Labels; locale: Locale; close: () => void }) {
  const [status, setStatus] = createSignal<FeedStatus>('connecting');
  const video = document.createElement('video');
  video.className = 'driver-camera__video';
  video.muted = true;
  video.playsInline = true;
  const feed = createFeed(video, { path: '/api/v1/system/driver-camera/video', status: setStatus });
  let limit: ReturnType<typeof setTimeout> | undefined;
  let left = 0;

  function stop() {
    clearTimeout(limit);
    feed.stop();
  }
  function start(ms = limitMs) {
    stop();
    left = performance.now() + ms;
    limit = setTimeout(stop, ms);
    feed.start();
  }
  onSettled(() => {
    let resume = false;
    function visibility() {
      const rest = left - performance.now();
      if (document.hidden) {
        resume = status() !== 'idle' && status() !== 'unsupported';
        stop();
      } else if (resume && rest > 0) start(rest);
    }
    video.setAttribute('aria-label', props.t.dvCamera);
    start();
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('pagehide', stop);
    return () => {
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', stop);
      stop();
    };
  });

  const text = () => {
    const state = status();
    if (state === 'live') return '';
    return state === 'idle' ? props.t.cameraEnded : state === 'onroad' ? props.t.cameraOnroad : roadCopy[props.locale][state];
  };
  return (
    <Dialog open title={props.t.dvCamera} closeLabel={props.t.close} onClose={props.close}>
      <div class="driver-camera" data-driver-camera={status()}>
        <div class="driver-camera__picture" ref={element => element.appendChild(video)}>
          <div class="driver-camera__state" role="status">
            <Show when={waiting.includes(status())}><Spinner size="sm" /></Show>
            <Show when={text()}>{message => <span>{message()}</span>}</Show>
            <Show when={status() === 'idle'}>
              <Button size="sm" onClick={() => start()}>{props.t.cameraAgain}</Button>
            </Show>
          </div>
        </div>
        <p class="cw-supporting-text">{props.t.cameraNote}</p>
      </div>
    </Dialog>
  );
}
