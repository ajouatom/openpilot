import { createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import type { DeviceStream } from '../stream';
import { createFrameSync } from './frame-sync';
import { createRoadSession, type RoadStatus } from './rtc';
import { offer } from './signaling';

// One owner per drive view. Swapping slots moves the same video element, so
// an orientation change or a fullscreen toggle cannot replace a live peer.
export function createRoad(stream: DeviceStream, visible: () => boolean) {
  const [status, setStatus] = createSignal<RoadStatus>('idle');
  const sync = createFrameSync();
  const [hud, setHud] = createSignal<ReturnType<typeof sync.match>>();
  const video = document.createElement('video');
  video.className = 'live-drive-video drive-road__video';
  video.muted = true;
  video.playsInline = true;
  let expiry: number | undefined;
  let resume = false;
  let channel: BroadcastChannel | undefined;

  function refresh() {
    clearTimeout(expiry);
    const now = performance.now();
    const next = sync.match(now);
    setHud(next);
    // An old exposure must disappear even when telemetry continues and the
    // compositor has stopped producing frames.
    if (next) expiry = window.setTimeout(refresh, Math.ceil(next.expires - now));
  }

  const session = createRoadSession(video, {
    async offer(sdp, id, takeover, signal) {
      const answer = await offer(sdp, id, takeover, signal);
      if (!signal.aborted) channel?.postMessage('start');
      return answer;
    },
    status(state) {
      if (state !== 'live') {
        clearTimeout(expiry);
        sync.reset();
        setHud(undefined);
      }
      setStatus(state);
    },
    mapping(id, rtp) { sync.mapping(id, rtp); refresh(); },
    frame(rtp) { sync.frame(rtp); refresh(); },
  });
  const active = () => status() === 'live' || status() === 'connecting' || status() === 'retrying';

  function stop() {
    resume = false;
    session.stop();
  }

  function start(takeover = false) {
    if (!visible() || document.hidden) return;
    session.start(takeover);
  }

  createEffect(visible, shown => { if (!shown) stop(); });
  createEffect(() => active() ? stream() : undefined, state => {
    sync.receive(state);
    refresh();
  });

  onSettled(() => {
    function visibility() {
      if (document.hidden) {
        resume = active();
        if (resume) session.stop();
      } else if (resume) {
        resume = false;
        start();
      }
    }
    try {
      channel = new BroadcastChannel('carrot-drive-video');
      // A second tab taking the shared device session must not trigger a
      // reconnect loop in the previous viewer.
      channel.onmessage = event => { if (event.data === 'start') stop(); };
    } catch { /* The daemon still arbitrates ownership. */ }
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('pagehide', stop);
    return () => {
      channel?.close();
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', stop);
    };
  });
  onCleanup(stop);
  return { status, active, start, stop, hud, video };
}

export type Road = ReturnType<typeof createRoad>;
