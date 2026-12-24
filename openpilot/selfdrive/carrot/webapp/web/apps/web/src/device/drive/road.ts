import { createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import type { DeviceStream } from '../stream';
import { createFrameSync } from './frame-sync';
import { createRoadSession, type RoadStatus as SessionStatus } from './rtc';
import { offer } from './signaling';
import { createRoadLink, type LinkStatus } from './video';

export type RoadStatus = SessionStatus | LinkStatus;
/** Nothing runs until the user asks again. Every other state continues by itself. */
const ended: readonly RoadStatus[] = ['idle', 'busy', 'refused', 'timeout', 'failed', 'stalled', 'unsupported'];

// One owner per drive view. Swapping slots moves the same video element, so
// an orientation change or a fullscreen toggle cannot replace a live video.
// `direct` is the web's own video. Without it the separate WebRTC service answers.
export function createRoad(stream: DeviceStream, visible: () => boolean, direct: () => boolean) {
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

  function report(state: RoadStatus) {
    if (state !== 'live') {
      clearTimeout(expiry);
      sync.reset();
      setHud(undefined);
    }
    setStatus(state);
  }

  const link = createRoadLink(video, {
    status: report,
    // The video names its pictures itself.
    frame(id) {
      if (id !== undefined) sync.mapping(id, id);
      sync.frame(id);
      refresh();
    },
  });
  const session = createRoadSession(video, {
    async offer(sdp, id, takeover, signal) {
      const answer = await offer(sdp, id, takeover, signal);
      if (!signal.aborted) channel?.postMessage('start');
      return answer;
    },
    status: report,
    mapping(id, rtp) { sync.mapping(id, rtp); refresh(); },
    frame(rtp) { sync.frame(rtp); refresh(); },
  });
  const active = () => !ended.includes(status());
  let linked = false;

  function release() {
    if (linked) link.stop();
    else session.stop();
  }

  function stop() {
    resume = false;
    release();
  }

  function start(takeover = false) {
    if (!visible() || document.hidden) return;
    linked = direct();
    if (linked) link.start();
    else session.start(takeover);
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
        if (resume) release();
      } else if (resume) {
        resume = false;
        start();
      }
    }
    try {
      channel = new BroadcastChannel('carrot-drive-video');
      // A second tab taking the shared device session must not trigger a
      // reconnect loop in the previous viewer.
      channel.onmessage = event => { if (event.data === 'start' && !linked) stop(); };
    } catch { /* The daemon still arbitrates ownership. */ }
    document.addEventListener('visibilitychange', visibility);
    // A page that the browser brings back becomes visible again and continues.
    const leave = () => linked ? release() : stop();
    window.addEventListener('pagehide', leave);
    return () => {
      channel?.close();
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', leave);
    };
  });
  onCleanup(stop);
  return { status, active, start, stop, hud, video };
}

export type Road = ReturnType<typeof createRoad>;
