import { createEffect, createMemo, createSignal, onCleanup, onSettled } from 'solid-js';
import { reportPlayback } from './diagnostic';
import { createNaviMedia, supportsMap } from './media';

type Status = 'waiting' | 'connecting' | 'live' | 'replaced' | 'failed';
type Item = { meta?: { present: boolean } };
export type Guidance = {
  connected: boolean;
  sessionId: string;
  guidanceCurrent?: Item & { mainText: string; roadName: string; distanceM: number };
  route?: Item & { remainingDistanceM: number; remainingTimeSec: number };
  vehicle?: Item & { roadName: string };
  navigationStatus?: Item & { guidanceActive: boolean; offRoute: boolean };
};

const staleMs = 3000;
const retryMs = [500, 1500, 3000];
// Keep trying after the quick attempts. A phone can be out of Wi-Fi range for longer.
const slowRetryMs = 10_000;
const identifier = () => crypto.getRandomValues(new Uint32Array(4)).join('-');

// Keep a single viewer for both slots and both orientations. Only a new
// foreground entry or a user's explicit action can take another viewer's place.
export function createNavi(visible: () => boolean, canReport: () => boolean) {
  const [status, setStatus] = createSignal<Status>('waiting');
  const [guidance, setGuidance] = createSignal<Guidance>();
  const [playing, setPlaying] = createSignal(false);
  const [images, setImages] = createSignal<Record<string, string | undefined>>({});
  const [map, setMap] = createSignal(supportsMap());
  const video = document.createElement('video');
  video.className = 'drive-navi__video';
  video.playsInline = video.muted = true;
  let state: WebSocket | undefined;
  let media: WebSocket | undefined;
  let expiry: number | undefined;
  let retry: number | undefined;
  let mediaRetry: number | undefined;
  let stopReports: (() => void) | undefined;
  let viewer = '';
  let failures = 0;
  let mediaFailures = 0;
  let resume = false;
  let resubscribe = false;
  const player = createNaviMedia(video, {
    playing(active) {
      setPlaying(active);
      if (active) mediaFailures = 0;
    },
    overlay(name, url) { setImages(before => ({ ...before, [name]: url })); },
    failed() {
      if (mediaFailures >= retryMs.length) setMap(false);
      else media?.close();
    },
  });

  function socket(channel: 'state' | 'media', option: string) {
    const url = new URL('/api/v1/navi/' + channel, location.href);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    url.search = 'client_id=' + viewer + '&' + option;
    const ws = new WebSocket(url);
    ws.binaryType = 'arraybuffer';
    return ws;
  }

  function dropMedia() {
    stopReports?.();
    stopReports = undefined;
    clearTimeout(mediaRetry);
    const old = media;
    media = undefined;
    old?.close();
  }

  function releaseMedia() {
    dropMedia();
    player.reset();
  }

  function clear(status: Status) {
    clearTimeout(expiry);
    releaseMedia();
    setGuidance(undefined);
    setStatus(status);
  }

  function close(status: Status = 'waiting') {
    clearTimeout(retry);
    state?.close();
    state = undefined;
    clear(status);
  }

  function mediaStream() {
    if (!state || media) return;
    const ws = media = socket('media', map() ? 'map=1' : 'map=0');
    ws.onmessage = event => {
      if (ws !== media || !(event.data instanceof ArrayBuffer)) return;
      player.receive(event.data, guidance()?.sessionId);
    };
    ws.onclose = event => {
      if (ws !== media) return;
      media = undefined;
      player.hold();
      if (event.code === 4401 || event.code === 4409) return close('replaced');
      if (mediaFailures < retryMs.length) {
        mediaRetry = window.setTimeout(mediaStream, retryMs[mediaFailures++]);
      } else setMap(false);
    };
  }

  function connect(takeover: boolean) {
    clearTimeout(retry);
    if (!visible() || document.hidden) return close('connecting');
    if (typeof WebSocket === 'undefined') return close('failed');
    viewer = identifier();
    resubscribe = true;
    const ws = state = socket('state', takeover ? 'takeover=1' : 'takeover=0');
    ws.onmessage = event => {
      if (ws !== state || typeof event.data !== 'string') return;
      let packet;
      try { packet = JSON.parse(event.data); } catch { return; }
      if (packet?.version !== 1) return;
      if (packet.type === 'carrotNaviSession') {
        if (packet.status !== 'accepted') return close('replaced');
        if (!guidance()) setStatus('waiting');
        return;
      }
      if (packet.type !== 'carrotNaviState') return;
      const next = packet.state as Guidance;
      const remaining = staleMs - (packet.ageMs ?? 0);
      if (next?.connected !== true || typeof next.sessionId !== 'string' || !(remaining > 0)) return clear('waiting');
      failures = 0;
      const changed = guidance()?.sessionId !== next.sessionId;
      if (changed) {
        // Media may precede its matching state. A new subscription asks the
        // producer for configuration, a keyframe and unchanged overlays.
        releaseMedia();
        mediaFailures = 0;
        setMap(supportsMap());
      }
      clearTimeout(expiry);
      // Without a socket the guidance outlives it only until this moment.
      expiry = window.setTimeout(() => clear(state ? 'waiting' : 'connecting'), remaining);
      setGuidance(next);
      if (changed || resubscribe) {
        resubscribe = false;
        mediaStream();
        if (canReport()) {
          stopReports = reportPlayback(video, () => ({
            map: map(), playing: playing(), socket: media?.readyState ?? -1, retries: mediaFailures,
          }));
        }
      }
      setStatus('live');
    };
    ws.onclose = event => {
      if (ws !== state) return;
      if (event.code === 4401 || event.code === 4409) return close('replaced');
      state = undefined;
      if (failures >= retryMs.length) {
        close('failed');
        retry = window.setTimeout(() => connect(false), slowRetryMs);
        return;
      }
      dropMedia();
      player.hold();
      if (!guidance()) setStatus('connecting');
      retry = window.setTimeout(() => connect(false), retryMs[failures++]);
    };
  }

  function start(takeover = true) {
    failures = mediaFailures = 0;
    setMap(supportsMap());
    close('connecting');
    connect(takeover);
  }

  // Rotating a split view changes the layout, but not the subscription.
  createEffect(createMemo(visible), active => {
    resume = active;
    if (active) start();
    else close();
  });
  onSettled(() => {
    function suspend() {
      resume = visible() && status() !== 'replaced';
      if (resume) close();
    }
    function restore() {
      if (!document.hidden && resume && !state) start(false);
    }
    function visibility() {
      if (document.hidden) suspend();
      else restore();
    }
    document.addEventListener('visibilitychange', visibility);
    window.addEventListener('pagehide', suspend);
    window.addEventListener('pageshow', restore);
    return () => {
      document.removeEventListener('visibilitychange', visibility);
      window.removeEventListener('pagehide', suspend);
      window.removeEventListener('pageshow', restore);
    };
  });
  onCleanup(close);
  return { status, playing, guidance, images, map, video, start };
}

export type Navi = ReturnType<typeof createNavi>;
