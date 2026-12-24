import type { RoadVideoStatus } from '@carrot/protocol';
import { createRoadPlayer, supportsRoad } from './player';

export type LinkStatus = 'idle' | 'connecting' | 'retrying' | 'live' | 'failed' | 'unsupported' | Exclude<RoadVideoStatus, 'live'>;

// The server says something every half second. A silent connection is a lost one,
// long before the network would report it. On a very slow link one picture takes
// longer than that, so be more patient until the connection has lasted for a while.
const quietMs = [1600, 3000, 5000];
const calmMs = 15000;
// A busy device answers late. Give each further attempt more time, up to the last value.
const openMs = [1500, 2500, 4000];
const retryMs = [100, 300, 1000, 2000];
// Hide a picture that stands still. Replace the decoder only when it shows none of
// so many pictures for so long. A slow connection delivers too few to play.
const frozenMs = 1500;
const stuckMs = 1500;
const stuckPictures = 15;

const at = (values: number[], attempt: number) => values[Math.min(attempt, values.length - 1)];

/**
 * Keeps one camera video going until stop(). Whatever ends a connection, the next one
 * starts by itself, and the picture stays while that takes only a moment.
 */
export function createRoadLink(video: HTMLVideoElement, callbacks: {
  status(state: LinkStatus): void;
  frame(id: number | undefined): void;
}, path = '/api/v1/drive/video') {
  let running = false;
  let socket: WebSocket | undefined;
  let attempts = 0;
  let losses = 0;
  let calm = 0;
  let reason: RoadVideoStatus | undefined;
  let shown = false;
  let seen = false;
  // Pictures since the last one on screen, and when the first of them came.
  let pending = 0;
  let waiting = 0;
  let told: LinkStatus = 'idle';
  let quiet: ReturnType<typeof setTimeout> | undefined;
  let retry: ReturnType<typeof setTimeout> | undefined;
  let frozen: ReturnType<typeof setTimeout> | undefined;

  function tell(status: LinkStatus) {
    if (status === told) return;
    told = status;
    callbacks.status(status);
  }

  function publish() {
    if (shown) return tell('live');
    if (reason && reason !== 'live') return tell(reason);
    tell(seen ? 'retrying' : 'connecting');
  }

  const player = createRoadPlayer(video, {
    frame(id) {
      if (!running) return;
      shown = seen = true;
      pending = 0;
      expect(frozenMs);
      publish();
      callbacks.frame(id);
    },
    blocked() { end('failed'); },
  });

  function expect(ms: number) {
    clearTimeout(frozen);
    frozen = setTimeout(() => {
      frozen = undefined;
      shown = false;
      publish();
      if (!pending) return;
      const left = waiting + stuckMs - performance.now();
      if (left > 0 || pending < stuckPictures) return expect(Math.max(left, 500));
      pending = 0;
      player.restart();
    }, ms);
  }

  function drop() {
    clearTimeout(quiet);
    clearTimeout(retry);
    const old = socket;
    socket = undefined;
    if (!old) return;
    old.onmessage = old.onclose = null;
    old.close();
  }

  function lost() {
    drop();
    reason = undefined;
    losses++;
    calm = performance.now() + calmMs;
    publish();
    retry = setTimeout(connect, at(retryMs, attempts++));
  }

  function listen(ms: number) {
    clearTimeout(quiet);
    quiet = setTimeout(lost, ms);
  }

  function connect() {
    drop();
    const url = new URL(path, location.href);
    url.protocol = location.protocol === 'https:' ? 'wss:' : 'ws:';
    let ws: WebSocket;
    try { ws = new WebSocket(url); } catch { return lost(); }
    socket = ws;
    ws.binaryType = 'arraybuffer';
    listen(at(openMs, attempts));
    ws.onclose = lost;
    ws.onmessage = ({ data }) => {
      attempts = 0;
      if (performance.now() > calm) losses = 0;
      listen(at(quietMs, losses));
      // The server sends the next pictures only as fast as they are taken.
      ws.send('');
      if (typeof data === 'string') {
        try { reason = (JSON.parse(data) as { status: RoadVideoStatus }).status; } catch { return; }
        return publish();
      }
      if (!pending++) waiting = performance.now();
      if (!frozen) expect(stuckMs);
      player.receive(data);
    };
  }

  function end(status: LinkStatus) {
    running = false;
    window.removeEventListener('online', connect);
    drop();
    clearTimeout(frozen);
    frozen = undefined;
    player.stop();
    attempts = losses = pending = 0;
    reason = undefined;
    shown = seen = false;
    tell(status);
  }

  return {
    start() {
      if (!supportsRoad()) return tell('unsupported');
      if (running) return;
      running = true;
      window.addEventListener('online', connect);
      publish();
      connect();
    },
    stop() { end('idle'); },
  };
}
