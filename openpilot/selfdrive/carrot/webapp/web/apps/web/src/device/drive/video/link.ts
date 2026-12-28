import type { RoadVideoStatus } from '@carrot/protocol';
import { readPacket, type Format, type Scene } from './packet.ts';

// The server says something every half second. A silent connection is a lost one,
// long before the network would report it. On a very slow link one picture takes
// longer than that, so be more patient until the connection has lasted for a while.
const quietMs = [1600, 3000, 5000];
const calmMs = 15000;
// A busy device answers late. Give each further attempt more time, up to the last value.
const openMs = [1500, 2500, 4000];
const retryMs = [100, 300, 1000, 2000];

const at = (values: number[], attempt: number) => values[Math.min(attempt, values.length - 1)];

/** Keeps one video socket open until stop(). Whatever ends a connection, the next one starts by itself. */
export function createLink(path: string, callbacks: {
  receive(packet: Format | Scene): void;
  /** Why no scenes come, from the device. Nothing while there is no connection. */
  reason(status: RoadVideoStatus | undefined): void;
}) {
  let socket: WebSocket | undefined;
  let attempts = 0;
  let losses = 0;
  let calm = 0;
  let quiet: ReturnType<typeof setTimeout> | undefined;
  let retry: ReturnType<typeof setTimeout> | undefined;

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
    losses++;
    calm = performance.now() + calmMs;
    callbacks.reason(undefined);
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
    ws.onmessage = ({ data }: MessageEvent<string | ArrayBuffer>) => {
      attempts = 0;
      if (performance.now() > calm) losses = 0;
      listen(at(quietMs, losses));
      // The server sends the next scenes only as fast as they are taken.
      ws.send('');
      if (typeof data === 'string') {
        try { callbacks.reason((JSON.parse(data) as { status: RoadVideoStatus }).status); } catch { /* The next one comes soon. */ }
        return;
      }
      const packet = readPacket(data);
      if (packet) callbacks.receive(packet);
    };
  }

  return {
    start() {
      attempts = losses = 0;
      window.addEventListener('online', connect);
      connect();
    },
    stop() {
      window.removeEventListener('online', connect);
      drop();
    },
  };
}
