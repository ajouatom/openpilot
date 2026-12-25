import { openLiveSource, sourceFor, type LiveSource } from '../live-source.ts';

/** The camera's pictures a second. The server puts a picture at its frame ID divided by this. */
const rate = 20;
// An ID this much lower is a restarted camera, not a picture that a new connection repeats.
const rewind = 64;
const format = 1;
const key = 2;
const text = new TextDecoder();

export function supportsRoad() {
  return !!sourceFor('video/mp4; codecs="avc1.42E01E"');
}

function same(a: Uint8Array, b: Uint8Array) {
  return a.length === b.length && a.every((value, i) => value === b[i]);
}

type Callbacks = {
  /** A picture is on screen. Its frame ID is unknown in browsers that do not tell. */
  frame(id: number | undefined): void;
  /** Playing needs another touch of the user. */
  blocked(): void;
};

/** Survives lost connections: the next one continues on the same timeline without a flash. */
export function createRoadPlayer(video: HTMLVideoElement, callbacks: Callbacks) {
  let current: { mime: string; init: Uint8Array<ArrayBuffer> } | undefined;
  let live: LiveSource | undefined;
  let last: number | undefined;
  let opened = 0;
  let reopen: ReturnType<typeof setTimeout> | undefined;

  function close() {
    clearTimeout(reopen);
    live?.stop();
    live = undefined;
    last = undefined;
  }

  function open() {
    close();
    if (!current) return;
    opened = performance.now();
    live = openLiveSource(video, current.mime, {
      behind: 0.1, limit: 0.5, follow: true,
      failed(reason) {
        live = undefined;
        if (reason instanceof DOMException && reason.name === 'NotAllowedError') return callbacks.blocked();
        // One damaged picture costs less than a second. Never spin on a broken decoder.
        reopen = setTimeout(open, performance.now() - opened < 2000 ? 1000 : 0);
      },
    });
    live?.append(current.init);
    watch();
  }

  function watch() {
    const signal = live?.signal;
    if (!signal) return;
    if (typeof video.requestVideoFrameCallback === 'function') {
      const presented: VideoFrameRequestCallback = (_, { mediaTime }) => {
        if (signal.aborted) return;
        request = video.requestVideoFrameCallback(presented);
        callbacks.frame(Math.round(mediaTime * rate));
      };
      let request = video.requestVideoFrameCallback(presented);
      signal.addEventListener('abort', () => video.cancelVideoFrameCallback(request));
      return;
    }
    // Older browsers play without naming the picture. Never guess it for the overlay.
    let before = 0;
    video.addEventListener('timeupdate', () => {
      if (video.readyState >= 2 && video.currentTime > before) callbacks.frame(undefined);
      before = video.currentTime;
    }, { signal });
  }

  return {
    receive(buffer: ArrayBuffer) {
      const bytes = new Uint8Array(buffer);
      if (bytes[0] === format) {
        const start = 2 + bytes[1];
        const next = { mime: text.decode(bytes.subarray(2, start)), init: bytes.slice(start) };
        if (current && current.mime === next.mime && same(current.init, next.init) && live) return;
        current = next;
        return open();
      }
      if (bytes.length < 6 || !live) return;
      const id = new DataView(buffer).getUint32(1);
      if (last !== undefined && id <= last) {
        if (last - id <= rewind) return;
        open();
      }
      if (last === undefined && bytes[0] !== key) return;
      last = id;
      live?.append(bytes.subarray(5));
    },
    /** The decoder is stuck although pictures arrive. */
    restart: open,
    stop() {
      close();
      current = undefined;
    },
  };
}
