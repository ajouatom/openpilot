import { decodeMedia } from './wire.ts';

type Callbacks = {
  playing(value: boolean): void;
  overlay(name: string, url: string | undefined): void;
  failed(): void;
};

function sourceFor(mime: string) {
  const { ManagedMediaSource } = globalThis as typeof globalThis & { ManagedMediaSource?: typeof MediaSource };
  for (const Source of [ManagedMediaSource, globalThis.MediaSource]) {
    if (Source?.isTypeSupported?.(mime)) return Source;
  }
}

export function supportsMap() {
  return !!sourceFor('video/mp4; codecs="avc1.42E01E"');
}

function startMap(video: HTMLVideoElement, callbacks: Callbacks, mime: string, init: Uint8Array<ArrayBuffer>) {
  const Source = sourceFor(mime);
  if (!Source) {
    callbacks.failed();
    return;
  }
  let source: MediaSource;
  let url: string;
  try {
    source = new Source();
    url = URL.createObjectURL(source);
  } catch {
    callbacks.failed();
    return;
  }
  const events = new AbortController();
  const { signal } = events;
  const queue = [init];
  let queuedBytes = init.byteLength;
  let buffer: SourceBuffer | undefined;
  let sequence = -1;
  let freshUntil = 0;
  let visible = false;
  let expires: ReturnType<typeof setTimeout> | undefined;

  function hide() {
    if (!visible) return;
    visible = false;
    callbacks.playing(false);
  }

  function stop() {
    if (signal.aborted) return;
    events.abort();
    clearTimeout(expires);
    queue.length = 0;
    video.pause();
    video.removeAttribute('src');
    video.load();
    URL.revokeObjectURL(url);
    hide();
  }

  function fail() {
    if (signal.aborted) return;
    stop();
    callbacks.failed();
  }

  function progress() {
    // Neither buffered playback after input stops nor incoming bytes while
    // decoding is stalled should keep an old map visible.
    const remaining = freshUntil - performance.now();
    if (remaining <= 0 || video.paused || video.readyState < 2 || video.seeking) return;
    clearTimeout(expires);
    expires = setTimeout(hide, Math.ceil(remaining));
    if (visible) return;
    visible = true;
    callbacks.playing(true);
  }

  function pump() {
    if (!buffer || buffer.updating || signal.aborted) return;
    try {
      const ranges = buffer.buffered;
      if (ranges.length) {
        // A reconnect may start at a nonzero timestamp or leave a gap.
        const last = ranges.length - 1;
        const start = ranges.start(last);
        const end = ranges.end(last);
        if (!video.seeking && (video.currentTime < start || end - video.currentTime > 3)) {
          video.currentTime = Math.max(start, end - 0.55);
        }
        if (end - ranges.start(0) > 10 && video.currentTime > end - 5) {
          buffer.remove(0, end - 6);
          return;
        }
      }
      const next = queue.shift();
      if (next) {
        queuedBytes -= next.byteLength;
        buffer.appendBuffer(next);
      }
    } catch {
      fail();
    }
  }

  source.addEventListener('sourceopen', () => {
    try {
      buffer = source.addSourceBuffer(mime);
      buffer.addEventListener('updateend', pump, { signal });
      buffer.addEventListener('error', fail, { signal });
      pump();
    } catch {
      fail();
    }
  }, { signal, once: true });
  source.addEventListener('sourceclose', fail, { signal });
  video.addEventListener('error', fail, { signal });
  video.addEventListener('seeked', pump, { signal });
  video.addEventListener('playing', progress, { signal });
  // Moving the element to another pane or a system interruption pauses it.
  video.addEventListener('pause', () => {
    if (!document.hidden) void video.play().catch(() => { /* The next frame reports the stall. */ });
  }, { signal });
  video.addEventListener('timeupdate', progress, { signal });
  video.muted = true;
  video.playsInline = true;
  video.autoplay = true;
  video.controls = false;
  video.disableRemotePlayback = true;
  video.src = url;
  void video.play().catch(fail);

  function append(bytes: Uint8Array<ArrayBuffer>, next: number, keyframe: boolean) {
    if (signal.aborted || next <= sequence || (sequence < 0 && !keyframe)) return;
    // Allow a full 90-frame bootstrap GOP. Recover via fresh init on overload.
    if (queue.length >= 91 || queuedBytes + bytes.byteLength > 12 * 1024 * 1024) return fail();
    sequence = next;
    freshUntil = performance.now() + 3000;
    queuedBytes += bytes.byteLength;
    queue.push(bytes);
    pump();
  }

  return { append, stop };
}

export function createNaviMedia(video: HTMLVideoElement, callbacks: Callbacks) {
  const images = new Map<string, { sequence: number; url?: string }>();
  const unconfirmed = new Set<string>();
  let expires: ReturnType<typeof setTimeout> | undefined;
  let session: string | undefined;
  let map: ReturnType<typeof startMap>;

  function reset() {
    clearTimeout(expires);
    unconfirmed.clear();
    map?.stop();
    map = undefined;
    session = undefined;
    for (const [name, { url }] of images) {
      if (url) {
        URL.revokeObjectURL(url);
        callbacks.overlay(name, undefined);
      }
    }
    images.clear();
  }

  /**
   * The socket dropped but the route is still live. Keep the last frame while a new
   * subscription starts: the map expires by itself, and every image has to be sent
   * again within the same three seconds or it is removed.
   */
  function hold() {
    const waiting = unconfirmed.size > 0;
    for (const [name, { url }] of images) if (url) unconfirmed.add(name);
    if (waiting) return;
    clearTimeout(expires);
    expires = setTimeout(() => {
      for (const name of unconfirmed) {
        const { url } = images.get(name)!;
        images.delete(name);
        callbacks.overlay(name, undefined);
        if (url) URL.revokeObjectURL(url);
      }
      unconfirmed.clear();
    }, 3000);
  }

  function select(id: string) {
    if (session === id) return;
    reset();
    session = id;
  }

  function receive(buffer: ArrayBuffer, expected?: string) {
    const frame = decodeMedia(buffer);
    if (!frame || (expected !== undefined && frame.sessionId !== expected)) return;
    select(frame.sessionId);
    const { name, sequence } = frame;
    if (frame.kind === 'segment') {
      map?.append(frame.payload, sequence, frame.keyframe);
    } else if (frame.kind === 'init') {
      map?.stop();
      map = startMap(video, callbacks, frame.mime, frame.payload);
    } else if (name === 'map_main') {
      map?.stop();
      map = undefined;
    } else {
      // Images are sent on change. Keep the last sequence even after CLEAR.
      const previous = images.get(name);
      const confirms = unconfirmed.delete(name);
      if (previous && !confirms && sequence <= previous.sequence) return;
      const url = frame.kind === 'image' ? URL.createObjectURL(new Blob([frame.payload], { type: 'image/png' })) : undefined;
      images.set(name, { sequence, url });
      callbacks.overlay(name, url);
      if (previous?.url) URL.revokeObjectURL(previous.url);
    }
  }

  return { receive, reset, hold };
}
