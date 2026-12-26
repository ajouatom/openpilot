import { createPace } from './pace.ts';

/** Safari offers only the managed kind. */
export function sourceFor(mime: string) {
  const { ManagedMediaSource } = globalThis as typeof globalThis & { ManagedMediaSource?: typeof MediaSource };
  for (const Source of [ManagedMediaSource, globalThis.MediaSource]) {
    if (Source?.isTypeSupported?.(mime)) return Source;
  }
}

// A key picture and everything after it, or a full bootstrap group of the route map.
const maxChunks = 91;
const maxBytes = 12 * 1024 * 1024;

type Options = {
  /** Seconds behind the newest picture after a jump. */
  behind: number;
  /** Seconds behind the newest picture that call for a jump. */
  limit: number;
  /** Play slightly faster or slower to stay as close to the newest picture as this connection and decoder allow. */
  follow?: boolean;
  /** Ends the source. The reason is known when the browser refused to play. */
  failed(reason?: unknown): void;
};

/** Plays fragments as they arrive, always near the newest one. Nothing when the browser cannot. */
export function openLiveSource(video: HTMLVideoElement, mime: string, options: Options) {
  const Source = sourceFor(mime);
  if (!Source) return;
  let source: MediaSource;
  let url: string;
  try {
    source = new Source();
    url = URL.createObjectURL(source);
  } catch {
    return;
  }
  const events = new AbortController();
  const { signal } = events;
  const queue: Uint8Array<ArrayBuffer>[] = [];
  let queuedBytes = 0;
  let buffer: SourceBuffer | undefined;
  const pace = options.follow ? createPace(performance.now()) : undefined;

  function stop() {
    if (signal.aborted) return;
    events.abort();
    queue.length = 0;
    video.pause();
    video.removeAttribute('src');
    video.load();
    URL.revokeObjectURL(url);
  }

  function fail(reason?: unknown) {
    if (signal.aborted) return;
    stop();
    options.failed(reason);
  }

  function follow(start: number, end: number) {
    const lag = end - video.currentTime;
    // A reconnect may start at a nonzero timestamp or leave a gap.
    if (!video.seeking && (video.currentTime < start || lag > options.limit)) {
      video.currentTime = Math.max(start, end - options.behind);
      pace?.jumped(performance.now());
    }
  }

  function pump() {
    if (!buffer || buffer.updating || signal.aborted) return;
    try {
      const ranges = buffer.buffered;
      if (ranges.length) {
        const last = ranges.length - 1;
        const end = ranges.end(last);
        follow(ranges.start(last), end);
        if (end - ranges.start(0) > 10 && video.currentTime > end - 5) {
          buffer.remove(0, end - 6);
          return;
        }
      }
      const next = queue.shift();
      if (next) {
        if (pace && ranges.length && !video.seeking) {
          const rate = pace.rate(ranges.end(ranges.length - 1) - video.currentTime, performance.now());
          if (video.playbackRate !== rate) video.playbackRate = rate;
        }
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
      buffer.addEventListener('error', () => fail(), { signal });
      pump();
    } catch {
      fail();
    }
  }, { signal, once: true });
  source.addEventListener('sourceclose', () => fail(), { signal });
  video.addEventListener('error', () => fail(), { signal });
  video.addEventListener('seeked', pump, { signal });
  video.addEventListener('waiting', () => { if (!video.seeking) pace?.stalled(performance.now()); }, { signal });
  // Moving the element to another pane or a system interruption pauses it.
  video.addEventListener('pause', () => {
    if (!document.hidden) void video.play().catch(() => { /* The next frame reports the stall. */ });
  }, { signal });
  video.muted = true;
  video.playsInline = true;
  video.autoplay = true;
  video.controls = false;
  video.disableRemotePlayback = true;
  video.src = url;
  // Moving the element interrupts the request, and its pause asks again.
  void video.play().catch(reason => {
    if (!(reason instanceof DOMException && reason.name === 'AbortError')) fail(reason);
  });

  function append(bytes: Uint8Array<ArrayBuffer>) {
    if (signal.aborted) return;
    // Recover through a fresh source on overload.
    if (queue.length >= maxChunks || queuedBytes + bytes.byteLength > maxBytes) return fail();
    queuedBytes += bytes.byteLength;
    queue.push(bytes);
    pump();
  }

  return { append, stop, signal };
}

export type LiveSource = NonNullable<ReturnType<typeof openLiveSource>>;
