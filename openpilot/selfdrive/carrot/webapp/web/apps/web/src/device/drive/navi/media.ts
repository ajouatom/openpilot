import { openLiveSource, sourceFor } from '../live-source.ts';
import { decodeMedia } from './wire.ts';

type Callbacks = {
  playing(value: boolean): void;
  overlay(name: string, url: string | undefined): void;
  failed(): void;
};

export function supportsMap() {
  return !!sourceFor('video/mp4; codecs="avc1.42E01E"');
}

function startMap(video: HTMLVideoElement, callbacks: Callbacks, mime: string, init: Uint8Array<ArrayBuffer>) {
  const live = openLiveSource(video, mime, {
    behind: 0.55, limit: 3,
    failed() { hide(); callbacks.failed(); },
  });
  if (!live) {
    callbacks.failed();
    return;
  }
  const { signal } = live;
  let sequence = -1;
  let freshUntil = 0;
  let visible = false;
  let expires: ReturnType<typeof setTimeout> | undefined;

  function hide() {
    clearTimeout(expires);
    if (!visible) return;
    visible = false;
    callbacks.playing(false);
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

  video.addEventListener('playing', progress, { signal });
  video.addEventListener('timeupdate', progress, { signal });
  live.append(init);

  return {
    append(bytes: Uint8Array<ArrayBuffer>, next: number, keyframe: boolean) {
      if (signal.aborted || next <= sequence || (sequence < 0 && !keyframe)) return;
      sequence = next;
      freshUntil = performance.now() + 3000;
      live.append(bytes);
    },
    stop() {
      if (signal.aborted) return;
      live.stop();
      hide();
    },
  };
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
