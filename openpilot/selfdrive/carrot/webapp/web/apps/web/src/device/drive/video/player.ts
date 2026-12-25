import { followPicture } from '../../onroad';
import { openLiveSource, sourceFor, type LiveSource } from '../live-source.ts';
import type { Format, Scene } from './packet.ts';
import { rate } from './scenes.ts';

// Replace the decoder only when it shows none of so many pictures for so long. A slow connection
// delivers too few to play. A decoder that never works is asked less and less often.
const stuckPictures = 15;
const stuckMs = 1500;
const longestMs = 30_000;

export const canPlay = () => !!sourceFor('video/mp4; codecs="avc1.42E01E"');

function same(a: Uint8Array, b: Uint8Array) {
  return a.length === b.length && a.every((value, i) => value === b[i]);
}

/** Survives lost connections: the next one continues on the same timeline without a flash. */
export function createPlayer(video: HTMLVideoElement, callbacks: {
  /** The browser plays only after a touch. The next one anywhere starts the video. */
  blocked(): void;
}) {
  let format: Format | undefined;
  let live: LiveSource | undefined;
  let picture: ReturnType<typeof followPicture> | undefined;
  let last: number | undefined;
  let opened = 0;
  let reopen: ReturnType<typeof setTimeout> | undefined;
  let shown: number | undefined;
  // Pictures since the last one on screen, and when the first of them came.
  let unseen = 0;
  let since = 0;
  let patience = stuckMs;

  function close() {
    clearTimeout(reopen);
    document.removeEventListener('pointerup', open);
    live?.stop();
    picture = live = undefined;
    last = shown = undefined;
    unseen = 0;
  }

  function open() {
    close();
    if (!format) return;
    opened = performance.now();
    live = openLiveSource(video, format.mime, {
      behind: 0.1, limit: 0.5, follow: true,
      failed(reason) {
        close();
        if (reason instanceof DOMException && reason.name === 'NotAllowedError') {
          document.addEventListener('pointerup', open, { once: true });
          return callbacks.blocked();
        }
        // One damaged picture costs less than a second. Never spin on a broken decoder.
        reopen = setTimeout(open, performance.now() - opened < 2000 ? 1000 : 0);
      },
    });
    if (!live) return;
    live.append(format.init);
    picture = followPicture(video);
  }

  return {
    format(next: Format) {
      if (format && live && format.mime === next.mime && same(format.init, next.init)) return;
      format = { mime: next.mime, init: next.init.slice() };
      open();
    },
    append({ frame, key, picture }: Scene) {
      if (!live || !picture || (last === undefined && !key)) return;
      last = frame;
      if (!unseen++) since = performance.now();
      live.append(picture);
    },
    /** The number of the picture on screen. */
    frame(now: number) {
      const seconds = picture?.seconds();
      // The browser names a picture by its own time, or tells how far the video is. Both lie within the picture.
      const frame = seconds === undefined ? undefined : Math.floor(seconds * rate + 0.1);
      if (frame !== undefined && frame !== shown) {
        shown = frame;
        unseen = 0;
        patience = stuckMs;
      } else if (unseen >= stuckPictures && now - since > patience) {
        patience = Math.min(patience * 2, longestMs);
        open();
      }
      return shown;
    },
    restart: open,
    stop() {
      close();
      format = undefined;
      patience = stuckMs;
    },
  };
}
