import { createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { createOnroadCanvas, type DisplayMode } from './screen';
import { createFeed, type FeedStatus } from './video';
import { rate } from './video/scenes';

export type RoadStatus = FeedStatus;

// One owner per drive view. Swapping slots moves the same elements, so an orientation
// change or a fullscreen toggle cannot replace a live video.
export function createRoad(visible: () => boolean, locale: () => Locale, display: () => DisplayMode) {
  const [status, setStatus] = createSignal<RoadStatus>('idle');
  const [active, setActive] = createSignal(false);
  const [away, setAway] = createSignal(document.hidden);
  /** The picture on screen comes from the camera, not only from the values. */
  const [filmed, setFilmed] = createSignal(false);
  const canvas = createOnroadCanvas(locale, display);
  const video = document.createElement('video');
  video.className = 'drive-road__video';
  video.muted = true;
  video.playsInline = true;

  const feed = createFeed(video, {
    path: '/api/v1/drive/video',
    status: setStatus,
    painter: {
      state: canvas.state,
      paint({ scenes, video: picture }) {
        let current: boolean | undefined;
        const drawn = canvas.use(screen => {
          for (const { values, frame, wide } of scenes) {
            if (values) current = screen.step(values, frame / rate, { wide, video: picture });
          }
          if (current) screen.draw(picture ? video : undefined);
        });
        setFilmed(picture);
        return current === false ? 'outdated' : drawn && current ? 'drawn' : 'skipped';
      },
      reset() { canvas.use(screen => screen.reset()); },
    },
  });

  createEffect(() => !active() || !visible() ? 'off' : away() ? 'paused' : 'on', state => {
    canvas.run(state === 'on');
    if (state === 'on') feed.start();
    else if (state === 'paused') feed.pause();
    else {
      feed.stop();
      canvas.close();
    }
  });

  onSettled(() => {
    const look = () => setAway(document.hidden);
    const leave = () => setAway(true);
    document.addEventListener('visibilitychange', look);
    // An open socket would keep the browser from bringing this page back quickly.
    window.addEventListener('pagehide', leave);
    window.addEventListener('pageshow', look);
    return () => {
      document.removeEventListener('visibilitychange', look);
      window.removeEventListener('pagehide', leave);
      window.removeEventListener('pageshow', look);
    };
  });
  onCleanup(feed.stop);
  return {
    status, active, video, canvas, filmed, display,
    /** Only the bare video can be shown. */
    bare: () => canvas.state() === 'failed',
    /** The navigation app guides to a destination. */
    guided() {
      let guided = false;
      canvas.use(screen => { guided = screen.guided(); });
      return guided;
    },
    start() { setActive(true); },
    stop() { setActive(false); },
  };
}

export type Road = ReturnType<typeof createRoad>;
