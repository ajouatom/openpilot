import { createEffect, createSignal, onCleanup } from 'solid-js';
import { onroadSize, openOnroad, type OnroadCamera, type OnroadScreen } from '../onroad';
import type { WebPreferences } from '@carrot/protocol';
import './screen.css';

// The first attempts are quick: a phone returning from the background, or a busy network.
const retryMs = [0, 1000, 3000, 10_000];
const steadyMs = 10_000;
const sharpest = 3;

export type DisplayMode = WebPreferences['vision_display_mode'];

/** The display mode sizes only the camera and the drawing on its road, as in the old web. The texts stay. */
const cameras: Record<DisplayMode, OnroadCamera> = { fit: 0.94, normal: 1, crop: 'fill' };

/** The size of the device's own screen in its place. */
function fit(width: number, height: number) {
  const shape = onroadSize.width / onroadSize.height;
  const wide = Math.min(width, height * shape);
  return { width: wide, height: wide / shape };
}

/**
 * The device's own drive screen, as large as its place allows. With a display mode it fills its place in any
 * shape and only the camera follows the mode. Lost graphics come back by themselves on a new canvas. Nothing runs before run(true), and run(false) keeps the last picture.
 */
export function createOnroadCanvas(locale: () => string, mode?: () => DisplayMode) {
  const host = document.createElement('div');
  host.className = 'onroad-canvas';
  const [state, setState] = createSignal<'loading' | 'ready' | 'failed'>('loading');
  let screen: OnroadScreen | undefined;
  let canvas: HTMLCanvasElement | undefined;
  let running = false;
  let failures = 0;
  let since = 0;
  let retry: ReturnType<typeof setTimeout> | undefined;

  function drop() {
    clearTimeout(retry);
    retry = undefined;
    const old = screen;
    const view = canvas;
    screen = canvas = undefined;
    try { old?.destroy(); } catch { /* It is broken already. */ }
    view?.remove();
  }

  function lost() {
    drop();
    if (since && performance.now() - since > steadyMs) failures = 0;
    since = 0;
    failures++;
    setState(failures > 2 ? 'failed' : 'loading');
    if (running) retry = setTimeout(open, retryMs[Math.min(failures, retryMs.length) - 1]);
  }

  function open() {
    drop();
    const view = canvas = document.createElement('canvas');
    view.addEventListener('webglcontextlost', () => { if (view === canvas) lost(); });
    host.appendChild(view);
    openOnroad(view, { locale: locale() }).then(ready => {
      if (view !== canvas) return ready.destroy();
      screen = ready;
      since = performance.now();
      if (resize()) setState('ready');
    }, () => { if (view === canvas) lost(); });
  }

  /** False when there is no screen now. An error costs this canvas and opens the next one. */
  function use(draw: (screen: OnroadScreen) => void) {
    if (!screen) return false;
    try {
      draw(screen);
      return true;
    } catch {
      lost();
      return false;
    }
  }

  function resize() {
    if (!canvas) return false;
    // clientWidth is rounded and would leave a thin line beside the picture on a phone.
    const place = getComputedStyle(host);
    const [wide, high] = [parseFloat(place.width) || 0, parseFloat(place.height) || 0];
    const { width, height } = mode ? { width: wide, height: high } : fit(wide, high);
    const ratio = Math.min(devicePixelRatio || 1, sharpest, onroadSize.width / Math.max(width, height, 1));
    canvas.style.width = width + 'px';
    canvas.style.height = height + 'px';
    return use(screen => screen.resize(width, height, ratio, mode ? cameras[mode()] : 'device'));
  }

  const observer = new ResizeObserver(() => { if (host.clientWidth && host.clientHeight) resize(); });
  observer.observe(host);
  createEffect(locale, () => { if (canvas) open(); });
  if (mode) createEffect(mode, () => { resize(); });
  onCleanup(() => {
    observer.disconnect();
    running = false;
    drop();
  });

  return {
    host, state, use,
    run(active: boolean) {
      if (running === active) return;
      running = active;
      if (!active) {
        clearTimeout(retry);
        retry = undefined;
      } else if (!canvas) {
        failures = 0;
        setState('loading');
        open();
      }
    },
    /** Frees the graphics. */
    close() {
      running = false;
      drop();
      setState('loading');
    },
  };
}
