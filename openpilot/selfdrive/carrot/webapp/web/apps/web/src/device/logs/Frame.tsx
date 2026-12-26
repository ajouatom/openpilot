import { createEffect, createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { dashcamFrameUrl, supportsFeature, type Capabilities } from '@carrot/protocol';
import { IconCamera, Skeleton } from '@carrot/ui';

// Browsers allow about six requests per host. Extraction is slow, so leave room for lists and playback.
const parallel = 3;
const retryMs = 5000;

function createQueue() {
  const waiting = new Set<() => void>();
  let running = 0;
  const next = () => {
    for (const start of waiting) {
      if (running >= parallel) return;
      waiting.delete(start);
      running++;
      start();
    }
  };
  return {
    add(start: () => void) {
      waiting.add(start);
      next();
    },
    drop: (start: () => void) => waiting.delete(start),
    done() {
      running--;
      next();
    },
  };
}

type Listener = (visible: boolean) => void;

function createWatcher(options?: IntersectionObserverInit) {
  const listeners = new WeakMap<Element, Listener>();
  const observer = new IntersectionObserver(entries => {
    for (const entry of entries) listeners.get(entry.target)?.(entry.isIntersecting);
  }, options);
  onCleanup(() => observer.disconnect());
  return (element: Element, listener: Listener) => {
    listeners.set(element, listener);
    observer.observe(element);
    return () => {
      listeners.delete(element);
      observer.unobserve(element);
    };
  };
}

// Native lazy loading can still queue a whole page of expensive frame extractions.
// One observer covers both the document and the clipped segment list.
export function createFrames(features: Capabilities) {
  const motion = window.matchMedia('(prefers-reduced-motion: reduce)');
  const [reduced, setReduced] = createSignal(motion.matches);
  const update = () => setReduced(motion.matches);
  motion.addEventListener('change', update);
  onCleanup(() => motion.removeEventListener('change', update));
  return {
    thumbnail: supportsFeature(features, 'dashcam_thumbnail'),
    preview: supportsFeature(features, 'dashcam_preview'),
    reduced,
    queue: createQueue(),
    watch: createWatcher(),
    // Cards load their segments, and release the rows again, around the visible part of a long list.
    near: createWatcher({ rootMargin: '600px 0px' }),
  };
}

export type Frames = ReturnType<typeof createFrames>;

export function frameEvents() {
  const [hover, setHover] = createSignal(false);
  const [focus, setFocus] = createSignal(false);
  return {
    active: () => hover() || focus(),
    events: {
      onPointerEnter: (event: PointerEvent) => setHover(event.pointerType === 'mouse' || event.pointerType === 'pen'),
      onPointerLeave: () => setHover(false),
      onFocusIn: (event: FocusEvent) => setFocus(event.target instanceof Element && event.target.matches(':focus-visible')),
      onFocusOut: () => setFocus(false),
    },
  };
}

type State = 'waiting' | 'loading' | 'ready' | 'failed';

export function Frame(props: {
  frames: Frames; segment: string; video: boolean; active: boolean;
  /** Shown under the icon where there is room for it. */
  emptyLabel?: string;
}) {
  const { queue } = props.frames;
  let target: HTMLSpanElement | undefined;
  let stop: (() => void) | undefined;
  let timer: number | undefined;
  let tries = 0;
  const [state, setState] = createSignal<State>('waiting');
  const [visible, setVisible] = createSignal(false);
  const [previewFailed, setPreviewFailed] = createSignal(false);
  const [preview, setPreview] = createSignal(false);
  let held = false;
  const release = () => {
    if (!held) return;
    held = false;
    queue.done();
  };
  const start = () => {
    held = true;
    tries++;
    setState('loading');
  };
  const finish = (loaded: boolean) => {
    release();
    setState(loaded ? 'ready' : 'failed');
    // A busy device refuses extra work. Ask once more, without a loop on a broken file.
    if (!loaded && tries < 2) timer = window.setTimeout(() => { if (visible()) queue.add(start); }, retryMs);
  };
  const available = () => props.video && props.frames.thumbnail;
  onSettled(() => {
    if (!target || !available()) return;
    stop = props.frames.watch(target, active => {
      setVisible(active);
      if (!active) queue.drop(start);
      else if (state() === 'waiting') queue.add(start);
    });
  });
  onCleanup(() => {
    stop?.();
    window.clearTimeout(timer);
    queue.drop(start);
    release();
  });
  createEffect(() => visible() && props.active && props.frames.preview && !props.frames.reduced(), active => {
    if (!active) {
      setPreview(false);
      return;
    }
    // Scrolling a long list past a resting pointer should not request a clip for each row.
    const delay = window.setTimeout(() => setPreview(true), 250);
    return () => window.clearTimeout(delay);
  });
  const empty = () => !available() || state() === 'failed';
  return (
    <span ref={target} class="device-logs__frame" aria-hidden="true" data-state={empty() ? 'empty' : state()}>
      <Show when={empty()}>
        <span class="device-logs__no-frame" data-no-thumb={props.segment}>
          <IconCamera class="cw-icon" />
          <Show when={props.emptyLabel}><span>{props.emptyLabel}</span></Show>
        </span>
      </Show>
      <Show when={!empty() && state() !== 'ready'}><Skeleton shape="block" class="device-logs__frame-loading" /></Show>
      <Show when={available() && (state() === 'loading' || state() === 'ready')}>
        <img class="logs-frame" data-thumb={props.segment} alt="" decoding="async"
          src={dashcamFrameUrl(props.segment, 'thumbnail')} onLoad={() => finish(true)} onError={() => finish(false)} />
      </Show>
      <Show when={preview() && !previewFailed()}>
        <video class="logs-frame" data-preview={props.segment} muted autoplay loop playsinline disablepictureinpicture
          src={dashcamFrameUrl(props.segment, 'preview')} onError={() => setPreviewFailed(true)} />
      </Show>
    </span>
  );
}
