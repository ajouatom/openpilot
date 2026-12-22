import { createEffect, createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { dashcamFrameUrl, supportsFeature, type Capabilities } from '@carrot/protocol';
import { IconCamera, IconPlay } from '@carrot/ui';

// Native lazy loading can still queue a whole page of expensive frame extractions.
// One observer covers both the document and the clipped segment list.
export function createFrames(features: Capabilities) {
  const motion = window.matchMedia('(prefers-reduced-motion: reduce)');
  const [reduced, setReduced] = createSignal(motion.matches);
  const update = () => setReduced(motion.matches);
  motion.addEventListener('change', update);
  const listeners = new WeakMap<Element, (visible: boolean) => void>();
  const observer = new IntersectionObserver(entries => {
    for (const entry of entries) listeners.get(entry.target)?.(entry.isIntersecting);
  });
  onCleanup(() => {
    motion.removeEventListener('change', update);
    observer.disconnect();
  });

  return {
    thumbnail: supportsFeature(features, 'dashcam_thumbnail'),
    preview: supportsFeature(features, 'dashcam_preview'),
    reduced,
    watch(element: Element, listener: (visible: boolean) => void) {
      listeners.set(element, listener);
      observer.observe(element);
      return () => {
        listeners.delete(element);
        observer.unobserve(element);
      };
    },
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

export function Frame(props: { frames: Frames; segment: string; video: boolean; active: boolean; play?: boolean }) {
  let target: HTMLSpanElement | undefined;
  let stop: (() => void) | undefined;
  const [seen, setSeen] = createSignal(false);
  const [visible, setVisible] = createSignal(false);
  const [failed, setFailed] = createSignal(false);
  const [previewFailed, setPreviewFailed] = createSignal(false);
  const [preview, setPreview] = createSignal(false);
  onSettled(() => {
    if (!target || !props.video) return;
    stop = props.frames.watch(target, active => {
      if (active) setSeen(true);
      setVisible(active);
    });
  });
  onCleanup(() => stop?.());
  createEffect(() => visible() && props.active && props.frames.preview && !props.frames.reduced(), active => {
    if (!active) {
      setPreview(false);
      return;
    }
    // Scrolling a long list past a resting pointer should not request a GIF for each row.
    const timer = window.setTimeout(() => setPreview(true), 250);
    return () => window.clearTimeout(timer);
  });
  return (
    <span ref={target} class="device-logs__frame" aria-hidden="true">
      <Show when={props.video && props.frames.thumbnail && !failed()} fallback={
        <span data-no-thumb={props.segment}>
          <Show when={props.play} fallback={<IconCamera class="cw-icon" />}>
            <IconPlay class="cw-icon" />
          </Show>
        </span>
      }>
        <Show when={seen()}>
          <img class="logs-frame" data-thumb={props.segment} alt="" loading="lazy" decoding="async"
            src={dashcamFrameUrl(props.segment, 'thumbnail')} onError={() => setFailed(true)} />
        </Show>
      </Show>
      <Show when={preview() && !previewFailed()}>
        <img class="logs-frame" data-preview={props.segment} alt="" decoding="async"
          src={dashcamFrameUrl(props.segment, 'preview')} onError={() => setPreviewFailed(true)} />
      </Show>
      <Show when={props.play && props.frames.thumbnail && !failed()}><IconPlay class="cw-icon" /></Show>
    </span>
  );
}
