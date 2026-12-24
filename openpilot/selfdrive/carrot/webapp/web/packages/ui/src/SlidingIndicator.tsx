import { createEffect, createSignal, onSettled } from 'solid-js';

export interface SlidingIndicatorProps {
  /** Reactive key (active id, route, locale, etc.) that triggers re-measurement. */
  track: unknown;
  /** CSS selector for the active item inside the parent container. */
  selector?: string;
  /** Variant class for styling radius, background, and shadow via tokens. */
  class?: string;
}

const DEFAULT_SELECTOR = '[aria-current="page"], [aria-selected="true"], [aria-pressed="true"]';

interface PendingMeasure {
  el: HTMLSpanElement;
  selector: string;
  instant: boolean;
  isReady: () => boolean;
  markReady: () => void;
  markUnready: () => void;
}

/**
 * Shared Read->Write layout batcher so mounting 30~200 SegmentedControls in a
 * single frame performs 1 browser layout pass instead of N forced reflows.
 */
const pendingQueue = new Map<HTMLSpanElement, PendingMeasure>();
const instantGen = new WeakMap<HTMLSpanElement, number>();
let batchScheduled = false;

/**
 * Computes exact sub-pixel geometry of `active` relative to `container`'s
 * padding box, normalized against any ancestor CSS transform (e.g. Dialog's
 * `scale(0.97)`) and clamped strictly inside the container's inner bounds.
 */
function measureRelativeTo(
  active: HTMLElement,
  container: HTMLElement,
): { x: number; y: number; w: number; h: number } | null {
  const cw = container.offsetWidth;
  const ch = container.offsetHeight;
  if (cw === 0 || ch === 0 || active.offsetWidth === 0 || active.offsetHeight === 0) {
    return null;
  }

  const cRect = container.getBoundingClientRect();
  const aRect = active.getBoundingClientRect();
  if (cRect.width === 0 || cRect.height === 0) return null;

  // Normalize out ancestor CSS scale transforms so dimensions stay exact even
  // while a parent <dialog> animates scale(0.97) -> scale(1).
  const scaleX = cRect.width / cw;
  const scaleY = cRect.height / ch;
  if (scaleX <= 0 || scaleY <= 0) return null;

  // A horizontally scrolling tablist positions its indicator in content
  // coordinates, so keyboard focus can scroll a long translated label into view.
  const rawX = (aRect.left - cRect.left) / scaleX - container.clientLeft + container.scrollLeft;
  const rawY = (aRect.top - cRect.top) / scaleY - container.clientTop;
  const rawW = aRect.width / scaleX;
  const rawH = aRect.height / scaleY;

  const maxW = container.scrollWidth;
  const maxH = container.clientHeight;
  const x = Math.max(0, Math.min(rawX, maxW));
  const y = Math.max(0, Math.min(rawY, maxH));
  const w = Math.max(0, Math.min(rawW, maxW - x));
  const h = Math.max(0, Math.min(rawH, maxH - y));

  return { x, y, w, h };
}

function flushMeasureBatch(): void {
  batchScheduled = false;
  if (pendingQueue.size === 0) return;

  const jobs = [...pendingQueue.values()];
  pendingQueue.clear();

  // Phase 1: READ all layout geometry without mutating any styles.
  const reads = jobs.map((job) => {
    const container = job.el.parentElement;
    if (!container) return { job, found: false as const };
    const active = container.querySelector<HTMLElement>(job.selector);
    if (!active) return { job, found: false as const };
    const box = measureRelativeTo(active, container);
    if (!box || box.w === 0 || box.h === 0) return { job, found: false as const };
    return { job, found: true as const, ...box };
  });

  // Phase 2: WRITE all inline styles in one pass (zero interleaved reflows).
  const instantBatch: { el: HTMLSpanElement; gen: number }[] = [];
  const toReady: (() => void)[] = [];

  for (const r of reads) {
    if (!r.found) {
      r.job.el.style.opacity = '0';
      r.job.markUnready();
      continue;
    }
    const { el, instant } = r.job;
    if (instant) {
      const nextGen = (instantGen.get(el) ?? 0) + 1;
      instantGen.set(el, nextGen);
      el.dataset.instant = 'true';
      instantBatch.push({ el, gen: nextGen });
    }
    el.style.width = `${r.w.toFixed(2)}px`;
    el.style.height = `${r.h.toFixed(2)}px`;
    el.style.transform = `translate3d(${r.x.toFixed(2)}px, ${r.y.toFixed(2)}px, 0)`;
    el.style.opacity = '1';
    if (!r.job.isReady()) {
      toReady.push(r.job.markReady);
    }
  }

  if (toReady.length > 0) {
    window.requestAnimationFrame(() => {
      for (const fn of toReady) fn();
    });
  }

  // Wait 2 animation frames before releasing `data-instant` so the browser has
  // painted the snapped geometry; a newer instant resize cancels stale clears.
  if (instantBatch.length > 0) {
    window.requestAnimationFrame(() => {
      window.requestAnimationFrame(() => {
        for (const { el, gen } of instantBatch) {
          if (instantGen.get(el) === gen) delete el.dataset.instant;
        }
      });
    });
  }
}

function scheduleMeasure(job: PendingMeasure): void {
  const prev = pendingQueue.get(job.el);
  if (prev && prev.instant) job.instant = true;
  pendingQueue.set(job.el, job);
  if (!batchScheduled) {
    batchScheduled = true;
    queueMicrotask(flushMeasureBatch);
  }
}

// All mounted tracks share the browser's layout notifications. ResizeObserver
// sends an initial size as well as changes, including hidden → visible tracks.
const tracks = new WeakMap<Element, () => void>();
let trackObserver: ResizeObserver | undefined;

function watchTrack(container: HTMLElement, measure: () => void) {
  if (typeof ResizeObserver === 'undefined') {
    measure();
    window.addEventListener('resize', measure, { passive: true });
    return () => window.removeEventListener('resize', measure);
  }
  trackObserver ??= new ResizeObserver((entries) => {
    for (const entry of entries) tracks.get(entry.target)?.();
  });
  const observer = trackObserver;
  tracks.set(container, measure);
  observer.observe(container);
  return () => {
    observer.unobserve(container);
    tracks.delete(container);
  };
}

/**
 * Reusable GPU sliding active indicator (Base UI / Geist / Apple HIG pattern).
 * Renders an `aria-hidden` pill behind active items in any nav rail, bottom bar,
 * sidebar, Tabs, or SegmentedControl. First measurement snaps without animation
 * (`data-ready="false"`) to eliminate initial-mount fly-in flashes; subsequent
 * selection changes glide smoothly via `transform: translate3d`.
 */
export function SlidingIndicator(props: SlidingIndicatorProps) {
  let indicatorRef: HTMLSpanElement | undefined;
  let mounted = false;
  const [ready, setReady] = createSignal(false);

  const enqueue = (instant: boolean) => {
    const el = indicatorRef;
    if (!el) return;
    scheduleMeasure({
      el,
      selector: props.selector ?? DEFAULT_SELECTOR,
      instant,
      isReady: ready,
      markReady: () => { if (mounted) setReady(true); },
      markUnready: () => setReady(false),
    });
  };

  createEffect(
    () => [props.track, props.selector],
    () => {
      if (mounted) enqueue(!ready());
    },
  );

  onSettled(() => {
    const el = indicatorRef;
    const container = el?.parentElement;
    if (!el || !container) return;
    mounted = true;
    const unwatch = watchTrack(container, () => enqueue(true));
    if (document.fonts && document.fonts.status !== 'loaded') {
      void document.fonts.ready.then(() => {
        if (mounted) enqueue(true);
      });
    }
    return () => {
      mounted = false;
      unwatch();
      pendingQueue.delete(el);
      instantGen.delete(el);
    };
  });

  return (
    <span
      ref={indicatorRef}
      class={`cw-indicator${props.class ? ` ${props.class}` : ''}`}
      aria-hidden="true"
      data-ready={ready() ? 'true' : 'false'}
    />
  );
}

export const slidingIndicatorMeta = {
  name: 'SlidingIndicator',
  status: 'alpha',
  summary: '내비 레일·하단 바·사이드바·Tabs·SegmentedControl에서 활성 배경을 GPU translate3d로 부드럽게 슬라이딩하는 공용 인디케이터.',
  tokens: [
    'motion.duration.base',
    'motion.ease.emphasized',
    'navigation.tile.bg.active',
    'segmented.item.bg.selected',
    'tabs.tab.bg.selected',
    'accent.soft.bg',
  ],
} as const;
