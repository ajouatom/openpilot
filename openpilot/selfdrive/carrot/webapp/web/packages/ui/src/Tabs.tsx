import { For, Show, createEffect, createSignal, createUniqueId, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { SlidingIndicator } from './SlidingIndicator';

export interface TabItem<T extends string = string> {
  value: T;
  label: string;
  count?: number;
  disabled?: boolean;
}

export interface TabsProps<T extends string = string> {
  items: readonly TabItem<T>[];
  value: T;
  onChange: (value: T) => void;
  ariaLabel: string;
  idPrefix?: string;
  size?: 'sm' | 'md';
  class?: string;
}

export function Tabs<T extends string = string>(props: TabsProps<T>) {
  const autoId = createUniqueId();
  const prefix = () => props.idPrefix ?? autoId;
  const size = () => props.size ?? 'md';
  const tabStop = () => props.items.find(item => !item.disabled && item.value === props.value)
    ?? props.items.find(item => !item.disabled);

  const onKeyDown = (event: KeyboardEvent, index: number) => {
    if (event.defaultPrevented || event.isComposing || event.altKey || event.metaKey || event.ctrlKey || event.shiftKey) return;
    const enabled = props.items
      .map((item, idx) => ({ item, idx }))
      .filter((entry) => !entry.item.disabled);
    if (!enabled.length) return;
    const pos = enabled.findIndex((entry) => entry.idx === index);
    if (pos < 0) return;

    let nextPos = pos;
    if (event.key === 'ArrowRight') nextPos = (pos + 1) % enabled.length;
    else if (event.key === 'ArrowLeft') nextPos = (pos - 1 + enabled.length) % enabled.length;
    else if (event.key === 'Home') nextPos = 0;
    else if (event.key === 'End') nextPos = enabled.length - 1;
    else return;

    event.preventDefault();
    const target = enabled[nextPos];
    props.onChange(target.item.value);
    const el = document.getElementById(`${prefix()}-tab-${target.item.value}`);
    el?.focus();
  };

  return (
    <div
      class={`cw-tabs cw-tabs--${size()}${props.class ? ` ${props.class}` : ''}`}
      role="tablist"
      aria-label={props.ariaLabel}
    >
      <SlidingIndicator
        track={`${props.value}|${props.items.map((i) => `${i.label}:${i.count ?? ''}`).join(',')}`}
        class="cw-indicator--tabs"
      />
      <For each={props.items}>
        {(item, index) => {
          const selected = () => props.value === item.value;
          return (
            <button
              type="button"
              id={`${prefix()}-tab-${item.value}`}
              role="tab"
              aria-selected={selected() ? 'true' : 'false'}
              aria-controls={`${prefix()}-panel-${item.value}`}
              tabindex={tabStop()?.value === item.value ? 0 : -1}
              disabled={item.disabled}
              class="cw-tabs__tab"
              onClick={() => props.onChange(item.value)}
              onKeyDown={(event) => onKeyDown(event, index())}
            >
              <span class="cw-tabs__label">{item.label}</span>
              <Show when={typeof item.count === 'number' && item.count > 0}>
                <span class="cw-tabs__count">{item.count}</span>
              </Show>
            </button>
          );
        }}
      </For>
    </div>
  );
}

export interface TabPanelsProps {
  activeKey: string;
  /** Changing context (e.g. reopening a dialog for a new item) snaps to auto height without animating. */
  resetKey?: string;
  children?: JSX.Element;
  class?: string;
}

/**
 * Animate height only on tab changes. At rest the browser sizes the panel
 * naturally, including during dialog entry and text reflow.
 */
export function TabPanels(props: TabPanelsProps) {
  let stageRef: HTMLDivElement | undefined;
  const [height, setHeight] = createSignal<number | null>(null);
  const [animating, setAnimating] = createSignal(false);
  const [switched, setSwitched] = createSignal(false);
  let lastKey: string | null = null;
  let lastResetKey: string | undefined = props.resetKey;
  let lastNaturalHeight = 0;

  const clearAnimation = () => {
    setAnimating(false);
    setSwitched(false);
    setHeight(null);
  };

  createEffect(
    () => ({ active: props.activeKey, reset: props.resetKey }),
    ({ active: nextKey, reset: nextReset }) => {
      const stage = stageRef;
      const changed = lastKey !== null && nextKey !== lastKey && nextReset === lastResetKey;
      lastResetKey = nextReset;
      lastKey = nextKey;
      if (!stage || !changed || window.matchMedia('(prefers-reduced-motion: reduce)').matches) {
        clearAnimation();
        return;
      }

      const active = stage.querySelector<HTMLElement>('[role="tabpanel"]:not([hidden])');
      // offsetHeight excludes the dialog's opening scale. A rapid second switch
      // starts from the current interpolated height, not the previous target.
      const from = height() === null ? lastNaturalHeight : stage.offsetHeight;
      const to = active?.offsetHeight ?? 0;
      const resize = from > 0 && to > 0 && from !== to;
      setSwitched(true);
      setAnimating(false);
      setHeight(resize ? from : null);

      // Wait for just this switch's CSS transitions/animations, including
      // cancellation or zero duration, without duplicating token durations.
      let disposed = false;
      const settle = () => {
        const animations = stage.getAnimations().filter(
          (animation) => 'transitionProperty' in animation && animation.transitionProperty === 'height',
        );
        const entrance = active?.getAnimations().find(
          (animation) => 'animationName' in animation && animation.animationName === 'cw-tab-panel-enter',
        );
        if (entrance) animations.push(entrance);
        void Promise.allSettled(animations.map((animation) => animation.finished)).then(() => {
          if (disposed) return;
          lastNaturalHeight = to;
          clearAnimation();
        });
      };
      const startResize = () => {
        setAnimating(true);
        setHeight(to);
        frame = window.requestAnimationFrame(settle);
      };
      let frame = window.requestAnimationFrame(() => {
        // Let the browser paint the starting height before enabling the
        // transition. A key press just before paint can coalesce both sizes.
        if (resize) frame = window.requestAnimationFrame(startResize);
        else settle();
      });
      return () => {
        disposed = true;
        window.cancelAnimationFrame(frame);
      };
    },
  );

  onSettled(() => {
    const stage = stageRef;
    if (!stage || typeof ResizeObserver === 'undefined') return;
    const observer = new ResizeObserver(([entry]) => {
      if (height() === null && entry.contentRect.height > 0) lastNaturalHeight = entry.contentRect.height;
    });
    observer.observe(stage);
    return () => observer.disconnect();
  });

  return (
    <div
      ref={stageRef}
      class={`cw-tab-panels${animating() ? ' cw-tab-panels--animated' : ''}${props.class ? ` ${props.class}` : ''}`}
      data-switched={switched() ? 'true' : undefined}
      style={height() !== null ? { height: `${height()}px` } : undefined}
    >
      {props.children}
    </div>
  );
}

export interface TabPanelProps {
  idPrefix: string;
  value: string;
  active: boolean;
  children?: JSX.Element;
  class?: string;
}

export function TabPanel(props: TabPanelProps) {
  return (
    <div
      id={`${props.idPrefix}-panel-${props.value}`}
      role="tabpanel"
      tabindex={0}
      aria-labelledby={`${props.idPrefix}-tab-${props.value}`}
      hidden={!props.active}
      class={`cw-tab-panel${props.class ? ` ${props.class}` : ''}`}
    >
      {props.children}
    </div>
  );
}

export const tabsMeta = {
  name: 'Tabs',
  status: 'alpha',
  summary: 'WAI-ARIA tablist + 높이 전환 애니메이션 TabPanels. 좌우 화살표·Home/End 탐색과 카운트 배지를 지원한다.',
  tokens: [
    'tabs.list.*',
    'tabs.tab.fg.*',
    'tabs.tab.bg.*',
    'tabs.tab.height',
    'size.badge',
    'control.height.sm',
    'space.1',
    'tabs.tab.radius',
    'tabs.panel.*',
    'tabs.font.*',
    'tabs.focus.ring',
  ],
} as const;
