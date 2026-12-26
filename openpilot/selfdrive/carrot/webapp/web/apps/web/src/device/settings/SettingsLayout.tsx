import { createEffect, createMemo, createSignal, For, onSettled, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import type { SettingsSnapshot } from '@carrot/protocol';
import { IconChevronRight, IconStarFilled, SlidingIndicator } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { Restoration } from '../navigation';
import { copy } from './labels';
import { favoritesHref, modifiedHref, settingsPage } from './queries';
import './settings-layout.css';

export function createCompactLayout() {
  const media = window.matchMedia('(max-width: 819px)');
  const [compact, setCompact] = createSignal(media.matches);
  onSettled(() => {
    const sync = () => setCompact(media.matches);
    media.addEventListener('change', sync);
    return () => media.removeEventListener('change', sync);
  });
  return compact;
}

// The list stays mounted beside an open group, so a visible row keeps its exact position.
function reveal(pane: HTMLElement, target: HTMLElement) {
  const bounds = pane.getBoundingClientRect();
  const row = target.getBoundingClientRect();
  if (row.top < bounds.top) pane.scrollTop += row.top - bounds.top;
  else if (row.bottom > bounds.bottom) pane.scrollTop += row.bottom - bounds.bottom;
}

const flashMs = 2000;

/** Bring a row to the middle of the screen and blink it. */
function point(pane: HTMLElement, target: HTMLElement) {
  const { top, height } = target.getBoundingClientRect();
  const bounds = pane.getBoundingClientRect();
  const scrolls = pane.scrollHeight > pane.clientHeight && getComputedStyle(pane).overflowY !== 'visible';
  if (scrolls) pane.scrollTop += top + height / 2 - bounds.top - bounds.height / 2;
  else window.scrollBy({ top: top + height / 2 - window.innerHeight / 2, behavior: 'instant' });
  target.dataset.flash = '';
  setTimeout(() => { delete target.dataset.flash; }, flashMs);
}

export function SettingsLayout(props: {
  snapshot: SettingsSnapshot; locale: Locale; compact: boolean; restore?: Restoration;
  /** The page under any window, and the group it shows. */
  href: string; group?: string; title: string; open: boolean;
  /** The setting whose window is open over this list. */
  opened?: string;
  /** The setting that a search led to. */
  found?: string; onFound: () => void;
  select: (href: string) => void; header: JSX.Element; children: JSX.Element;
}) {
  const index = createMemo(() => settingsPage(props.snapshot, '/settings', props.locale).sections);
  const drill = () => props.compact && props.open;
  let primary!: HTMLDivElement;
  let nav!: HTMLElement;
  let detail!: HTMLElement;
  let previous = '';
  let wasCompact: boolean | undefined;
  createEffect(
    () => ({ href: props.href, compact: props.compact, open: props.open, group: props.group, locale: props.locale }),
    ({ href, compact, open }) => {
      const from = previous;
      previous = href;
      const moved = !!from && from !== href;
      const resized = wasCompact !== undefined && wasCompact !== compact;
      wasCompact = compact;
      if (moved && !compact) window.scrollTo({ top: 0, behavior: 'instant' });
      if (moved && open) detail.scrollTop = 0;
      const frame = requestAnimationFrame(() => {
        // Turning the phone changes the scroll container. Keep the same row in view.
        if (resized && !moved && !detail.inert && detail.contains(document.activeElement)) {
          document.activeElement?.scrollIntoView({ block: 'center', behavior: 'instant' });
        }
        if (!compact) {
          const active = nav.querySelector<HTMLElement>('[aria-current="page"]');
          if (active) reveal(nav, active);
          return;
        }
        // The shell restores search focus, even if a matching row is visible.
        if (!moved || props.restore?.search) return;
        if (open) {
          if (!props.opened) detail.querySelector<HTMLElement>('.cw-page-back')?.focus({ preventScroll: true });
          return;
        }
        // Changed settings open from search and have no row of their own.
        const row = nav.querySelector<HTMLElement>(from === modifiedHref ? '[data-group]' : `[data-group="${CSS.escape(from)}"]`);
        if (!row) return;
        reveal(primary, row);
        row.focus({ preventScroll: true });
      });
      return () => cancelAnimationFrame(frame);
    },
  );
  let covering: string | undefined;
  createEffect(() => props.opened, name => {
    const closed = covering;
    covering = name;
    if (!closed || name) return;
    // The window returns focus to the row that opened it. After a direct link or a search there is none.
    const frame = requestAnimationFrame(() => {
      // This frame can come before the browser takes the focus out of the closed window.
      const focused = document.activeElement !== document.body && !document.activeElement?.closest('dialog:not([open])');
      if (focused || props.restore?.search || document.querySelector('dialog[open]')) return;
      const id = '[data-setting="' + CSS.escape(closed) + '"]';
      const row = detail.querySelector<HTMLElement>(id + ' .setting-row__main, .setting-row__detail-link' + id);
      if (!row) return detail.focus({ preventScroll: true });
      row.focus({ preventScroll: true });
      row.scrollIntoView({ block: 'nearest', behavior: 'instant' });
    });
    return () => cancelAnimationFrame(frame);
  });
  createEffect(() => props.found, name => {
    if (!name) return;
    // After the frame in which the shell and the list place their own focus.
    let frame = requestAnimationFrame(() => {
      frame = requestAnimationFrame(() => {
        const id = '[data-setting="' + CSS.escape(name) + '"]';
        const target = detail.querySelector<HTMLElement>(id);
        props.onFound();
        if (!target) return;
        point(detail, target);
        (target.querySelector<HTMLElement>('.setting-row__main') ?? target).focus({ preventScroll: true });
      });
    });
    return () => cancelAnimationFrame(frame);
  });
  return (
    <div class="device-settings cw-drill-host" data-drill-open={drill() ? 'true' : undefined}>
      <div class="cw-drill-pane cw-drill-pane--primary" inert={drill()} ref={primary}>
        {props.header}
        <nav ref={nav} class="device-settings__nav" aria-label={copy[props.locale].categories}>
          <div class="device-settings__index">
            <Show when={!props.compact}>
              <SlidingIndicator track={props.group + '|' + props.locale} class="cw-indicator--sidebar" />
            </Show>
            {/* A new reading updates the rows in place, so a focused row keeps its focus. */}
            <For each={index()} keyed={false} fallback={<p class="app-sheet-empty">{copy[props.locale].empty}</p>}>{section =>
              <section class="device-settings__category">
                <Show when={section().title}><h2 class="cw-section-label">{section().title}</h2></Show>
                <div class="device-settings__groups">
                  <For each={section().rows} keyed={row => row.href}>{row =>
                    <button type="button" class="device-settings__group" data-group={row().href}
                      aria-current={!props.compact && row().href === props.group ? 'page' : undefined} onClick={() => props.select(row().href)}>
                      <span class="device-settings__label">
                        <Show when={row().href === favoritesHref}><IconStarFilled class="device-settings__star" /></Show>
                        <span>{row().title}</span>
                      </span>
                      <span class="device-settings__meta">
                        <span class="device-settings__count">{row().detail}</span>
                        <Show when={props.compact}><IconChevronRight class="device-settings__chevron" /></Show>
                      </span>
                    </button>
                  }</For>
                </div>
              </section>
            }</For>
          </div>
        </nav>
      </div>
      <section ref={detail} class="cw-drill-pane cw-drill-pane--detail" aria-label={props.title}
        tabindex="-1" inert={props.compact && !props.open}>
        {props.children}
      </section>
    </div>
  );
}
