import { createEffect, createMemo, createSignal, For, onSettled, Show } from 'solid-js';
import type { JSX } from '@solidjs/web';
import type { SettingsSnapshot } from '@carrot/protocol';
import { IconChevronRight, IconStarFilled } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { Restoration } from '../navigation';
import { copy } from './labels';
import { favoritesHref, settingsPage } from './queries';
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

function reveal(pane: HTMLElement, target: HTMLElement) {
  const bounds = pane.getBoundingClientRect();
  const row = target.getBoundingClientRect();
  if (row.top < bounds.top) pane.scrollTop += row.top - bounds.top;
  else if (row.bottom > bounds.bottom) pane.scrollTop += row.bottom - bounds.bottom;
}

export function SettingsLayout(props: {
  snapshot: SettingsSnapshot; locale: Locale; href: string; compact: boolean;
  restore?: Restoration; title: string; group?: string; open: boolean; header: JSX.Element; children: JSX.Element;
}) {
  const index = createMemo(() => settingsPage(props.snapshot, '/settings', props.locale).sections);
  const drill = () => props.compact && props.open;
  let primary!: HTMLDivElement;
  let nav!: HTMLElement;
  let detail!: HTMLElement;
  let previous = '';
  let wasCompact = props.compact;
  // Compact layouts scroll the pane, so window.scrollY alone cannot restore the list.
  const positions = new Map<string, { scroll: number; source?: string; compact: boolean }>();
  onSettled(() => {
    const remember = (event: MouseEvent) => {
      const anchor = event.target instanceof Element && event.target.closest('a[href]');
      if (!anchor || (props.compact && !props.open) || event.button || event.ctrlKey || event.metaKey || event.shiftKey) return;
      positions.set(props.href, {
        scroll: detail.scrollTop,
        source: anchor.closest<HTMLElement>('[data-setting]')?.dataset.setting, compact: props.compact,
      });
    };
    document.addEventListener('click', remember, true);
    return () => document.removeEventListener('click', remember, true);
  });
  createEffect(
    () => ({ href: props.href, compact: props.compact, group: props.group, locale: props.locale }),
    ({ href, compact }) => {
      const from = previous;
      const resized = wasCompact !== compact;
      previous = href;
      wasCompact = compact;
      const frame = requestAnimationFrame(() => {
        const active = nav.querySelector<HTMLElement>('[aria-current="page"]');
        if (!compact && active) reveal(nav, active);
        if (!from || from === href) {
          if (resized && !detail.inert && detail.contains(document.activeElement)) {
            document.activeElement?.scrollIntoView({ block: 'center', behavior: 'instant' });
          }
          return;
        }
        const restore = props.restore;
        const position = restore && positions.get(href);
        if (compact && position?.compact) detail.scrollTop = position.scroll;
        // The shell restores search and notification focus, even if a matching row is visible.
        if (restore?.search || restore?.notification !== undefined) return;
        if (compact && !props.open) {
          const link = nav.querySelector<HTMLElement>(`a[href="${CSS.escape(from.split('&')[0])}"]`);
          if (link) {
            reveal(primary, link);
            link.focus({ preventScroll: true });
          }
          return;
        }
        // On return from an item, restore its list row, including a nested child.
        const source = position?.source && detail.querySelector('[data-setting="' + CSS.escape(position.source) + '"]');
        const selector = 'a[href="' + CSS.escape(from) + '"]';
        const row = (source || detail).querySelector<HTMLElement>(selector);
        if (row) {
          const sameLayout = position?.compact === compact;
          if (sameLayout && !compact && restore) window.scrollTo(0, restore.scroll);
          row.focus({ preventScroll: true });
          row.scrollIntoView({ block: sameLayout ? 'nearest' : 'center', behavior: 'instant' });
          return;
        }
        if (compact) detail.scrollTop = 0;
        else window.scrollTo(0, 0);
        const target = detail.querySelector<HTMLElement>('.cw-page-back') ?? detail;
        target.focus({ preventScroll: true });
      });
      return () => cancelAnimationFrame(frame);
    },
  );
  return (
    <div class="device-settings cw-drill-host" data-drill-open={drill() ? 'true' : undefined}>
      <div class="cw-drill-pane cw-drill-pane--primary" inert={drill()} ref={primary}>
        {props.header}
        <nav ref={nav} class="device-settings__nav" aria-label={copy[props.locale].categories}>
          <For each={index()} fallback={<p class="app-sheet-empty">{copy[props.locale].empty}</p>}>{section =>
            <div class="device-settings__category">
              <Show when={section.title}><h2 class="cw-section-label">{section.title}</h2></Show>
              <ul class={props.compact ? 'app-sheet-list app-sheet-list--compact' : 'app-sheet-list'}>
                <For each={section.rows}>{row =>
                  <li>
                    <a href={row.href} class={props.compact ? 'app-sheet-option' : 'device-settings__group'}
                      aria-current={row.href === props.group ? 'page' : undefined}>
                      <Show when={row.href === favoritesHref}><IconStarFilled class="cw-icon cw-icon--sm" /></Show>
                      <span class="device-settings__label">{row.title}</span>
                      <span class="cw-supporting-text">{row.detail}</span>
                      <Show when={props.compact}><IconChevronRight class="cw-icon cw-icon--sm" /></Show>
                    </a>
                  </li>
                }</For>
              </ul>
            </div>
          }</For>
        </nav>
      </div>
      <section ref={detail} class="cw-drill-pane cw-drill-pane--detail" aria-label={props.title}
        tabindex="-1" inert={props.compact && !props.open}>
        {props.children}
      </section>
    </div>
  );
}
