import { createEffect, createMemo, For, Show } from 'solid-js';
import type { Capabilities, SettingsSnapshot } from '@carrot/protocol';
import { Button, Dialog, IconChevronRight, SearchField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import type { PhoneSearch } from '../assistant/voice';
import { labels as logs } from '../logs/labels';
import { labels as menus } from '../menus';
import { labels } from './labels';
import { searchMenus } from './menus';
import { categoryIndex, settingIndex, type Result } from './rank';
import { createRecordSearch } from './records';
import { settingOf } from '../settings/queries';
import '../../widgets/command-palette/command-palette.css';
import './search.css';

export function MenuSearch(props: {
  locale: Locale; features?: Capabilities; snapshot?: SettingsSnapshot;
  settingsStatus?: 'settingsLoading' | 'settingsFailed' | 'settingsUnsupported'; reloadSettings: () => void;
  query: string | PhoneSearch | undefined; change: (value: string | undefined) => void;
}) {
  const t = () => labels[props.locale];
  const menu = () => menus[props.locale];
  const records = createRecordSearch(() => props.features, () => props.locale);
  const open = () => props.query !== undefined;
  const text = () => typeof props.query === 'object' ? props.query.text : props.query ?? '';
  const term = createMemo(() => text().trim());
  // The phone's ordinal must match the visible list until the user edits or closes it.
  const phone = () => typeof props.query === 'object' ? props.query.rows : undefined;
  const searching = createMemo(() => !!term() && !phone());
  let results: HTMLDivElement | undefined;
  let input: HTMLInputElement | undefined;

  createEffect(open, visible => { if (!visible) records.clear(); });
  createEffect(() => searching() && props.features, active => { if (active) void records.load(); });

  const ready = createMemo(() => records.status() === 'ready');
  const recordIndex = createMemo(() => ready() ? records.index() : undefined);
  const clipIndex = createMemo(() => records.clipIndex());
  const found = createMemo(() => searching() ? recordIndex()?.(term()) ?? [] : []);
  createEffect(() => searching() ? records.tripsNamed(term(), found()) : undefined, routes => {
    if (routes?.length) void records.readClips(routes);
  });
  const categories = createMemo(() => props.snapshot && categoryIndex(props.snapshot, props.locale, t().count));
  const settings = createMemo(() => props.snapshot && settingIndex(props.snapshot, props.locale));

  // A late answer must not replace links the user already reached in another section.
  const menuSection = createMemo(() => ({ title: t().menus, items: searching() ? searchMenus(term(), props.locale) : [] }));
  const recordSection = createMemo(() => ({ title: t().records, items: searching() ? [...found(), ...clipIndex()(term())] : [] }));
  const settingSections = createMemo(() => [
    { title: t().categories, items: searching() ? categories()?.(term()) ?? [] : [] },
    { title: t().settings, items: phone() ?? (searching() ? settings()?.(term()) ?? [] : []) },
  ]);
  const sections = createMemo(() => [menuSection(), recordSection(), ...settingSections()].filter(section => section.items.length));
  const count = () => sections().reduce((total, section) => total + section.items.length, 0);

  const loading = () => searching() && (!props.features || props.settingsStatus === 'settingsLoading' || records.status() === 'loading');
  const errors = () => searching() ? [
    ...(props.settingsStatus === 'settingsFailed' ? [{ text: menu().settingsFailed, retry: props.reloadSettings }] : []),
    ...(records.status() === 'error' ? [{ text: logs[props.locale].routeError, retry: records.retry }] : []),
  ] : [];
  const status = () => !term() ? '' : count() ? t().found(count()) : loading() ? '' : menu().paletteNoResults;

  function keys(event: KeyboardEvent) {
    if (event.isComposing || event.defaultPrevented || event.altKey || event.metaKey || event.ctrlKey || event.shiftKey || !results) return;
    const { target } = event;
    if (target !== input && !(target instanceof HTMLElement && target.matches('.palette-item'))) return;
    const submit = event.key === 'Enter' && target === input;
    if (!submit && event.key !== 'ArrowDown' && event.key !== 'ArrowUp') return;
    const items = [...results.querySelectorAll<HTMLAnchorElement>('.palette-item')];
    if (!items.length) return;
    event.preventDefault();
    if (submit) return items[0].click();
    const index = items.findIndex(item => item === target);
    const next = event.key === 'ArrowDown' ? index + 1 : index === -1 ? items.length - 1 : index - 1;
    (items[next] ?? input)?.focus();
  }

  return (
    <Dialog open={open()} title={menu().paletteTitle} closeLabel={menu().close} onClose={() => props.change(undefined)}
      wide class="command-palette">
      <div class="palette-body" onKeyDown={keys}>
        <div class="palette-query">
          <SearchField autofocus inputRef={element => { input = element; }} value={text()}
            onInput={value => {
              props.change(value);
              if (results) results.scrollTop = 0;
            }}
            placeholder={menu().searchMenus} ariaLabel={menu().searchMenus} clearLabel={menu().clear} />
          <p role="status" aria-atomic="true" class={!status() ? 'cw-visually-hidden' : count() ? 'palette-hint' : 'palette-empty'}>
            {status()}
          </p>
        </div>
        <Show when={!!term()}>
          <div class="palette-results" ref={element => { results = element; }}>
            <Show when={loading()}>
              <LoadingDelay>
                <p class="palette-status" role="status"><Spinner size="sm" />{t().loading}</p>
              </LoadingDelay>
            </Show>
            <For each={errors()}>{error =>
              <div class="palette-status palette-status--error">
                <span role="alert">{error.text}</span>
                <Button size="sm" onClick={error.retry}>{logs[props.locale].retry}</Button>
              </div>
            }</For>
            <For each={sections()}>{section =>
              <section class="palette-section" aria-label={section.title}>
                <h3 class="cw-section-label palette-section__title">{section.title}</h3>
                <div class="palette-list">
                  <For each={section.items as Result[]}>{item =>
                    <a class="palette-item" href={item.href} data-reveal={settingOf(item.href)}>
                      <span class="palette-item__copy">
                        <strong>{item.title}</strong>
                        <Show when={item.detail}><span>{item.detail}</span></Show>
                      </span>
                      <Show when={item.value} fallback={<IconChevronRight class="cw-icon cw-icon--sm" />}>
                        <span class="palette-item__value">{item.value}</span>
                      </Show>
                    </a>
                  }</For>
                </div>
              </section>
            }</For>
          </div>
        </Show>
      </div>
    </Dialog>
  );
}
