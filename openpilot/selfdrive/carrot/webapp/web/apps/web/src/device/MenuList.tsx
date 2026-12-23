import { createMemo, Show } from 'solid-js';
import { Dialog, SearchField } from '@carrot/ui';
import type { SettingsSnapshot } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import type { PhoneSearch } from './assistant/voice';
import { LinkList } from './LinkList';
import { searchSettings } from './settings';
import { searchMenus, type Menu } from './menus';

type Translate = (key: Menu['labelKey']) => string;

export function MenuList(props: { entries: readonly Menu[]; t: Translate; updateDetail?: string }) {
  return <LinkList entries={props.entries.map(m => ({
    href: m.href, title: props.t(m.labelKey),
    get detail() { return m.detailKey ? props.t(m.detailKey) : m.labelKey === 'update' ? props.updateDetail : undefined; },
  }))} />;
}

export function MenuSearch(props: {
  locale: Locale; snapshot?: SettingsSnapshot; settingsStatus?: Menu['labelKey'];
  t: Translate; query: string | PhoneSearch | undefined; change: (value: string | undefined) => void;
}) {
  // Keep focused menu links mounted when the asynchronous catalog arrives.
  const text = () => typeof props.query === 'object' ? props.query.text : props.query ?? '';
  // The phone's ordinal must match the visible list until the user edits or closes it.
  const menus = createMemo(() => typeof props.query === 'object' ? [] : searchMenus(text()));
  const results = createMemo(() => typeof props.query === 'object' ? props.query.rows
    : props.snapshot ? searchSettings(props.snapshot, text(), props.locale) : []);
  function keys(event: KeyboardEvent) {
    if (event.isComposing || event.altKey || event.metaKey || event.ctrlKey) return;
    const target = event.target;
    if (!(target instanceof HTMLInputElement || target instanceof HTMLAnchorElement)) return;
    const group = target.closest('dialog');
    if (!group) return;
    const links = Array.from(group.querySelectorAll<HTMLAnchorElement>('a[href]'));
    if (event.key === 'Enter' && target instanceof HTMLInputElement && links.length) {
      event.preventDefault();
      links[0].click();
    }
    if (!['ArrowUp', 'ArrowDown'].includes(event.key) || !links.length) return;
    const items = [group.querySelector('input')!, ...links];
    const delta = event.key === 'ArrowDown' ? 1 : -1;
    event.preventDefault();
    items[(items.indexOf(target) + delta + items.length) % items.length].focus();
  }
  return (
    <Dialog open={props.query !== undefined} title={props.t('paletteTitle')}
      closeLabel={props.t('close')} onClose={() => props.change(undefined)}>
      <div class="app-prefs-group" onKeyDown={keys}>
        <SearchField autofocus value={text()} onInput={props.change}
          placeholder={props.t('searchMenus')} ariaLabel={props.t('searchMenus')} clearLabel={props.t('clear')} />
        <Show when={text().trim()}>
          <Show when={menus().length}><MenuList entries={menus()} t={props.t} /></Show>
          <Show when={results().length}><LinkList entries={results()} /></Show>
          <Show when={!menus().length && !results().length}>
            <p role="status">{props.t(props.settingsStatus ?? 'paletteNoResults')}</p>
          </Show>
        </Show>
      </div>
    </Dialog>
  );
}
