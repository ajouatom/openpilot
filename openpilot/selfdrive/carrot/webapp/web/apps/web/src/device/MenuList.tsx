import { For, Show } from 'solid-js';
import { Dialog, IconChevronRight, SearchField } from '@carrot/ui';
import { searchMenus, type Menu } from './menus';

type Translate = (key: Menu['labelKey']) => string;

export function MenuList(props: { entries: readonly Menu[]; t: Translate }) {
  return (
    <ul class="app-sheet-list">
      <For each={props.entries}>{item =>
        <li>
          <a class="app-sheet-option" href={item.href}>
            <span class="app-sheet-option__title">{props.t(item.labelKey)}</span>
            <IconChevronRight class="cw-icon cw-icon--sm" />
          </a>
        </li>
      }</For>
    </ul>
  );
}

export function MenuSearch(props: {
  t: Translate; query: string | undefined; change: (value: string | undefined) => void;
}) {
  const results = () => searchMenus(props.query ?? '');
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
        <SearchField autofocus value={props.query ?? ''} onInput={props.change}
          placeholder={props.t('searchMenus')} ariaLabel={props.t('searchMenus')} clearLabel={props.t('clear')} />
        <Show when={props.query?.trim()}>
          <Show when={results().length} fallback={<p role="status">{props.t('paletteNoResults')}</p>}>
            <MenuList entries={results()} t={props.t} />
          </Show>
        </Show>
      </div>
    </Dialog>
  );
}
