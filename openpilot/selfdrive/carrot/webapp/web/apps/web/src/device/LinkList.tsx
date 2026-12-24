import { For, Show } from 'solid-js';
import { IconChevronRight } from '@carrot/ui';

type Entry = { href: string; title: string; detail?: string };

export function LinkList(props: { entries: readonly Entry[]; compact?: boolean }) {
  return (
    <ul class={props.compact ? 'app-sheet-list app-sheet-list--compact' : 'app-sheet-list'}>
      <For each={props.entries}>{item =>
        <li>
          <a class="app-sheet-option" href={item.href}>
            <span class="app-sheet-option__copy">
              <span class="app-sheet-option__title">{item.title}</span>
              <Show when={item.detail}><span class="cw-supporting-text">{item.detail}</span></Show>
            </span>
            <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
          </a>
        </li>
      }</For>
    </ul>
  );
}
