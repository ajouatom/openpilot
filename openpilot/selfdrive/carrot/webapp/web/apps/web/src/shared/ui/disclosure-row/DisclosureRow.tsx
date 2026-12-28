import { Show } from 'solid-js';
import { IconChevronRight } from '@carrot/ui';
import './disclosure-row.css';

/** Use directly inside details so the browser owns state and keyboard activation. */
export function DisclosureRow(props: { label: string; count?: string }) {
  return (
    <summary class="disclosure-row cw-section-label">
      <span>{props.label}</span>
      <Show when={props.count !== undefined}>
        <span class="disclosure-row__count">{props.count}</span>
      </Show>
      <IconChevronRight class="disclosure-row__icon" />
    </summary>
  );
}
