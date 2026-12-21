import { Show } from 'solid-js';
import { IconCheck, IconChevronRight } from '@carrot/ui';

interface ListRowProps {
  title: string;
  meta?: string;
  /** Shows the selected mark instead of the forward chevron. */
  active?: boolean;
  /** Set for single-select lists where clicking selects instead of navigating. */
  pressed?: boolean;
  onSelect: () => void;
}

/** Single-line list button for makers, models and similar dense choices. */
export function ListRow(props: ListRowProps) {
  return (
    <button
      type="button"
      class={`intro-row${props.active ? ' is-active' : ''}`}
      aria-pressed={props.pressed === undefined ? undefined : props.pressed ? 'true' : 'false'}
      onClick={() => props.onSelect()}
    >
      <span class="intro-row__title">{props.title}</span>
      <Show when={props.meta}>
        <span class="intro-row__meta">{props.meta}</span>
      </Show>
      <span class="intro-row__chevron" aria-hidden="true">
        <Show when={props.active} fallback={<IconChevronRight />}>
          <IconCheck />
        </Show>
      </span>
    </button>
  );
}
