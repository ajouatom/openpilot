import { Show } from 'solid-js';
import { IconCheck, IconChevronRight } from '@carrot/ui';

interface OptionCardProps {
  title: string;
  description?: string;
  /** Selected state; paired with aria-pressed when the card is a single-select option. */
  active?: boolean;
  pressed?: boolean;
  onSelect: () => void;
}

/** Large choice card used for HDA and driving-control options. */
export function OptionCard(props: OptionCardProps) {
  return (
    <button
      type="button"
      class={`intro-option${props.active ? ' is-active' : ''}`}
      aria-pressed={props.pressed === undefined ? undefined : props.pressed ? 'true' : 'false'}
      onClick={() => props.onSelect()}
    >
      <span class="intro-option__body">
        <span class="intro-option__title">{props.title}</span>
        <Show when={props.description}>
          <span class="intro-option__desc">{props.description}</span>
        </Show>
      </span>
      <span class="intro-option__indicator" aria-hidden="true">
        <Show when={props.active} fallback={<IconChevronRight />}>
          <IconCheck />
        </Show>
      </span>
    </button>
  );
}
