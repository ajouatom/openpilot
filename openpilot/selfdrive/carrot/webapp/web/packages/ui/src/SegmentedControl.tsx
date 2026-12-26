import { For } from 'solid-js';
import { SlidingIndicator } from './SlidingIndicator';

export interface SegmentedOption {
  value: string;
  label: string;
  disabled?: boolean;
}

export interface SegmentedControlProps {
  value: string;
  options: readonly SegmentedOption[];
  onChange: (value: string) => void;
  ariaLabel: string;
  size?: 'sm' | 'md';
  /** Use inset for view filters where a primary action should remain more prominent. */
  appearance?: 'default' | 'inset';
  disabled?: boolean;
  class?: string;
}

export function SegmentedControl(props: SegmentedControlProps) {
  const classes = () =>
    [
      'cw-segmented',
      props.size === 'sm' ? 'cw-segmented--sm' : '',
      props.appearance === 'inset' ? 'cw-segmented--inset' : '',
      props.class ?? '',
    ]
      .filter(Boolean)
      .join(' ');

  return (
    <div class={classes()} role="group" aria-label={props.ariaLabel}>
      <SlidingIndicator
        track={`${props.value}|${props.options.map((o) => o.label).join(',')}`}
        class="cw-indicator--segmented"
      />
      <For each={props.options}>
        {(option) => (
          <button
            type="button"
            class="cw-segmented__item"
            aria-pressed={props.value === option.value ? 'true' : 'false'}
            disabled={props.disabled || option.disabled}
            onClick={() => props.onChange(option.value)}
          >
            {option.label}
          </button>
        )}
      </For>
    </div>
  );
}

export const segmentedControlMeta = {
  name: 'SegmentedControl',
  status: 'alpha',
  summary: '즉시 바뀌는 배타 선택 그룹. 항목이 2~4개로 짧을 때 사용하고 길면 Select를 쓴다.',
  tokens: [
    'segmented.bg',
    'segmented.border',
    'segmented.radius',
    'segmented.padding',
    'size.touch',
    'border.subtle',
    'accent.soft.bg',
    'accent.soft.fg',
    'segmented.item.bg.selected',
    'segmented.item.fg.selected',
    'segmented.item.radius',
    'segmented.item.shadow.selected',
  ],
} as const;
