import { Show, createUniqueId } from 'solid-js';
import type { ControlLabel } from './controlLabel';

export type CheckboxProps = ControlLabel & {
  checked: boolean;
  /** Native mixed state for a partially selected group. */
  indeterminate?: boolean;
  onChange: (checked: boolean) => void;
  description?: string;
  disabled?: boolean;
  class?: string;
};

/**
 * Native checkbox with a tokenized 22px box inside a 44px hit target.
 * Supports visible label/description or an aria-label for list selection.
 */
export function Checkbox(props: CheckboxProps) {
  const id = createUniqueId();
  const classes = () =>
    [
      'cw-checkbox',
      props.disabled ? 'cw-checkbox--disabled' : '',
      props.label || props.description ? 'cw-checkbox--labeled' : '',
      props.class ?? '',
    ]
      .filter(Boolean)
      .join(' ');
  const labelId = () => props.description && props.label ? id + '-label' : undefined;
  const descId = () => (props.description ? `${id}-desc` : undefined);

  return (
    <label class={classes()} for={id}>
      <input
        id={id}
        type="checkbox"
        class="cw-checkbox__input"
        checked={props.checked}
        prop:indeterminate={props.indeterminate ?? false}
        disabled={props.disabled}
        aria-label={props.label ? undefined : props.ariaLabel}
        aria-labelledby={labelId()}
        aria-describedby={descId()}
        onChange={(event) => props.onChange(event.currentTarget.checked)}
      />
      <span class="cw-checkbox__box" aria-hidden="true">
        <svg class="cw-checkbox__mark" viewBox="0 0 24 24" aria-hidden="true">
          <path
            d={props.indeterminate ? 'M5 12h14' : 'm5 12.5 4.5 4.5L19 7'}
            fill="none"
            stroke="currentColor"
            stroke-width="2.4"
            stroke-linecap="round"
            stroke-linejoin="round"
          />
        </svg>
      </span>
      <Show when={props.label || props.description}>
        <span class="cw-checkbox__copy">
          <Show when={props.label}>
            <span id={labelId()} class="cw-checkbox__label">{props.label}</span>
          </Show>
          <Show when={props.description}>
            <span id={descId()} class="cw-checkbox__desc">
              {props.description}
            </span>
          </Show>
        </span>
      </Show>
    </label>
  );
}

export const checkboxMeta = {
  name: 'Checkbox',
  status: 'alpha',
  summary: '독립 선택을 위한 네이티브 체크박스. 22px 상자·44px 히트 영역과 라벨/설명 슬롯을 제공한다.',
  tokens: [
    'checkbox.box.size',
    'checkbox.box.radius',
    'checkbox.box.bg.*',
    'checkbox.box.border.*',
    'checkbox.box.mark.*',
    'checkbox.hit.size',
    'checkbox.label.*',
    'checkbox.focus.ring',
  ],
} as const;
