import { Show, createUniqueId } from 'solid-js';
import type { ControlLabel } from './controlLabel';

export type RadioProps = ControlLabel & {
  name: string;
  value: string;
  checked: boolean;
  onChange: (value: string) => void;
  description?: string;
  disabled?: boolean;
  class?: string;
};

/**
 * Native radio wrapped in a 44px label hit target. Group related radios in
 * <fieldset>/<legend> or role="radiogroup" at the call site.
 */
export function Radio(props: RadioProps) {
  const id = createUniqueId();
  const classes = () =>
    [
      'cw-radio',
      props.disabled ? 'cw-radio--disabled' : '',
      props.label || props.description ? 'cw-radio--labeled' : '',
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
        type="radio"
        class="cw-radio__input"
        name={props.name}
        value={props.value}
        checked={props.checked}
        disabled={props.disabled}
        aria-label={props.label ? undefined : props.ariaLabel}
        aria-labelledby={labelId()}
        aria-describedby={descId()}
        onChange={(event) => {
          if (event.currentTarget.checked) props.onChange(props.value);
        }}
      />
      <span class="cw-radio__circle" aria-hidden="true">
        <span class="cw-radio__dot" />
      </span>
      <Show when={props.label || props.description}>
        <span class="cw-radio__copy">
          <Show when={props.label}>
            <span id={labelId()} class="cw-radio__label">{props.label}</span>
          </Show>
          <Show when={props.description}>
            <span id={descId()} class="cw-radio__desc">
              {props.description}
            </span>
          </Show>
        </span>
      </Show>
    </label>
  );
}

export const radioMeta = {
  name: 'Radio',
  status: 'alpha',
  summary: '여러 옵션 중 하나를 선택하는 네이티브 라디오. 모서리를 둥글린 22px 상자 안에 8px 점으로 선택을 표시하며, 터치 영역은 44px 이상이다.',
  tokens: [
    'radio.circle.size',
    'radio.circle.radius',
    'radio.circle.bg.*',
    'radio.circle.border.*',
    'radio.circle.mark.fg',
    'radio.mark.size',
    'radio.hit.size',
    'radio.label.*',
    'radio.focus.ring',
  ],
} as const;
