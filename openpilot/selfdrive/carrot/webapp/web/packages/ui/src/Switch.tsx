export interface SwitchProps {
  checked: boolean;
  onChange: (checked: boolean) => void;
  /** Accessible name; pair with a visible label in the surrounding row. */
  label: string;
  disabled?: boolean;
  id?: string;
}

export function Switch(props: SwitchProps) {
  return (
    <button
      id={props.id}
      type="button"
      role="switch"
      class="cw-switch"
      aria-checked={props.checked ? 'true' : 'false'}
      aria-label={props.label}
      disabled={props.disabled}
      onClick={() => props.onChange(!props.checked)}
    >
      <span class="cw-switch__thumb" aria-hidden="true" />
    </button>
  );
}

export const switchMeta = {
  name: 'Switch',
  status: 'alpha',
  summary: '즉시 적용되는 켜기/끄기. role=switch와 aria-checked로 상태를 노출한다.',
  tokens: [
    'switch.track.bg.on/off/disabled',
    'switch.thumb.bg.on/off',
    'switch.track.width/height',
    'switch.thumb.size',
    'switch.thumb.radius',
    'switch.focus.ring',
  ],
} as const;
