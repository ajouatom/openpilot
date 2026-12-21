import type { JSX } from '@solidjs/web';

export type ButtonVariant = 'primary' | 'secondary' | 'ghost' | 'weak' | 'danger';

export interface ButtonProps {
  children?: JSX.Element;
  variant?: ButtonVariant;
  size?: 'sm' | 'md' | 'lg';
  type?: 'button' | 'submit' | 'reset';
  disabled?: boolean;
  class?: string;
  title?: string;
  'aria-label'?: string;
  'aria-haspopup'?: 'dialog' | 'menu' | 'listbox' | 'true' | 'false';
  'aria-expanded'?: boolean;
  'aria-controls'?: string;
  /** When defined, renders aria-pressed for toggle text buttons. */
  pressed?: boolean;
  onClick?: () => void;
}

export function Button(props: ButtonProps) {
  const classes = () =>
    [
      'cw-btn',
      props.variant ? `cw-btn--${props.variant}` : 'cw-btn--secondary',
      props.size === 'sm' ? 'cw-btn--sm' : props.size === 'lg' ? 'cw-btn--lg' : '',
      props.class ?? '',
    ]
      .filter(Boolean)
      .join(' ');

  return (
    <button
      type={props.type ?? 'button'}
      class={classes()}
      disabled={props.disabled}
      title={props.title}
      aria-label={props['aria-label']}
      aria-haspopup={props['aria-haspopup']}
      aria-expanded={props['aria-expanded'] === undefined ? undefined : props['aria-expanded'] ? 'true' : 'false'}
      aria-controls={props['aria-controls']}
      aria-pressed={props.pressed === undefined ? undefined : props.pressed ? 'true' : 'false'}
      onClick={() => props.onClick?.()}
    >
      {props.children}
    </button>
  );
}

export const buttonMeta = {
  name: 'Button',
  status: 'alpha',
  summary: 'primary/secondary/ghost/weak/danger 행동 버튼. 텍스트 라벨로 결과를 설명한다.',
  tokens: [
    'button.bg.*',
    'button.fg.*',
    'button.height.*',
    'button.padding.x.*',
    'button.radius',
    'button.shadow.default/hover',
  ],
} as const;
