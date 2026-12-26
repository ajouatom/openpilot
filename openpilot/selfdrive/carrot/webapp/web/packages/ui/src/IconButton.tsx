import type { JSX } from '@solidjs/web';
import type { ButtonProps } from './Button';

export interface IconButtonProps {
  children?: JSX.Element;
  /** Required accessible name: icon-only controls have no visible text. */
  label: string;
  title?: string;
  'aria-haspopup'?: ButtonProps['aria-haspopup'];
  'aria-keyshortcuts'?: string;
  size?: 'sm' | 'md';
  /** A floating button keeps its own surface over a picture or a map. */
  variant?: 'plain' | 'floating';
  disabled?: boolean;
  /** When defined, renders aria-pressed for toggle icon buttons (for example favorite). */
  pressed?: boolean;
  class?: string;
  onClick?: () => void;
}

export function IconButton(props: IconButtonProps) {
  const classes = () =>
    ['cw-icon-btn', props.size === 'sm' ? 'cw-icon-btn--sm' : '',
      props.variant === 'floating' ? 'cw-icon-btn--floating' : '', props.class ?? '']
      .filter(Boolean)
      .join(' ');

  return (
    <button
      type="button"
      class={classes()}
      aria-label={props.label}
      aria-haspopup={props['aria-haspopup']}
      aria-keyshortcuts={props['aria-keyshortcuts']}
      aria-pressed={props.pressed === undefined ? undefined : props.pressed ? 'true' : 'false'}
      title={props.title ?? props.label}
      disabled={props.disabled}
      onClick={() => props.onClick?.()}
    >
      {props.children}
    </button>
  );
}

export const iconButtonMeta = {
  name: 'IconButton',
  status: 'alpha',
  summary: '아이콘 전용 제어. 접근성 이름을 필수로 받고 44px 터치 타깃을 유지한다.',
  tokens: ['icon-button.*', 'size.touch', 'icon-button.radius'],
} as const;
