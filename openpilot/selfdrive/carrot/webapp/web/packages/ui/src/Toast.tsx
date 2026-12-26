import { createEffect, createSignal } from 'solid-js';

export interface ToastProps {
  message?: string;
  class?: string;
}

/** Polite live-region toast; keeps last copy during exit transition for smooth fade-out. */
export function Toast(props: ToastProps) {
  const [renderedMessage, setRenderedMessage] = createSignal('');

  createEffect(
    () => props.message,
    (msg) => {
      if (msg) setRenderedMessage(msg);
    },
  );

  const isOpen = () => Boolean(props.message);

  return (
    <div
      class={`cw-toast${props.class ? ` ${props.class}` : ''}`}
      role="status"
      aria-live="polite"
      aria-hidden={!isOpen() ? 'true' : undefined}
      data-open={isOpen() ? 'true' : 'false'}
    >
      {renderedMessage()}
    </div>
  );
}

export const toastMeta = {
  name: 'Toast',
  status: 'alpha',
  summary: '저장·초기화 결과를 알리는 짧은 피드백. 포커스를 가로채지 않고 부드럽게 나타났다가 퇴장한다.',
  tokens: ['toast.bg', 'toast.fg', 'toast.border', 'toast.radius', 'toast.shadow', 'toast.padding.x/y', 'toast.max-width'],
} as const;
