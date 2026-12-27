import { Show, createEffect, createSignal, createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { watchPopup } from './popupEvents';

export interface TooltipProps {
  /** What the button shows. Dotted, so that touch users see it opens something. */
  children: JSX.Element;
  /** Accessible name of the button. Starts with the text on screen or contains it. */
  label: string;
  /** Short plain text of the bubble. */
  text: string;
  class?: string;
}

/** A short note about a value. A tap opens it, so it also works without a mouse. */
export function Tooltip(props: TooltipProps) {
  const id = createUniqueId();
  const [open, setOpen] = createSignal(false);
  let anchor: HTMLSpanElement | undefined;
  let bubble: HTMLSpanElement | undefined;

  const trigger = () => anchor?.querySelector('button');
  const close = (restoreFocus = false) => {
    setOpen(false);
    if (restoreFocus) trigger()?.focus({ preventScroll: true });
  };

  const place = (button: HTMLElement, panel: HTMLElement) => {
    const at = button.getBoundingClientRect();
    const px = (token: string) => Number.parseFloat(getComputedStyle(panel).getPropertyValue(token)) || 0;
    const margin = px('--cw-space-2');
    const { offsetWidth: width, offsetHeight: height } = panel;
    const middle = at.left + at.width / 2;
    const left = Math.max(margin, Math.min(middle - width / 2, document.documentElement.clientWidth - margin - width));
    const above = at.top - height - margin;
    const top = above < margin ? at.bottom + margin : above;
    panel.style.left = `${Math.round(left)}px`;
    panel.style.top = `${Math.round(top)}px`;
    panel.style.setProperty('--_tip', `${Math.round(middle - left)}px`);
    panel.dataset.placement = above < margin ? 'bottom' : 'top';
  };

  createEffect(open, (isOpen) => {
    const button = trigger();
    if (!isOpen || !button || !bubble) return;
    const panel = bubble;
    // The top layer keeps the bubble above the cards that follow.
    if (typeof panel.showPopover === 'function') {
      panel.popover = 'manual';
      panel.showPopover();
    }
    place(button, panel);
    return watchPopup(panel, close, () => close());
  });

  return (
    <span class={props.class ? `cw-tooltip ${props.class}` : 'cw-tooltip'} ref={anchor}
      onKeyDown={(event) => {
        if (event.key !== 'Escape' || !open()) return;
        event.preventDefault();
        event.stopPropagation();
        close(true);
      }}>
      <button type="button" class="cw-tooltip__trigger" aria-label={props.label} aria-expanded={open() ? 'true' : 'false'}
        aria-describedby={open() ? id : undefined} onClick={() => setOpen(!open())}>
        {props.children}
      </button>
      <Show when={open()}>
        <span ref={bubble} class="cw-tooltip__bubble" role="tooltip" id={id}>{props.text}</span>
      </Show>
      <span class="cw-visually-hidden" role="status">{open() ? props.text : ''}</span>
    </span>
  );
}

export const tooltipMeta = {
  name: 'Tooltip',
  status: 'alpha',
  summary: '값을 누르면 짧은 설명을 말풍선으로 보여 줍니다.',
  tokens: ['tooltip.*'],
} as const;
