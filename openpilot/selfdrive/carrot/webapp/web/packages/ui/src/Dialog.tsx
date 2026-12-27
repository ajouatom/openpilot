import { Show, createEffect, createMemo, createUniqueId } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconButton } from './IconButton';
import { IconClose } from './icons';
import { registerDismissLayer } from './dismissLayer';

export interface DialogProps {
  open: boolean;
  title: JSX.Element;
  closeLabel: string;
  /** The host already has a distinct history entry for this dialog. */
  backBehavior?: 'dismiss' | 'route';
  /** ID of a short explanation, especially for irreversible actions. */
  describedBy?: string;
  onClose: () => void;
  children?: JSX.Element;
  /** Inline actions between the accessible title and close button. */
  headerActions?: JSX.Element;
  footer?: JSX.Element;
  /** Allow keyboard scrolling of content without its own interactive elements. */
  focusableBody?: boolean;
  wide?: boolean;
  class?: string;
}

/**
 * Shared modal dialog built on the native <dialog> element (top layer, focus
 * trap, Esc). Close on disposal too, including conditionally mounted dialogs.
 */
export function Dialog(props: DialogProps) {
  let ref: HTMLDialogElement | undefined;
  const titleId = createUniqueId();
  // A host may work `open` out from a value that changes while the dialog stays open, such as
  // the text of a search. Closing and opening again would end the word that is being typed.
  const open = createMemo(() => props.open);

  createEffect(
    open,
    (open) => {
      const el = ref;
      if (!el) return;
      if (open) {
        if (!el.open) {
          const invoker = document.activeElement;
          const invokedByKeyboard = invoker?.matches(':focus-visible') ?? false;
          el.showModal();
          const unregister = props.backBehavior === 'route' ? undefined : registerDismissLayer(() => props.onClose());
          queueMicrotask(() => {
            if (!el.isConnected || !el.open || !el.contains(document.activeElement)) return;
            const explicit = el.querySelector<HTMLElement>('[data-autofocus]:not(:disabled, [hidden], [hidden] *)');
            const target =
              explicit ??
              el.querySelector<HTMLElement>(
                '.cw-dialog__body :is(input, select, button):not(:disabled, [type="search"], [type="hidden"], [tabindex="-1"], [hidden], [hidden] *)',
              ) ??
              el.querySelector<HTMLElement>('.cw-dialog__foot button:enabled');
            if (!target) return;
            target.focus({
              preventScroll: true,
              focusVisible: invokedByKeyboard || Boolean(explicit),
            } as FocusOptions);
          });
          return () => {
            unregister?.();
            if (el.open) el.close();
            // Conditional parents may have already detached the native dialog.
            if (document.activeElement === document.body && invoker instanceof HTMLElement && invoker.isConnected) {
              invoker.focus({ preventScroll: true });
            }
          };
        }
      } else if (el.open) {
        el.close();
      }
    },
  );

  return (
    <dialog
      ref={ref}
      class={`cw-dialog${props.wide ? ' cw-dialog--wide' : ''}${props.class ? ` ${props.class}` : ''}`}
      aria-labelledby={titleId}
      aria-describedby={props.describedBy}
      onCancel={(event) => {
        event.preventDefault();
        props.onClose();
      }}
      onKeyDown={(event) => {
        // Native <dialog> cancel is skipped when an inner control (e.g. a
        // type=search input) consumes Escape first, so close explicitly.
        if (event.key === 'Escape' && !event.isComposing && !event.defaultPrevented) {
          event.preventDefault();
          props.onClose();
        }
      }}
      onClick={(event) => {
        if (event.target === ref) props.onClose();
      }}
    >
      <div class="cw-dialog__head">
        <h2 id={titleId} class="cw-dialog__title">
          {props.title}
        </h2>
        {props.headerActions}
        <IconButton label={props.closeLabel} size="sm" onClick={() => props.onClose()}>
          <IconClose class="cw-icon cw-icon--sm" />
        </IconButton>
      </div>
      <div class="cw-dialog__body" tabindex={props.focusableBody ? 0 : undefined}
        role={props.focusableBody ? 'region' : undefined} aria-labelledby={props.focusableBody ? titleId : undefined}>
        {props.children}
      </div>
      <Show when={props.footer}>
        <div class="cw-dialog__foot">{props.footer}</div>
      </Show>
    </dialog>
  );
}

export const dialogMeta = {
  name: 'Dialog',
  status: 'alpha',
  summary: '네이티브 dialog 기반 모달. 열 때 첫 컨트롤로 포커스, 닫을 때 호출 버튼으로 복귀한다.',
  tokens: ['dialog.bg', 'dialog.border', 'dialog.radius', 'dialog.shadow', 'dialog.scrim', 'dialog.padding', 'dialog.gap'],
} as const;
