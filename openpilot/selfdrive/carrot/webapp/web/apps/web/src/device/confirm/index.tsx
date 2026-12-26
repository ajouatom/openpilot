import { createUniqueId, Show } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import type { JSX } from '@solidjs/web';
import './confirm.css';

/** Asks once before a change. Cancel comes first and holds the focus. `lead` names what is changed. */
export function ConfirmDialog(props: {
  title: string; body: string; confirmLabel: string; cancelLabel: string; closeLabel: string;
  lead?: string; variant?: 'primary' | 'danger'; disabled?: boolean; class?: string; children?: JSX.Element; onConfirm: () => void; onClose: () => void;
}) {
  const id = createUniqueId();
  return (
    <Dialog open class={'device-confirm ' + (props.class ?? '')} describedBy={id} title={props.title}
      closeLabel={props.closeLabel} onClose={props.onClose} footer={<>
        <Button class="device-confirm__cancel" onClick={props.onClose}>{props.cancelLabel}</Button>
        <Button class="device-confirm__submit" variant={props.variant ?? 'danger'} disabled={props.disabled} onClick={props.onConfirm}>
          {props.confirmLabel}</Button>
      </>}>
      <div id={id} class="device-confirm__body">
        <Show when={props.lead}><strong>{props.lead}</strong></Show>
        <p class="device-confirm__message">{props.body}</p>
      </div>
      {props.children}
    </Dialog>
  );
}
