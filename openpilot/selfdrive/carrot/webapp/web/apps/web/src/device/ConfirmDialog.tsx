import { createUniqueId } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';

/** Asks before something is removed. Cancel comes first and takes the focus. */
export function ConfirmDialog(props: {
  open: boolean; title: string; body: string; confirmLabel: string; cancelLabel: string; closeLabel: string;
  class?: string; disabled?: boolean; onConfirm: () => void; onClose: () => void;
}) {
  const description = createUniqueId();
  return (
    <Dialog class={props.class} open={props.open} title={props.title} closeLabel={props.closeLabel} describedBy={description}
      onClose={() => props.onClose()} footer={<>
        <Button variant="secondary" onClick={() => props.onClose()}>{props.cancelLabel}</Button>
        <Button variant="danger" disabled={props.disabled} onClick={() => props.onConfirm()}>{props.confirmLabel}</Button>
      </>}>
      <p id={description}>{props.body}</p>
    </Dialog>
  );
}
