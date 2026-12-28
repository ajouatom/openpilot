import { createUniqueId } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import { t } from '@/shared/i18n';
import './confirm-action.css';

export interface ConfirmActionDialogProps {
  open: boolean;
  title: string;
  body: string;
  confirmLabel: string;
  cancelLabel: string;
  onConfirm: () => void;
  onClose: () => void;
}

/**
 * Shared destructive/irreversible confirmation dialog. The cancel action is
 * focused by default; confirming uses the danger button style and only calls
 * the caller's handler once per activation.
 */
export function ConfirmActionDialog(props: ConfirmActionDialogProps) {
  const description = createUniqueId();
  return (
    <Dialog
      describedBy={description}
      open={props.open}
      title={props.title}
      closeLabel={t('close')}
      onClose={() => props.onClose()}
      class="confirm-action"
      footer={
        <>
          <Button variant="secondary" onClick={() => props.onClose()}>
            {props.cancelLabel}
          </Button>
          <Button variant="danger" onClick={() => props.onConfirm()}>
            {props.confirmLabel}
          </Button>
        </>
      }
    >
      <p id={description} class="confirm-action__message">{props.body}</p>
    </Dialog>
  );
}
