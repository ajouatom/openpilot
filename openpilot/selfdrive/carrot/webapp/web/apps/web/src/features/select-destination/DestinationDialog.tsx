import { Show } from 'solid-js';
import { Dialog } from '@carrot/ui';
import { t } from '@/shared/i18n';
import { DestinationPicker } from './DestinationPicker';

export function DestinationDialog(props: { open: boolean; billing: boolean; onClose: () => void }) {
  return (
    <Dialog wide backBehavior="route" class="destination-dialog" open={props.open} onClose={props.onClose}
      title={t('destinationMenu')} closeLabel={t('close')}>
      <Show when={props.open}>
        <DestinationPicker billing={props.billing} onChoose={props.onClose} />
      </Show>
    </Dialog>
  );
}
