import { Show } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { JobInbox } from '../../notifications/source';
import { labels } from '../labels';
import { DriveStatus } from './Drive';
import { uploadLabels } from './labels';
import { UploadStatus } from './UploadStatus';

/** One transfer from its first byte to its result. The device goes on when this closes. */
export function TransferDialog(props: { id: string; drive?: boolean; inbox: JobInbox; locale: Locale; close: () => void }) {
  return (
    <Dialog open title={uploadLabels[props.locale].details} closeLabel={labels[props.locale].close}
      class="log-upload-details" onClose={props.close}
      footer={<Button onClick={props.close}>{labels[props.locale].close}</Button>}>
      <Show when={props.drive} fallback={
        <UploadStatus id={props.id} locale={props.locale} canCancel={props.inbox.canCancel()}
          canRetry={props.inbox.canRetryUpload()} />
      }><DriveStatus id={props.id} locale={props.locale} keeps /></Show>
    </Dialog>
  );
}
