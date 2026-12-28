import { createMemo, For, onSettled, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { JobInbox } from '../../notifications/source';
import { labels } from '../labels';
import { DriveStatus } from './Drive';
import { driveJobId } from './drive-job';
import { uploadLabels } from './labels';
import { UploadStatus } from './UploadStatus';

/** Every transfer the device still remembers, started from this tab or another one. */
export function TransferHistory(props: { inbox: JobInbox; locale: Locale; close: () => void }) {
  const t = () => uploadLabels[props.locale];
  const logs = () => labels[props.locale];
  const { inbox } = props;
  // Keep each transfer's controls and open details mounted across job updates.
  const ids = createMemo(() => inbox.ids().filter(id => inbox.entries().get(id)?.kind === 'log_upload'));
  const drive = driveJobId();
  const refresh = () => void inbox.refresh();
  onSettled(refresh);
  return (
    <Dialog open title={t().history} closeLabel={logs().close} onClose={props.close} class="log-jobs"
      footer={<Button onClick={props.close}>{logs().close}</Button>}>
      <Show when={inbox.failed()}>
        <div class="device-logs__status" data-error="transfers">
          <span role="alert">{t().historyError}</span>
          <Button size="sm" onClick={refresh}>{logs().retry}</Button>
        </div>
      </Show>
      <Show when={drive}>{id => <DriveStatus id={id()} locale={props.locale} />}</Show>
      <Show when={inbox.loaded()} fallback={
        <Show when={!inbox.failed()}><span role="status"><Spinner size="sm" /> {logs().loading}</span></Show>
      }>
        <For each={ids()} fallback={
          <Show when={!drive}><p class="cw-supporting-text" role="status">{t().noHistory}</p></Show>
        }>{id =>
          <UploadStatus id={id} locale={props.locale} canCancel={inbox.canCancel()} canRetry={inbox.canRetryUpload()}
            onRetried={refresh} />
        }</For>
      </Show>
    </Dialog>
  );
}
