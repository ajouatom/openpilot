import { For, Show } from 'solid-js';
import { Button, Dialog, ProgressBar } from '@carrot/ui';
import {
  cancelTransfer, formatLocalDateTime, logsSnapshot, retryTransfer, summarizeTransfer,
  transferJobs, type TransferJob,
} from '@/entities/logs';
import { uploadAvailable } from '@/entities/web-settings';
import { t } from '@/shared/i18n';

const phases = {
  queued: 'logsJobQueued', preparing: 'logsJobPreparing', uploading: 'logsJobUploading',
  notifying: 'logsJobNotifying', complete: 'logsJobComplete', canceled: 'logsJobCanceled', failed: 'logsJobFailed',
} as const;

export function TransferHistory(props: { open: boolean; onClose: () => void }) {
  // Keep each job's controls and expanded details mounted across progress snapshots.
  const jobById = (id: string) => transferJobs().find((job) => job.id === id)!;
  return (
    <Dialog open={props.open} title={t('logsJobs')} closeLabel={t('close')} onClose={props.onClose}
      class="log-jobs" footer={<Button onClick={props.onClose}>{t('close')}</Button>}>
      <Show when={props.open}>
        <p class="cw-supporting-text">{t('logsJobDemo')}</p>
        <For each={transferJobs().map((job) => job.id)}
          fallback={<p class="cw-supporting-text">{t('logsJobsEmpty')}</p>}>
          {(id) => <TransferResult job={jobById(id)} />}
        </For>
      </Show>
    </Dialog>
  );
}

function TransferResult(props: { job: TransferJob }) {
  return (
    <section class="log-job" data-status={props.job.status} data-phase={props.job.phase}>
      <div class="log-job__line">
        <h3 class="cw-section-label" aria-live="polite">{t(phases[props.job.phase])}</h3>
        <span class="cw-supporting-text">{formatLocalDateTime(props.job.created_at)}</span>
      </div>
      <bdi dir="ltr">{t('prefDemo')}</bdi>
      <span>{t('logsSendSummary', { count: props.job.step_total, files: props.job.files })}
        {' · '}{t(props.job.includeAllFiles ? 'logsSendAllFiles' : 'logsSendDefault')}</span>
      <ProgressBar value={props.job.progress} ariaLabel={t('logsJobProgress')} />
      <div class="log-job__line cw-supporting-text">
        <span>{t('logsJobResult', { current: props.job.step_current, total: props.job.step_total })}</span>
        <span>{props.job.progress}%</span>
      </div>
      <details>
        <summary>{t('logsJobFiles')}</summary>
        <ul>
          <For each={summarizeTransfer(logsSnapshot(), props.job)?.summaries ?? []}>
            {(entry) => <li><bdi>{entry.segment}</bdi><div class="cw-supporting-text">{entry.files.join(' · ')}</div></li>}
          </For>
        </ul>
      </details>
      <Show when={props.job.status === 'failed'}><span role="alert">{t('logsJobError')}</span></Show>
      <Show when={props.job.status === 'running'}>
        <Button size="sm" onClick={() => cancelTransfer(props.job.id)}>{t('logsJobCancel')}</Button>
      </Show>
      <Show when={props.job.status === 'failed' || props.job.status === 'canceled'}>
        <Button size="sm" disabled={!uploadAvailable()} onClick={() => retryTransfer(props.job.id)}>{t('retry')}</Button>
      </Show>
    </section>
  );
}
