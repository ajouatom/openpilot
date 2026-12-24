import { For, Show, createEffect, createMemo, createSignal, createUniqueId } from 'solid-js';
import { Button, Dialog, Radio } from '@carrot/ui';
import {
  DEFAULT_UPLOAD_KINDS, enqueueTransfer, logsSnapshot, summarizeTransfer, type LogTransferRequest,
} from '@/entities/logs';
import { uploadAvailable } from '@/entities/web-settings';
import { t } from '@/shared/i18n';

export function transferMessage(request: LogTransferRequest) {
  const summary = summarizeTransfer(logsSnapshot(), request);
  if (!summary) return t('logsSendUnavailable');
  return t(request.includeAllFiles ? 'logsSendToastAllFiles' : 'logsSendToast', {
    count: summary.count,
    target: t('prefDemo'),
  });
}

export interface LogSendDialogProps {
  open: boolean;
  segments: readonly string[];
  sourceLabel?: string;
  onClose: () => void;
  onSend: (request: LogTransferRequest) => void;
}

/** One confirmation step for the file scope and the current server's upload summary. */
export function LogSendDialog(props: LogSendDialogProps) {
  const groupName = createUniqueId();
  const [allFiles, setAllFiles] = createSignal(false);
  createEffect(() => props.open, (open) => {
    if (!open) setAllFiles(false);
  });

  const request = createMemo<LogTransferRequest>(() => ({
    segments: [...new Set(props.segments)],
    includeAllFiles: allFiles(),
  }));
  const summary = createMemo(() => props.open && uploadAvailable()
    ? summarizeTransfer(logsSnapshot(), request()) : null);

  const send = () => {
    if (!summary()) return;
    const payload = request();
    if (enqueueTransfer(payload)) props.onSend(payload);
  };

  return (
    <Dialog
      open={props.open}
      title={t('logsSendTitle')}
      closeLabel={t('close')}
      onClose={() => props.onClose()}
      class="log-send"
      footer={
        <>
          <Button variant="secondary" onClick={() => props.onClose()}>
            {t('cancel')}
          </Button>
          <Button variant="primary" onClick={send} disabled={!summary()}>
            {t('logsSend')}
          </Button>
        </>
      }
    >
      <Show when={props.sourceLabel}><strong>{props.sourceLabel}</strong></Show>
      <Show when={summary()} fallback={<p role="alert">{t('logsSendUnavailable')}</p>}>
        {(preview) => (
          <>
            <div class="log-send__server">
              <span class="log-send__legend">{t('logsSendServer')}</span>
              <bdi dir="ltr">{t('prefDemo')}</bdi>
            </div>
            <fieldset class="log-send__scope">
              <legend class="log-send__legend">{t('logsSendScope')}</legend>
              <Radio name={groupName} value="default" checked={!allFiles()} onChange={() => setAllFiles(false)}
                label={t('logsSendDefault')} description={DEFAULT_UPLOAD_KINDS.join(' + ')} />
              <Radio name={groupName} value="all" checked={allFiles()} onChange={() => setAllFiles(true)}
                label={t('logsSendAllFiles')} description={t('logsSendAllFilesDesc')} />
            </fieldset>
            <div class="log-send__brief">
              <strong class="log-send__summary" role="status">
                {t('logsSendSummary', { count: preview().count, files: preview().files })}
              </strong>
              <span class="cw-supporting-text">{t('logsSendPreview')}</span>
              <details class="log-send__files">
                <summary>{t('logsJobFiles')}</summary>
                <ul>
                  <For each={preview().summaries}>
                    {(entry) => <li><bdi>{entry.segment}</bdi><div class="cw-supporting-text">{entry.files.join(' · ')}</div></li>}
                  </For>
                </ul>
              </details>
            </div>
          </>
        )}
      </Show>
    </Dialog>
  );
}
