import { For, Show, createMemo, createSignal, onCleanup } from 'solid-js';
import { Button, Checkbox, Dialog } from '@carrot/ui';
import {
  DOWNLOAD_KINDS, FILE_KINDS, downloadFiles, planDownload, sampleName, type ArtifactKind, type LogSegment,
} from '@/entities/logs';
import { recordedSegment, replayGateway } from '@/entities/drive-replay';
import { t } from '@/shared/i18n';

const labels = {
  road: 'logsDownloadRoad', wide: 'logsDownloadWide', rlog: 'logsDownloadFull',
  driver: 'logsDownloadDriver', qcamera: 'logsDownloadCamera', qlog: 'logsDownloadQuick',
} as const;

interface DownloadSelection {
  segments: readonly LogSegment[];
  single: boolean;
}

async function loadLog(id: string, kind: ArtifactKind) {
  const trace = recordedSegment(await replayGateway.loadSegment(id));
  const data = kind === 'qlog' ? { events: trace.events, analysis: trace.analysis } : trace;
  return new Blob([JSON.stringify({ sample: true, kind, data })], { type: 'application/json' });
}

function createSession({ segments, single }: DownloadSelection, onSaved: () => void) {
  const controller = new AbortController();
  const { signal } = controller;
  onCleanup(() => controller.abort());
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal(false);
  const [kinds, setKinds] = createSignal<readonly ArtifactKind[]>(DOWNLOAD_KINDS);
  const plan = createMemo(() => planDownload(segments, kinds()));
  const options = DOWNLOAD_KINDS.map(kind => ({
    kind, missing: segments.filter(segment => !sampleName(segment, kind)).length,
  }));

  function toggle(kind: ArtifactKind, checked: boolean) {
    setError(false);
    setKinds(previous => DOWNLOAD_KINDS.filter(key => key === kind ? checked : previous.includes(key)));
  }

  async function save(kind?: ArtifactKind) {
    if (busy() || signal.aborted) return;
    const files = kind ? planDownload(segments, [kind]) : plan();
    if (!files.length) return;
    setBusy(true);
    setError(false);
    try {
      const { file, name } = await downloadFiles(files, signal, loadLog);
      if (signal.aborted) return;
      const link = document.createElement('a');
      link.href = URL.createObjectURL(file);
      link.download = name;
      link.click();
      window.setTimeout(() => URL.revokeObjectURL(link.href), 30000);
      onSaved();
    } catch {
      if (!signal.aborted) setError(true);
    } finally {
      if (!signal.aborted) setBusy(false);
    }
  }

  const summary = () => {
    if (!kinds().length) return t('logsDownloadChoose');
    if (!plan().length) return t('logsDownloadNone');
    return t('logsSendSummary', { count: segments.length, files: plan().length });
  };
  return { busy, error, kinds, plan, options, toggle, save, summary, individual: single && segments[0] };
}

export function LogDownloadDialog(props: {
  selection: DownloadSelection | null;
  onClose: () => void;
  onSaved: () => void;
}) {
  const session = createMemo(() => props.selection && createSession(props.selection, props.onSaved));
  return (
    <Dialog open={props.selection !== null} title={t('logsDownloadSelected')} closeLabel={t('close')}
      onClose={props.onClose} class="log-download"
      footer={
        <>
          <Button variant="secondary" onClick={props.onClose}>{t('cancel')}</Button>
          <Button variant="primary" disabled={!session()?.plan().length || session()?.busy()}
            onClick={() => void session()?.save()}>
            {t(session()?.busy() ? 'logsDownloadBusy' : 'logsDownload')}
          </Button>
        </>
      }>
      <Show when={session()}>
        {(current) => <>
          <fieldset class="log-send__scope">
            <legend class="log-send__legend">{t('logsDownloadKinds')}</legend>
            <For each={current().options}>{({ kind, missing }) => (
              <Checkbox label={t(labels[kind])} checked={current().kinds().includes(kind)}
                disabled={current().busy()} onChange={(checked) => current().toggle(kind, checked)}
                description={missing ? t('logsDownloadMissing', { count: missing }) : undefined} />
            )}</For>
          </fieldset>
          <p class="log-download__summary cw-supporting-text" role="status">{current().summary()}</p>
          <Show when={current().individual}>
            {(segment) => (
              <details class="log-download__single">
                <summary>{t('logsDownloadSingle')} · {segment().folder}</summary>
                <For each={FILE_KINDS}>{(kind) => (
                  <Button size="sm" disabled={current().busy() || !sampleName(segment(), kind)}
                    onClick={() => void current().save(kind)}>{t(labels[kind])}</Button>
                )}</For>
              </details>
            )}
          </Show>
          <Show when={current().error()}>
            <p class="log-download__error" role="alert">{t('logsDownloadFailed')}</p>
          </Show>
        </>}
      </Show>
    </Dialog>
  );
}
