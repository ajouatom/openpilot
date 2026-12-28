import { createEffect, createSignal, createUniqueId, onCleanup, onSettled, Show } from 'solid-js';
import { HttpError } from '@carrot/protocol';
import { Button, Dialog, Radio, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import { LegacyError } from '../../legacy';
import { downloadLabels } from '../download/labels';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { driveConfigured, startDrive } from './drive-job';
import { uploadLabels } from './labels';
import { previewUpload, startUpload, type UploadPlan, type UploadSource } from './session';
import { SegmentFiles } from './SegmentFiles';
import './upload.css';

export function UploadDialog(props: {
  locale: Locale; selection: UploadSource; label?: string; close: () => void;
  /** The device accepted the job and goes on without this page. */
  accepted: (id: string, drive?: boolean) => void;
}) {
  const t = () => uploadLabels[props.locale];
  const logs = () => labels[props.locale];
  const files = () => downloadLabels[props.locale];
  const group = createUniqueId();
  const place = createUniqueId();
  const [configured, setConfigured] = createSignal(false);
  const [drive, setDrive] = createSignal(false);
  /** What the device said when it did not start the transfer to Google Drive. */
  const [refusal, setRefusal] = createSignal('');
  const [all, setAll] = createSignal(false);
  const [attempt, retry] = createSignal(0);
  const [plan, setPlan] = createSignal<UploadPlan>();
  const [error, setError] = createSignal<'error' | 'changed' | 'reselect' | 'unknown' | 'driveError'>();
  const [sending, setSending] = createSignal(false);
  const [reading, setReading] = createSignal(true);
  /** A plan without files is as unusable as one that could not be read. */
  const problem = () => error() ?? (!reading() && !plan()?.files ? 'empty' : undefined);
  const locked = () => sending() || error() === 'unknown';
  let disposed = false;
  const opened = new AbortController();
  onCleanup(() => {
    disposed = true;
    opened.abort();
  });
  // Without an answer only the upload server is offered.
  onSettled(() => { void driveConfigured(opened.signal).then(yes => { if (!disposed) setConfigured(yes); }, () => {}); });

  createEffect(() => ({
    source: props.selection, all: all(), attempt: attempt(),
  }), ({ source, all }) => {
    const request = new AbortController();
    setReading(true);
    setError(undefined);
    void previewUpload(source, all, request.signal).then(data => {
      if (request.signal.aborted) return;
      setPlan(data);
      setReading(false);
    }).catch(reason => {
      if (request.signal.aborted) return;
      setPlan(undefined);
      setReading(false);
      setError(reason instanceof HttpError && reason.status === 404 ? 'reselect' : 'error');
    });
    return () => request.abort();
  });

  async function send() {
    const current = plan();
    if (!current?.files || reading() || locked()) return;
    setSending(true);
    try {
      if (drive()) {
        const id = await startDrive(current.segments.map(item => item.segment), all());
        if (!disposed) props.accepted(id, true);
        return;
      }
      const { job_id } = await startUpload(current);
      if (!disposed) props.accepted(job_id);
    } catch (reason) {
      if (disposed) return;
      setPlan(undefined);
      if (reason instanceof LegacyError && reason.kind !== 'off') {
        setRefusal(reason.message);
        setError('driveError');
      } else if (reason instanceof HttpError && reason.status === 404) setError('reselect');
      else setError(reason instanceof HttpError && reason.status === 409 ? 'changed' : 'unknown');
    } finally {
      if (!disposed) setSending(false);
    }
  }

  return (
    <Dialog open class="log-send" title={t().heading} closeLabel={logs().close} onClose={props.close}
      footer={<>
        <Button onClick={props.close}>{locked() ? logs().close : files().cancel}</Button>
        <Button variant="primary" disabled={!plan()?.files || reading() || locked()} onClick={() => void send()}>
          {t().send}
        </Button>
      </>}>
      <Show when={props.label}><strong>{props.label}</strong></Show>
      <Show when={!problem()} fallback={<>
        <p role="alert">{t()[problem() || 'error']}</p>
        <Show when={problem() === 'driveError'}><p class="cw-supporting-text">{refusal()}</p></Show>
        <Show when={problem() !== 'unknown' && problem() !== 'reselect'}>
          <Button size="sm" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>
        </Show>
      </>}>
        <Show when={configured()} fallback={
          <div class="log-send__server">
            <span class="log-send__legend">{t().server}</span>
            <bdi dir="ltr">{plan()?.target ?? '—'}</bdi>
          </div>
        }>
          <fieldset class="log-send__scope">
            <legend class="log-send__legend">{t().where}</legend>
            <Radio name={place} value="web" label={t().server} description={plan()?.target}
              checked={!drive()} disabled={locked()} onChange={() => setDrive(false)} />
            <Radio name={place} value="drive" label={t().drive}
              checked={drive()} disabled={locked()} onChange={() => setDrive(true)} />
          </fieldset>
        </Show>
        <fieldset class="log-send__scope">
          <legend class="log-send__legend">{t().scope}</legend>
          <Radio name={group} value="default" label={t().standard} description={t().standardHint}
            checked={!all()} disabled={locked()} onChange={() => setAll(false)} />
          <Radio name={group} value="all" label={t().all} description={t().allHint}
            checked={all()} disabled={locked()} onChange={() => setAll(true)} />
        </fieldset>
        <div class="log-send__brief" aria-busy={reading() ? 'true' : undefined}>
          <Show when={plan()} fallback={
            <LoadingDelay><span role="status"><Spinner size="sm" /> {logs().loading}</span></LoadingDelay>
          }>{data => <>
            <strong class="log-send__summary" role="status">
              {[logs().segments(data().segments.length), files().files(data().files), fileSize(data().bytes, props.locale)].join(' · ')}
            </strong>
            <Show when={data().segments.length < data().requested}>
              <span class="cw-supporting-text">{t().available(data().segments.length, data().requested)}</span>
            </Show>
            <SegmentFiles label={t().list} items={data().segments} class="log-send__files" />
          </>}</Show>
        </div>
      </Show>
    </Dialog>
  );
}
