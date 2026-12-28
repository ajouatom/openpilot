import { createEffect, createSignal, createUniqueId, onCleanup, Show } from 'solid-js';
import { HttpError } from '@carrot/protocol';
import { Button, Dialog, Radio, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingDelay } from '@/shared/ui/loading';
import { downloadLabels } from '../download/labels';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { uploadLabels } from './labels';
import { previewUpload, startUpload, type UploadPlan, type UploadSource } from './session';
import { DriveUpload } from './Drive';
import { SegmentFiles } from './SegmentFiles';
import './upload.css';

export function UploadDialog(props: {
  locale: Locale; selection: UploadSource; label?: string; close: () => void;
  /** The device accepted the job and goes on without this page. */
  accepted: (id: string) => void;
}) {
  const t = () => uploadLabels[props.locale];
  const logs = () => labels[props.locale];
  const files = () => downloadLabels[props.locale];
  const group = createUniqueId();
  const [all, setAll] = createSignal(false);
  const [attempt, retry] = createSignal(0);
  const [plan, setPlan] = createSignal<UploadPlan>();
  const [error, setError] = createSignal<'error' | 'changed' | 'reselect' | 'unknown'>();
  const [sending, setSending] = createSignal(false);
  const [reading, setReading] = createSignal(true);
  /** A plan without files is as unusable as one that could not be read. */
  const problem = () => error() ?? (!reading() && !plan()?.files ? 'empty' : undefined);
  const locked = () => sending() || error() === 'unknown';
  let disposed = false;
  onCleanup(() => { disposed = true; });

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
      const { job_id } = await startUpload(current);
      if (!disposed) props.accepted(job_id);
    } catch (reason) {
      if (disposed) return;
      setPlan(undefined);
      if (reason instanceof HttpError && reason.status === 404) setError('reselect');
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
        <Show when={problem() !== 'unknown' && problem() !== 'reselect'}>
          <Button size="sm" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>
        </Show>
      </>}>
        <div class="log-send__server">
          <span class="log-send__legend">{t().server}</span>
          <bdi dir="ltr">{plan()?.target ?? '—'}</bdi>
        </div>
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
      <DriveUpload locale={props.locale} selection={props.selection} />
    </Dialog>
  );
}
