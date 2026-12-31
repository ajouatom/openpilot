import { createEffect, createSignal, For, onCleanup, Show } from 'solid-js';
import { HttpError, type UploadDetails } from '@carrot/protocol';
import { Button, ProgressBar, Spinner } from '@carrot/ui';
import { formatLocalDateTime } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../../notifications/labels';
import { active } from '../../notifications/source';
import { fileSize } from '../file-size';
import { downloadLabels } from '../download/labels';
import { labels as logLabels } from '../labels';
import { uploadLabels } from './labels';
import { SegmentFiles } from './SegmentFiles';
import { ShareReport } from './ShareReport';
import { cancelUpload, host, readUpload, retryUpload } from './session';
import './upload.css';

/** Follow the device job across dialog closes. Only a deliberate action changes the transfer. */
export function UploadStatus(props: {
  id: string; locale: Locale; canCancel: boolean; canRetry: boolean;
  /** A list shows the new transfer as its own entry. A single view follows it instead. */
  onRetried?: () => void;
}) {
  const t = () => uploadLabels[props.locale];
  const notices = () => labels[props.locale];
  const [id, setId] = createSignal(props.id);
  const [attempt, refresh] = createSignal(0);
  const [details, setDetails] = createSignal<UploadDetails>();
  const [error, setError] = createSignal<'readError' | 'missing'>();
  const [busy, setBusy] = createSignal(false);
  const [unknown, setUnknown] = createSignal<'cancel' | 'retry'>();
  let disposed = false;
  onCleanup(() => { disposed = true; });

  createEffect(() => ({ id: id(), attempt: attempt() }), ({ id }) => {
    const request = new AbortController();
    const { signal } = request;
    let timer: number | undefined;
    let reading = false;
    setDetails(undefined);
    setError(undefined);
    async function read() {
      window.clearTimeout(timer);
      if (reading || document.hidden || signal.aborted) return;
      reading = true;
      try {
        const next = await readUpload(id, signal);
        if (signal.aborted) return;
        setDetails(next);
        setError(undefined);
        if (active(next.job)) timer = window.setTimeout(read, 1500);
      } catch (reason) {
        if (!signal.aborted) setError(reason instanceof HttpError && reason.status === 404 ? 'missing' : 'readError');
      } finally {
        reading = false;
      }
    }
    void read();
    document.addEventListener('visibilitychange', read);
    return () => {
      request.abort();
      window.clearTimeout(timer);
      document.removeEventListener('visibilitychange', read);
    };
  });

  async function change(action: 'cancel' | 'retry') {
    const data = details();
    if (!data || busy() || error() || unknown()) return;
    if (action === 'cancel' ? !props.canCancel || !data.job.cancelable
      : !props.canRetry || !data.retryable || active(data.job)) return;
    setBusy(true);
    try {
      if (action === 'cancel') await cancelUpload(id());
      else {
        const job = await retryUpload(id());
        if (disposed) return;
        if (props.onRetried) props.onRetried();
        else setId(job.job_id);
      }
    } catch {
      if (!disposed) setUnknown(action);
    } finally {
      if (!disposed) {
        setBusy(false);
        refresh(n => n + 1);
      }
    }
  }

  return (
    <section class="log-job" data-upload-id={id()} data-status={details()?.job.status}>
      <Show when={unknown()}>
        <p role="alert">{unknown() === 'cancel' ? notices().cancelError : t().unknown}</p>
      </Show>
      <Show when={error()}>{reason => <>
        <p role="alert">{t()[reason()]}</p>
        <Show when={reason() === 'readError'}>
          <Button size="sm" onClick={() => refresh(n => n + 1)}>{notices().retry}</Button>
        </Show>
      </>}</Show>
      <Show when={error() ? undefined : details()} fallback={
        <Show when={!error()}><span role="status"><Spinner size="sm" /> {t().phase.checking}</span></Show>
      }>
        {data => {
          const job = () => data().job;
          const segments = () => data().segments ?? [];
          const rate = () => {
            const value = data().bytes_per_second;
            return job().status === 'running' && value != null ? t().rate(fileSize(value, props.locale)) : undefined;
          };
          const phase = () => {
            const { status } = job();
            const names = t().phase;
            if (status === 'running')
              return !data().bytes ? names.preparing : data().bytes < data().total_bytes ? names.uploading : names.checking;
            return status === 'succeeded' || status === 'failed' || status === 'canceled' ? names[status] : notices().status[status];
          };
          const percent = () => {
            if (job().status === 'succeeded') return 100;
            return data().total_bytes ? Math.min(99, Math.floor(data().bytes / data().total_bytes * 100)) : 0;
          };
          const failed = () => !active(job()) && job().status !== 'canceled' && job().failed > 0;
          return <>
            <div class="log-job__line">
              <h3 class="cw-section-label" aria-live="polite">{phase()}</h3>
              <time class="cw-supporting-text" datetime={new Date(job().created_at_ms).toISOString()}>
                {formatLocalDateTime(job().created_at_ms / 1000)}
              </time>
            </div>
            <bdi dir="ltr">{host(data().target)}</bdi>
            <span>{[
              logLabels[props.locale].segments(job().total),
              segments().length && downloadLabels[props.locale].files(segments().reduce((sum, item) => sum + item.files, 0)),
              data().include_all ? t().all : t().standard,
            ].filter(Boolean).join(' · ')}</span>
            <ProgressBar value={percent()} ariaLabel={t().progress} />
            <div class="log-job__line cw-supporting-text">
              <span>{t().result(job().succeeded, job().total)}</span>
              <span><Show when={rate()}>{speed => <><bdi dir="ltr">{speed()}</bdi> · </>}</Show>{percent()}%</span>
            </div>
            <Show when={active(job()) && !props.onRetried}><p class="cw-supporting-text">{t().keeps}</p></Show>
            <Show when={segments().length}><SegmentFiles label={t().list} items={segments()} /></Show>
            <Show when={failed()}><span role="alert">{t().failedHint}</span></Show>
            <Show when={data().completed === false}><p data-completed="false">{t().incomplete}</p></Show>
            <Show when={data().notified !== undefined}>
              <p data-notified={String(data().notified)}>{data().notified ? t().notified : t().notifyFailed}</p>
            </Show>
            <Show when={data().failed.length && data().failed.length < job().total}>
              <details class="log-job__failed">
                <summary>{t().failed} ({data().failed.length})</summary>
                <ul><For each={data().failed}>{name => <li><bdi>{name}</bdi></li>}</For></ul>
              </details>
            </Show>
            <Show when={!active(job()) && data().share_text}>{text =>
              <ShareReport text={text()} locale={props.locale} open={!props.onRetried} />
            }</Show>
            <Show when={props.canCancel && job().cancelable}>
              <Button size="sm" class="log-job__cancel" disabled={busy() || !!unknown()} onClick={() => void change('cancel')}>
                {t().cancel}
              </Button>
            </Show>
            <Show when={props.canRetry && data().retryable && !active(job())}>
              <Button size="sm" class="log-job__retry" disabled={busy() || !!unknown()} onClick={() => void change('retry')}>
                {notices().retry}
              </Button>
            </Show>
          </>;
        }}
      </Show>
    </section>
  );
}
