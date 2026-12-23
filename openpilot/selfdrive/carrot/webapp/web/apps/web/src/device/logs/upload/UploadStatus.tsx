import { createEffect, createSignal, For, onCleanup, Show } from 'solid-js';
import { HttpError, type UploadDetails } from '@carrot/protocol';
import { Button, ProgressBar, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../../notifications/labels';
import { active } from '../../notifications/source';
import { fileSize } from '../file-size';
import { uploadLabels } from './labels';
import { cancelUpload, readUpload, retryUpload } from './session';
import './upload.css';

/** Follow the device job across dialog closes. Only a deliberate action changes the transfer. */
export function UploadStatus(props: { id: string; locale: Locale; canCancel: boolean; canRetry: boolean }) {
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
        if (!disposed) setId(job.job_id);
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
    <div class="log-job" data-upload-id={id()} data-status={details()?.job.status}>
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
        <Show when={!error()}><span role="status"><Spinner size="sm" /> {notices().loading}</span></Show>
      }>
        {data => {
          const job = () => data().job;
          const rate = () => {
            const value = data().bytes_per_second;
            return job().status === 'running' && value != null ? t().rate(fileSize(value, props.locale)) : undefined;
          };
          return <>
            <bdi dir="ltr">{data().target}</bdi>
            <strong role="status">{notices().status[job().status]}</strong>
            <span>{notices().results(job().succeeded, job().failed, job().total)}</span>
            <ProgressBar value={data().bytes} max={data().total_bytes} ariaLabel={t().progress} />
            <div class="log-job__line cw-supporting-text">
              <span>{fileSize(data().bytes, props.locale)} / {fileSize(data().total_bytes, props.locale)}</span>
              <Show when={rate()}>{speed => <bdi dir="ltr">{speed()}</bdi>}</Show>
            </div>
            <Show when={data().completed !== undefined}>
              <p data-completed={String(data().completed)}>{data().completed ? t().complete : t().incomplete}</p>
            </Show>
            <Show when={data().notified !== undefined}>
              <p data-notified={String(data().notified)}>{data().notified ? t().notified : t().notifyFailed}</p>
            </Show>
            <Show when={data().failed.length}>
              <details class="log-job__failed">
                <summary>{t().failed} ({data().failed.length})</summary>
                <ul><For each={data().failed}>{name => <li><bdi>{name}</bdi></li>}</For></ul>
              </details>
            </Show>
            <Show when={active(job())}><p class="cw-supporting-text">{t().background}</p></Show>
            <Show when={props.canCancel && job().cancelable}>
              <Button class="log-job__cancel" disabled={busy() || !!unknown()} onClick={() => void change('cancel')}>
                {t().cancel}
              </Button>
            </Show>
            <Show when={props.canRetry && data().retryable && !active(job())}>
              <Button class="log-job__retry" variant="primary" disabled={busy() || !!unknown()} onClick={() => void change('retry')}>
                {t().retry}
              </Button>
            </Show>
          </>;
        }}
      </Show>
    </div>
  );
}
