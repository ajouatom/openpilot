import { createEffect, createSignal, For, onCleanup, Show } from 'solid-js';
import { Button, ProgressBar, Spinner } from '@carrot/ui';
import { formatLocalDateTime } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { LegacyError } from '../../legacy';
import { labels as notices } from '../../notifications/labels';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { cancelDriveJob, drivePercent, forgetDriveJob, readDriveJob, type DriveJob } from './drive-job';
import { uploadLabels } from './labels';
import './upload.css';

const phases = {
  queued: 'preparing', preparing: 'preparing', uploading: 'uploading', notifying: 'checking',
  complete: 'succeeded', failed: 'failed', canceled: 'canceled',
} as const;

/** One transfer to the owner's Google Drive. The job list of this web does not know it. */
export function DriveStatus(props: { id: string; locale: Locale; keeps?: boolean }) {
  const t = () => uploadLabels[props.locale];
  const [attempt, refresh] = createSignal(0);
  const [job, setJob] = createSignal<DriveJob>();
  const [error, setError] = createSignal<'readError' | 'missing'>();
  const [canceling, setCanceling] = createSignal(false);
  const [cancelError, setCancelError] = createSignal(false);
  let disposed = false;
  onCleanup(() => { disposed = true; });

  createEffect(() => ({ id: props.id, attempt: attempt() }), ({ id }) => {
    const request = new AbortController();
    const { signal } = request;
    let timer: number | undefined;
    let reading = false;
    setError(undefined);
    async function read() {
      window.clearTimeout(timer);
      if (reading || document.hidden || signal.aborted) return;
      reading = true;
      try {
        const next = await readDriveJob(id, signal);
        if (signal.aborted) return;
        setJob(next);
        setError(undefined);
        if (!next.done) timer = window.setTimeout(read, 1000);
      } catch (reason) {
        if (signal.aborted) return;
        const gone = reason instanceof LegacyError && reason.kind === 'failed';
        if (gone) forgetDriveJob(id);
        setError(gone ? 'missing' : 'readError');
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

  async function cancel() {
    if (canceling()) return;
    setCanceling(true);
    setCancelError(false);
    try {
      await cancelDriveJob(props.id);
    } catch {
      if (!disposed) setCancelError(true);
    } finally {
      if (!disposed) {
        setCanceling(false);
        refresh(n => n + 1);
      }
    }
  }

  return (
    <section class="log-job" data-drive-id={props.id} data-status={job()?.status}>
      <Show when={cancelError()}><p role="alert">{notices[props.locale].cancelError}</p></Show>
      <Show when={error()}>{reason => <>
        <p role="alert">{t()[reason()]}</p>
        <Show when={reason() === 'readError'}>
          <Button size="sm" onClick={() => refresh(n => n + 1)}>{labels[props.locale].retry}</Button>
        </Show>
      </>}</Show>
      <Show when={error() ? undefined : job()} fallback={
        <Show when={!error()}><span role="status"><Spinner size="sm" /> {labels[props.locale].loading}</span></Show>
      }>{data => {
        const phase = () => {
          const { phase } = data();
          return phase === 'canceling' ? t().canceling : t().phase[phases[phase]];
        };
        const failed = () => data().result?.results?.filter(item => !item.ok) ?? [];
        const rate = () => data().phase === 'uploading' && data().bytes_per_second > 0
          ? t().rate(fileSize(data().bytes_per_second, props.locale)) : undefined;
        return <>
          <div class="log-job__line">
            <h3 class="cw-section-label" aria-live="polite">{phase()}</h3>
            <time class="cw-supporting-text" datetime={new Date(data().created_at * 1000).toISOString()}>
              {formatLocalDateTime(data().created_at)}
            </time>
          </div>
          <span>{t().drive}</span>
          <span>{[
            labels[props.locale].segments(data().step_total),
            data().bytes_total && fileSize(data().bytes_current, props.locale) + ' / ' + fileSize(data().bytes_total, props.locale),
            data().includeAllFiles ? t().all : t().standard,
          ].filter(Boolean).join(' · ')}</span>
          <ProgressBar value={drivePercent(data())} ariaLabel={t().progress} />
          <div class="log-job__line cw-supporting-text">
            <span>{t().result(data().result?.uploaded ?? data().step_current, data().step_total)}</span>
            <span><Show when={rate()}>{speed => <><bdi dir="ltr">{speed()}</bdi> · </>}</Show>{drivePercent(data())}%</span>
          </div>
          <Show when={!data().done && props.keeps}><p class="cw-supporting-text">{t().keeps}</p></Show>
          <Show when={data().status === 'done' && data().result?.shareText}>{text => <bdi>{text()}</bdi>}</Show>
          <Show when={data().status === 'failed' && !failed().length && data().error}>{text => <p role="alert">{text()}</p>}</Show>
          <Show when={data().status !== 'canceled' && failed().length}>
            <details class="log-job__failed" open>
              <summary>{t().failed} ({failed().length})</summary>
              <ul><For each={failed()}>{item =>
                <li><bdi>{item.segment}</bdi><div class="cw-supporting-text">{item.error}</div></li>
              }</For></ul>
            </details>
          </Show>
          <Show when={!data().done}>
            <Button size="sm" class="log-job__cancel" disabled={canceling() || data().cancel_requested} onClick={() => void cancel()}>
              {t().cancel}
            </Button>
          </Show>
        </>;
      }}</Show>
    </section>
  );
}
