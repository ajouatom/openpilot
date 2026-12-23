import { createEffect, createSignal, createUniqueId, For, onCleanup, Show } from 'solid-js';
import { HttpError } from '@carrot/protocol';
import { Button, Dialog, Radio, SegmentedControl, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { downloadLabels } from '../download/labels';
import { fileSize } from '../file-size';
import { labels } from '../labels';
import { uploadLabels } from './labels';
import { previewUpload, startUpload, type UploadPlan, type UploadSource } from './session';
import { UploadStatus } from './UploadStatus';
import './upload.css';

const choices = [2, 5, 10].map(n => ({ value: String(n), label: String(n) }));

export function UploadDialog(props: { locale: Locale; selection: UploadSource; close: () => void }) {
  const t = () => uploadLabels[props.locale];
  const logs = () => labels[props.locale];
  const files = () => downloadLabels[props.locale];
  const group = createUniqueId();
  const [recent, setRecent] = createSignal('recent' in props.selection ? props.selection.recent : 2);
  const [all, setAll] = createSignal(false);
  const [attempt, retry] = createSignal(0);
  const [plan, setPlan] = createSignal<UploadPlan>();
  const [error, setError] = createSignal<'error' | 'changed' | 'unknown'>();
  const [sending, setSending] = createSignal(false);
  const [id, setId] = createSignal<string>();
  const locked = () => sending() || error() === 'unknown';
  const total = (count: number, bytes: number) => files().files(count) + ' · ' + fileSize(bytes, props.locale);
  let disposed = false;
  onCleanup(() => { disposed = true; });

  createEffect(() => ({
    source: 'recent' in props.selection ? { recent: recent() } : props.selection,
    all: all(), attempt: attempt(),
  }), ({ source, all }) => {
    const request = new AbortController();
    setPlan(undefined);
    setError(undefined);
    void previewUpload(source, all, request.signal).then(data => {
      if (!request.signal.aborted) setPlan(data);
    }).catch(() => {
      if (!request.signal.aborted) setError('error');
    });
    return () => request.abort();
  });

  async function send() {
    const current = plan();
    if (!current?.files || locked() || id()) return;
    setSending(true);
    try {
      const job = await startUpload(current);
      if (!disposed) setId(job.job_id);
    } catch (reason) {
      if (disposed) return;
      setPlan(undefined);
      setError(reason instanceof HttpError && reason.status === 409 ? 'changed' : 'unknown');
    } finally {
      if (!disposed) setSending(false);
    }
  }

  return (
    <Dialog open class="log-send" title={id() ? t().details : 'recent' in props.selection ? t().recent : t().title}
      closeLabel={logs().close} onClose={props.close}
      footer={<>
        <Button onClick={props.close}>{id() || locked() ? logs().close : files().cancel}</Button>
        <Show when={!id()}>
          <Button variant="primary" disabled={!plan()?.files || locked()} onClick={() => void send()}>
            {sending() ? t().sending : t().send}
          </Button>
        </Show>
      </>}>
      <Show when={id()} fallback={<>
        <Show when={'recent' in props.selection}>
          <div class="log-send__recent">
            <span class="log-send__legend">{t().count}</span>
            <SegmentedControl size="sm" ariaLabel={t().count} options={choices} value={String(recent())}
              disabled={locked()} onChange={n => setRecent(Number(n))} />
          </div>
        </Show>
        <fieldset class="log-send__scope">
          <legend class="log-send__legend">{t().scope}</legend>
          <Radio name={group} value="default" label={t().standard} description={t().standardHint}
            checked={!all()} disabled={locked()} onChange={() => setAll(false)} />
          <Radio name={group} value="all" label={t().all} description={t().allHint}
            checked={all()} disabled={locked()} onChange={() => setAll(true)} />
        </fieldset>
        <Show when={plan()} fallback={
          <Show when={error()} fallback={<span role="status"><Spinner size="sm" /> {logs().loading}</span>}>
            {reason => <>
              <p role="alert">{t()[reason()]}</p>
              <Show when={reason() !== 'unknown'}>
                <Button size="sm" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>
              </Show>
            </>}
          </Show>
        }>
          {data => <>
            <Show when={data().files} fallback={<p role="status">{t().empty}</p>}>
              <div class="log-send__brief" role="status">
                <strong class="log-send__summary">{logs().segments(data().segments.length)} · {total(data().files, data().bytes)}</strong>
                <Show when={data().counts}>{counts =>
                  <div class="log-send__counts cw-supporting-text">
                    <For each={t().breakdown(counts())}>{item => <span>{item}</span>}</For>
                  </div>
                }</Show>
              </div>
            </Show>
            <div class="log-send__server">
              <span class="log-send__legend">{t().server}</span>
              <bdi dir="ltr">{data().target}</bdi>
            </div>
            <Show when={data().files}>
              <Show when={data().segments.length < data().requested}>
                <p class="cw-supporting-text">{t().available(data().segments.length, data().requested)}</p>
              </Show>
              <details class="log-send__files">
                <summary>{t().list}</summary>
                <ul>
                  <For each={data().segments}>{item => (
                    <li><bdi>{item.segment}</bdi><div class="cw-supporting-text">{total(item.files, item.bytes)}</div></li>
                  )}</For>
                </ul>
              </details>
            </Show>
          </>}
        </Show>
      </>}>
        {job => <UploadStatus id={job()} locale={props.locale} canCancel canRetry />}
      </Show>
    </Dialog>
  );
}
