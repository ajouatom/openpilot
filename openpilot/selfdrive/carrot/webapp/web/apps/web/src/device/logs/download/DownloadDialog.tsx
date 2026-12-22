import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import type { DashcamDownloadPreview, DashcamFile } from '@carrot/protocol';
import { Button, Checkbox, Dialog, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../labels';
import { downloadLabels } from './labels';
import { defaults, downloadUrl, individual, previewDownload, type DownloadSelection } from './session';
import './download.css';

type Kind = DashcamFile['kind'];

function fileSize(bytes: number, locale: Locale) {
  const units = ['B', 'KiB', 'MiB', 'GiB', 'TiB'];
  let unit = 0;
  while (bytes >= 1024 && unit < units.length - 1) {
    bytes /= 1024;
    unit++;
  }
  return `${bytes.toLocaleString(locale, { maximumFractionDigits: 1 })} ${units[unit]}`;
}

export function DownloadDialog(props: { locale: Locale; selection: DownloadSelection; close: () => void }) {
  const t = () => downloadLabels[props.locale];
  const logs = () => labels[props.locale];
  const [attempt, retry] = createSignal(0);
  const [preview, setPreview] = createSignal<DashcamDownloadPreview>();
  const [failed, setFailed] = createSignal(false);
  const [kinds, setKinds] = createSignal(defaults);

  createEffect(() => ({ selection: props.selection, attempt: attempt() }), ({ selection }) => {
    const request = new AbortController();
    const { signal } = request;
    setFailed(false);
    setPreview(undefined);
    void previewDownload(selection, signal).then(data => {
      if (!signal.aborted) setPreview(data);
    }).catch(() => {
      if (!signal.aborted) setFailed(true);
    });
    return () => request.abort();
  });

  function toggle(kind: Kind, checked: boolean) {
    setKinds(previous => defaults.filter(key => key === kind ? checked : previous.includes(key)));
  }

  const option = (kind: Kind) => preview()?.options.find(item => item.kind === kind);
  const missing = createMemo(() => defaults.filter(kind => option(kind)?.missing.length));
  const plan = createMemo(() => {
    const selected = preview()?.options.filter(item => kinds().includes(item.kind)) ?? [];
    const files = selected.reduce((sum, item) => sum + item.files, 0);
    const bytes = selected.reduce((sum, item) => sum + item.bytes, 0);
    return { files, bytes };
  });
  const summary = () => {
    if (!kinds().length) return t().choose;
    const { files, bytes } = plan();
    if (!files) return t().none;
    return [logs().segments(props.selection.count), t().files(files), fileSize(bytes, props.locale), files > 1 && 'TAR']
      .filter(Boolean).join(' · ');
  };

  return (
    <Dialog open class="log-download" title={t().title} closeLabel={logs().close} onClose={props.close}
      footer={<>
        <Button onClick={props.close}>{t().cancel}</Button>
        <Show when={plan().files ? preview() : undefined} fallback={<Button variant="primary" disabled>{t().save}</Button>}>
          {data => <a class="cw-btn cw-btn--primary" download="" href={downloadUrl(props.selection, data().stamp, kinds())}>
            {t().save}
          </a>}
        </Show>
      </>}>
      <Show when={preview()} fallback={
        <div class="device-logs__status">
          <Show when={failed()} fallback={<span role="status"><Spinner /> {logs().loading}</span>}>
            <span role="alert">{t().error}</span>
            <Button size="sm" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>
          </Show>
        </div>
      }>
        {data => <>
          <fieldset class="log-download__scope">
            <legend>{t().types}</legend>
            <For each={defaults}>{kind => {
              const count = () => option(kind)?.missing.length ?? 0;
              return <Checkbox label={t()[kind]} checked={kinds().includes(kind)}
                onChange={checked => toggle(kind, checked)} description={count() ? t().missing(count()) : undefined} />;
            }}</For>
          </fieldset>
          <p class="log-download__summary cw-supporting-text" role="status">{summary()}</p>
          <Show when={missing().length}>
            <details class="log-download__missing">
              <summary>{t().missingList}</summary>
              <For each={missing()}>{kind => (
                <p class="cw-supporting-text">{t()[kind]} · {option(kind)?.missing.map(index => index + 1).join(', ')}</p>
              )}</For>
            </details>
          </Show>
          <Show when={props.selection.count === 1}>
            <details class="log-download__single">
              <summary>{t().single}</summary>
              <For each={individual}>{kind => (
                <Show when={option(kind)?.files} fallback={<Button size="sm" disabled>{t()[kind]}</Button>}>
                  <a class="cw-btn cw-btn--sm" data-download-kind={kind} download=""
                    href={downloadUrl(props.selection, data().stamp, [kind])}>{t()[kind]}</a>
                </Show>
              )}</For>
            </details>
          </Show>
        </>}
      </Show>
    </Dialog>
  );
}
