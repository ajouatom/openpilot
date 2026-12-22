import { createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import { supportsFeature, type BackupPreview, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, IconDownload, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { itemTitle } from '../settings/queries';
import { labels, type Labels } from './labels';
import { compare, downloadPath, generateQr, previewFailure } from './source';
import './backup.css';

function QrDialog(props: { t: Labels; close: () => void }) {
  const [result, setResult] = createSignal<{ url: string; download: string; count: number; payload: string }>();
  const [error, setError] = createSignal(false);
  const controller = new AbortController();
  onSettled(() => {
    const { signal } = controller;
    void generateQr(signal).then(({ blob, ...data }) => {
      if (!signal.aborted) setResult({ url: URL.createObjectURL(blob), ...data });
    }).catch(() => {
      if (!signal.aborted) setError(true);
    });
  });
  onCleanup(() => {
    controller.abort();
    const qr = result();
    if (qr) URL.revokeObjectURL(qr.url);
  });
  return (
    <Dialog open title={props.t.qrTitle} closeLabel={props.t.close} onClose={props.close}
      footer={<Show when={result()}>{qr =>
        <a class="cw-btn cw-btn--primary" data-backup="png" href={qr().download} download="params_backup.png">
          <IconDownload />{props.t.png}
        </a>
      }</Show>}>
      <div class="app-prefs-group device-backup__qr">
        <Show when={error()}><p role="alert" data-backup="qr-error">{props.t.qrError}</p></Show>
        <Show when={!error() && !result()}>
          <p role="status" class="app-prefs-group__actions"><Spinner size="sm" />{props.t.generating}</p>
        </Show>
        <Show when={result()}>{qr => <>
          <p role="status">{props.t.count.replace('{n}', String(qr().count))}</p>
          <img data-backup="image" src={qr().url} alt={props.t.qrTitle} />
          <label class="cw-manual-field">
            {props.t.payload}
            <textarea data-backup="payload" readonly rows={3} value={qr().payload} onFocus={e => e.currentTarget.select()} />
          </label>
        </>}</Show>
      </div>
    </Dialog>
  );
}

function ExportSettings(props: { t: Labels; file: boolean; qr: boolean }) {
  const [open, setOpen] = createSignal(false);
  return (
    <section class="app-prefs-group" aria-label={props.t.save}>
      <h2 class="cw-section-title">{props.t.save}</h2>
      <div class="app-prefs-group__actions">
        <Show when={props.file}>
          <a data-backup="file" class="cw-btn cw-btn--primary cw-btn--sm" href={downloadPath} download="params_backup.json">
            <IconDownload />{props.t.file}
          </a>
        </Show>
        <Show when={props.qr}>
          <span data-backup="qr">
            <Button size="sm" aria-haspopup="dialog" onClick={() => setOpen(true)}>{props.t.qr}</Button>
          </span>
          <Show when={open()}><QrDialog t={props.t} close={() => setOpen(false)} /></Show>
        </Show>
      </div>
    </section>
  );
}

function Comparison(props: { t: Labels; data: BackupPreview; locale: Locale }) {
  let heading: HTMLElement | undefined;
  onSettled(() => heading?.scrollIntoView({ block: 'nearest' }));
  const summary = () => props.t.summary.replace('{changed}', String(props.data.changes.length))
    .replace('{same}', String(props.data.same)).replace('{skipped}', String(props.data.skipped.length));
  return (
    <div class="app-prefs-group">
      <div ref={(el: HTMLDivElement) => { heading = el; }} role="status" data-backup="summary">
        <strong>{summary()}</strong>
      </div>
      <Show when={props.data.skipped.length}>
        <details data-backup="skipped">
          <DisclosureRow label={props.t.skipped} count={String(props.data.skipped.length)} />
          <p class="cw-supporting-text">{props.data.skipped.join(', ')}</p>
        </details>
      </Show>
      <Show when={props.data.changes.length}>
        <table aria-label={props.t.compare}>
          <thead><tr>
            <th scope="col">{props.t.key}</th>
            <th scope="col">{props.t.current}</th>
            <th scope="col">{props.t.backup}</th>
          </tr></thead>
          <tbody>
            <For each={props.data.changes}>{row =>
              <tr data-backup="change">
                <th scope="row" title={row.key}><bdi>{row.label ? itemTitle(row.label, row.key, props.locale) : row.key}</bdi></th>
                <td><bdi>{row.current || props.t.empty}</bdi></td>
                <td><bdi>{row.value || props.t.empty}</bdi></td>
              </tr>
            }</For>
          </tbody>
        </table>
      </Show>
    </div>
  );
}

// The Android picker switches to image/* when any accepted MIME is an image.
function BackupPicker(props: { label: string; image?: boolean; inspect: (file: File) => void }) {
  let input: HTMLInputElement | undefined;
  return (
    <span>
      <input hidden type="file" data-backup={props.image ? 'scan' : 'upload'} aria-label={props.label}
        accept={props.image ? 'image/png,image/jpeg,image/webp' : '.json,application/json'}
        ref={(el: HTMLInputElement) => { input = el; }}
        onChange={e => {
          const file = e.currentTarget.files?.[0];
          e.currentTarget.value = '';
          if (file) props.inspect(file);
        }} />
      <Button size="sm" onClick={() => input?.click()}>{props.label}</Button>
    </span>
  );
}

function PreviewSettings(props: { t: Labels; locale: Locale }) {
  const [text, setText] = createSignal('');
  const [filename, setFilename] = createSignal('');
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal<ReturnType<typeof previewFailure>>();
  const [preview, setPreview] = createSignal<BackupPreview>();
  let request: AbortController | undefined;
  onCleanup(() => request?.abort());

  function clear() {
    request?.abort();
    setBusy(false);
    setFilename('');
    setError(undefined);
    setPreview(undefined);
  }

  async function inspect(file?: File) {
    clear();
    if (file) {
      setFilename(file.name);
      setText('');
    }
    request = new AbortController();
    const { signal } = request;
    setBusy(true);
    try {
      const data = await compare(file ?? text(), signal);
      if (!signal.aborted) setPreview(data);
    } catch (reason) {
      if (!signal.aborted) setError(previewFailure(reason));
    } finally {
      if (!signal.aborted) setBusy(false);
    }
  }

  return (
    <section class="app-prefs-group" aria-label={props.t.compare}>
      <h2 class="cw-section-title">{props.t.compare}</h2>
      <p class="cw-supporting-text">{props.t.hint}</p>
      <div class="app-prefs-group__actions">
        <BackupPicker label={props.t.upload} inspect={inspect} />
        <BackupPicker label={props.t.scan} image inspect={inspect} />
        <Show when={filename()}><bdi class="cw-supporting-text">{filename()}</bdi></Show>
      </div>
      <label class="cw-manual-field">
        {props.t.text}
        <textarea data-backup="text" rows={3} value={text()} autocomplete="off" spellcheck={false} autocapitalize="off"
          onInput={e => { clear(); setText(e.currentTarget.value); }} />
      </label>
      <div class="app-prefs-group__actions" data-backup="preview">
        <Button size="sm" disabled={busy() || !text().trim()} onClick={() => void inspect()}>{props.t.preview}</Button>
        <Show when={busy()}><span role="status">{props.t.comparing}</span></Show>
      </div>
      <Show when={error()}>{reason => <p data-backup="error" role="alert">{props.t[reason()]}</p>}</Show>
      <Show when={preview()}>{data => <Comparison t={props.t} data={data()} locale={props.locale} />}</Show>
    </section>
  );
}

export function BackupView(props: { locale: Locale; features: Capabilities | undefined }) {
  const t = () => labels[props.locale];
  return (
    <Show keyed when={props.features}>{features => {
      const file = supportsFeature(features, 'download_backup');
      const qr = supportsFeature(features, 'get_backup_qr');
      const preview = supportsFeature(features, 'preview_backup');
      return (
        <div class="device-backup">
          <Show when={!file && !qr && !preview}><p role="status" data-backup="unsupported">{t().unsupported}</p></Show>
          <Show when={file || qr}><ExportSettings file={file} qr={qr} t={t()} /></Show>
          <Show when={preview}><PreviewSettings t={t()} locale={props.locale} /></Show>
        </div>
      );
    }}</Show>
  );
}
