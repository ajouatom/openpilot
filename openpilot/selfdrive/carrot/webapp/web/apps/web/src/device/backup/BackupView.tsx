import { createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import { Button, Dialog, IconDownload, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { Comparison, Receipt } from './Comparison';
import { createReview } from './review';
import { labels, type Labels } from './labels';
import { downloadPath, generateQr } from './source';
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

// The Android picker switches to image/* when any accepted MIME is an image.
function BackupPicker(props: { label: string; image?: boolean; disabled: boolean; inspect: (file: File) => void }) {
  let input: HTMLInputElement | undefined;
  return (
    <span>
      <input hidden disabled={props.disabled} type="file" data-backup={props.image ? 'scan' : 'upload'} aria-label={props.label}
        accept={props.image ? 'image/png,image/jpeg,image/webp' : '.json,application/json'}
        ref={(el: HTMLInputElement) => { input = el; }}
        onChange={e => {
          const file = e.currentTarget.files?.[0];
          e.currentTarget.value = '';
          if (file) props.inspect(file);
        }} />
      <Button size="sm" disabled={props.disabled} onClick={() => input?.click()}>{props.label}</Button>
    </span>
  );
}

function RestoreFeedback(props: { t: Labels; locale: Locale; review: ReturnType<typeof createReview> }) {
  let feedback: HTMLDivElement | undefined;
  onSettled(() => {
    // Confirmation removes its invoker. Keep keyboard navigation near the result.
    if (document.activeElement === document.body) feedback?.focus({ preventScroll: true });
    feedback?.scrollIntoView({ block: 'start' });
  });
  return (
    <div class="app-prefs-group" tabindex={-1} ref={(el: HTMLDivElement) => { feedback = el; }}>
      <Show when={props.review.receipt()}>{receipt =>
        <Receipt t={props.t} locale={props.locale} result={receipt().result} changes={receipt().changes} />
      }</Show>
      <Show when={props.review.warning()}>{reason => <p data-backup="warning" role="alert">{props.t[reason()]}</p>}</Show>
    </div>
  );
}

function PreviewSettings(props: { t: Labels; locale: Locale; writable: boolean; previous: boolean }) {
  const review = createReview(props.writable);
  const restoring = () => review.busy() === 'restoring';
  return (
    <section class="app-prefs-group" aria-label={props.t.compare}>
      <h2 class="cw-section-title">{props.t.compare}</h2>
      <p class="cw-supporting-text">{props.writable ? props.t.restoreHint : props.t.hint}</p>
      <div class="app-prefs-group__actions">
        <BackupPicker label={props.t.upload} disabled={restoring()} inspect={review.inspect} />
        <BackupPicker label={props.t.scan} disabled={restoring()} image inspect={review.inspect} />
        <Show when={props.previous}>
          <span data-backup="previous">
            <Button size="sm" disabled={!!review.busy()} onClick={() => void review.inspect('previous')}>{props.t.previous}</Button>
          </span>
        </Show>
      </div>
      <label class="cw-manual-field">
        {props.t.text}
        <textarea data-backup="text" rows={3} value={review.text()} disabled={restoring()} autocomplete="off"
          spellcheck={false} autocapitalize="off" onInput={e => review.edit(e.currentTarget.value)} />
      </label>
      <div class="app-prefs-group__actions" data-backup="preview">
        <Button size="sm" disabled={!!review.busy() || !review.text().trim()} onClick={() => void review.inspect()}>
          {props.t.preview}
        </Button>
        <Show when={review.filename()}><bdi class="cw-supporting-text">{review.filename()}</bdi></Show>
        <Show when={review.previous() && !review.noPrevious()}><span>{props.t.previousValues}</span></Show>
        <Show when={review.busy()}>{busy => <span role="status">{props.t[busy()]}</span>}</Show>
      </div>
      <Show when={review.noPrevious()}><p role="status" data-backup="no-previous">{props.t.noPrevious}</p></Show>
      <Show when={!review.busy() && (review.receipt() || review.warning())}>
        <RestoreFeedback t={props.t} locale={props.locale} review={review} />
      </Show>
      <Show when={review.error()}>{reason => <p data-backup="error" role="alert">{props.t[reason()]}</p>}</Show>
      <Show keyed when={review.preview()}>{snapshot =>
        <Comparison t={props.t} data={snapshot.data} locale={props.locale} submit={review.submit}
          writable={props.writable && !!snapshot.data.revision} retry={!!snapshot.retry} preselect={!!snapshot.preselect} />
      }</Show>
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
      const writable = preview && supportsFeature(features, 'restore_backup');
      return (
        <div class="device-backup">
          <Show when={!file && !qr && !preview}><p role="status" data-backup="unsupported">{t().unsupported}</p></Show>
          <Show when={file || qr}><ExportSettings file={file} qr={qr} t={t()} /></Show>
          <Show when={preview}><PreviewSettings t={t()} locale={props.locale} writable={writable}
            previous={writable && supportsFeature(features, 'previous_backup')} /></Show>
        </div>
      );
    }}</Show>
  );
}
