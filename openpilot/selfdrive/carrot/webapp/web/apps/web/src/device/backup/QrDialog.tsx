import { createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import { copyField } from '../copy-field';
import type { Labels } from './labels';
import { generateQr } from './source';

export function QrDialog(props: { t: Labels; close: () => void }) {
  const [result, setResult] = createSignal<{ url: string; download: string; count: number; payload: string }>();
  const [error, setError] = createSignal(false);
  const [copied, setCopied] = createSignal<boolean>();
  const controller = new AbortController();
  let field!: HTMLTextAreaElement;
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
    <Dialog open title={props.t.rows['qr-backup'][0]} closeLabel={props.t.close} onClose={props.close}
      footer={<Button size="sm" onClick={props.close}>{props.t.close}</Button>}>
      <div class="device-backup">
        <Show when={error()} fallback={
          <span role="status" class="cw-supporting-text">
            {!result() ? props.t.generating : copied() === undefined ? props.t.scope : copied() ? props.t.copied : props.t.manual}
          </span>
        }><p role="alert" data-backup="qr-error">{props.t.qrError}</p></Show>
        <Show when={result()}>{qr => <>
          <strong>{props.t.count.replace('{n}', String(qr().count))}</strong>
          <img class="device-backup__qr" data-backup="image" src={qr().url} alt={props.t.rows['qr-backup'][0]}
            onLoad={event => event.currentTarget.scrollIntoView({ block: 'nearest' })} />
          <a class="cw-btn cw-btn--primary cw-btn--sm" data-backup="png" href={qr().download} download="params_backup.png">{props.t.png}</a>
          <label class="cw-manual-field">
            CQR4
            <textarea ref={field} data-backup="payload" readonly rows={3} value={qr().payload} />
          </label>
          <Button size="sm" onClick={() => { setCopied(copyField(field, qr().payload)); field.focus(); }}>{props.t.copy}</Button>
        </>}</Show>
      </div>
    </Dialog>
  );
}
