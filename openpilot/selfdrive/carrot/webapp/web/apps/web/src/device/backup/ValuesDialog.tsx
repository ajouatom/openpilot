import { createSignal, onCleanup, onSettled, Show } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import { copyField } from '../copy-field';
import type { Labels } from './labels';
import { currentValues } from './source';

export function ValuesDialog(props: { t: Labels; copy: boolean; close: () => void }) {
  const [values, setValues] = createSignal<{ text: string; count: number }>();
  const [error, setError] = createSignal(false);
  const [copied, setCopied] = createSignal<boolean>();
  const controller = new AbortController();
  onCleanup(() => controller.abort());
  let field!: HTMLTextAreaElement;
  const copy = () => {
    const data = values();
    if (!data) return;
    setCopied(copyField(field, data.text));
    field.focus();
  };
  function load() {
    const { signal } = controller;
    setError(false);
    void currentValues(signal).then(data => {
      if (signal.aborted) return;
      setValues(data);
      if (props.copy) requestAnimationFrame(() => { if (!signal.aborted) copy(); });
    }).catch(() => {
      if (!signal.aborted) setError(true);
    });
  }
  onSettled(load);
  return (
    <Dialog open title={props.t.rows[props.copy ? 'copy-values' : 'view-values'][0]} closeLabel={props.t.close} onClose={props.close}
      footer={<Button size="sm" onClick={props.close}>{props.t.close}</Button>}>
      <div class="device-backup">
        <Show when={error()}>
          <p role="alert" data-backup="error">{props.t.failed}</p>
          <Button size="sm" onClick={load}>{props.t.again}</Button>
        </Show>
        <Show when={!error()}>
          <span role="status" class="cw-supporting-text">
            {!values() ? props.t.reading : copied() === undefined ? props.t.scope : copied() ? props.t.copied : props.t.manual}
          </span>
        </Show>
        <Show when={values()}>{data => <>
          <strong>{props.t.count.replace('{n}', String(data().count))}</strong>
          <label class="cw-manual-field">
            JSON
            <textarea ref={field} data-backup="values" readonly rows={12} value={data().text} />
          </label>
          <Button size="sm" onClick={copy}>{props.t.copy}</Button>
        </>}</Show>
      </div>
    </Dialog>
  );
}
