import { For, Show, createEffect, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog, type DialogProps } from '@carrot/ui';

export interface DeviceInfoRow {
  id: string;
  label: string;
  value: string;
  /** Opens in a bubble when the value in the status bar is touched. */
  note?: string;
  mono?: boolean;
  available?: boolean;
  /** Shortened in the text of the whole list, which people paste into support messages. */
  sensitive?: boolean;
}

export interface DeviceInfoGroup {
  id: string;
  title: string;
  rows: readonly DeviceInfoRow[];
}

interface DeviceInfoDialogProps {
  open: boolean;
  backBehavior?: DialogProps['backBehavior'];
  groups: readonly DeviceInfoGroup[];
  onClose: () => void;
  onCopyStart?: () => void;
  onCopied?: (message: string) => void;
  labels: {
    title: string;
    close: string;
    manual: string;
    copyAll: string;
    copied: string;
    copyRow: (label: string, value: string) => string;
    rowCopied: (label: string) => string;
  };
}

const masked = (value: string) => /^\d{15}$/.test(value) ? value.slice(0, 4) + '••••••' + value.slice(-4) : '—';

export function DeviceInfoDialog(props: DeviceInfoDialogProps) {
  const [manual, setManual] = createSignal('');
  const [feedback, setFeedback] = createSignal('');
  let attempt = 0;
  let field: HTMLTextAreaElement | undefined;

  const reset = () => {
    attempt += 1;
    setManual('');
    setFeedback('');
  };
  createEffect(() => props.open, (open) => {
    if (!open) reset();
  });
  onCleanup(() => { attempt += 1; });

  const copy = async (text: string, success: string) => {
    reset();
    props.onCopyStart?.();
    const current = attempt;
    try {
      if (!navigator.clipboard?.writeText) throw new Error('Clipboard unavailable');
      await navigator.clipboard.writeText(text);
    } catch {
      if (current !== attempt || !props.open) return;
      setManual(text);
      requestAnimationFrame(() => {
        if (current !== attempt || !props.open) return;
        field?.focus();
        field?.select();
      });
      return;
    }
    if (current !== attempt || !props.open) return;
    setFeedback(success);
    props.onCopied?.(success);
  };

  const copyAll = () => {
    const text = props.groups.map(group => {
      const lines = group.rows.map(row =>
        `${row.label}: ${row.sensitive && row.available !== false ? masked(row.value) : row.value}`);
      return [`[${group.title}]`, ...lines].join('\n');
    }).join('\n\n');
    void copy(text, props.labels.copied);
  };

  return (
    <Dialog
      open={props.open}
      backBehavior={props.backBehavior}
      title={props.labels.title}
      closeLabel={props.labels.close}
      onClose={props.onClose}
      footer={
        <>
          <Button variant="secondary" size="sm" onClick={copyAll}>
            {props.labels.copyAll}
          </Button>
          <Button variant="primary" size="sm" onClick={props.onClose}>
            {props.labels.close}
          </Button>
        </>
      }
    >
      <div class="system-device-info">
        <Show when={feedback()}><span role="status">{feedback()}</span></Show>
        <Show when={manual()}>
          <label class="cw-manual-field">
            {props.labels.manual}
            <textarea
              ref={(element: HTMLTextAreaElement) => { field = element; }}
              readonly
              rows={4}
              value={manual()}
              onFocus={(event) => event.currentTarget.select()}
            />
          </label>
        </Show>
        <For each={props.groups} keyed={group => group.id}>
          {group => (
            <section class="system-device-info__group">
              <h3 class="cw-section-label system-device-info__title">{group().title}</h3>
              <div class="system-device-info__card">
                <For each={group().rows} keyed={row => row.id}>
                  {row => (
                    <button
                      type="button"
                      class="system-device-info__row"
                      data-field={row().id}
                      disabled={row().available === false}
                      title={row().available === false ? undefined : props.labels.copyRow(row().label, row().value)}
                      onClick={() => void copy(row().value, props.labels.rowCopied(row().label))}
                    >
                      <span class="system-device-info__key">{row().label}</span>
                      <span class="system-device-info__val" data-mono={row().mono ? 'true' : undefined}>
                        {row().value}
                      </span>
                    </button>
                  )}
                </For>
              </div>
            </section>
          )}
        </For>
      </div>
    </Dialog>
  );
}
