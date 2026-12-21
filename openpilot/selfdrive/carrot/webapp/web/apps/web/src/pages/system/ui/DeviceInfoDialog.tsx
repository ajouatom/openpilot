import { For, Show, createEffect, createSignal, onCleanup } from 'solid-js';
import { Button, Dialog } from '@carrot/ui';
import { localizedLabel, type SystemDeviceInfoGroup } from '@/entities/system';
import { deviceInfoValue } from '@/features/device-settings';
import { locale, t } from '@/shared/i18n';

export interface DeviceInfoDialogProps {
  open: boolean;
  groups: readonly SystemDeviceInfoGroup[];
  onClose: () => void;
  onCopyStart: () => void;
  onCopied: (message: string) => void;
}

function supportValue(id: string, value: string): string {
  if (id !== 'imei') return value;
  return /^\d{15}$/.test(value) ? `${value.slice(0, 4)}••••••${value.slice(-4)}` : '—';
}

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
    props.onCopyStart();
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
    props.onCopied(success);
  };

  const copyAll = () => {
    const lang = locale();
    const text = props.groups
      .map((group) => {
        const heading = `[${localizedLabel(group.title, lang)}]`;
        const lines = group.rows.map(
          (row) => `${localizedLabel(row.label, lang)}: ${supportValue(row.id, deviceInfoValue(row, lang))}`,
        );
        return [heading, ...lines].join('\n');
      })
      .join('\n\n');
    void copy(text, t('systemDeviceInfoCopied'));
  };

  return (
    <Dialog
      open={props.open}
      title={t('systemDeviceInfoTitle')}
      closeLabel={t('close')}
      onClose={props.onClose}
      footer={
        <>
          <Button variant="secondary" size="sm" onClick={copyAll}>
            {t('systemDeviceInfoCopyAll')}
          </Button>
          <Button variant="primary" size="sm" onClick={props.onClose}>
            {t('close')}
          </Button>
        </>
      }
    >
      <div class="system-device-info">
        <Show when={feedback()}>
          <span role="status">{feedback()}</span>
        </Show>
        <Show when={manual()}>
          <label class="cw-manual-field">
            {t('systemDeviceInfoManual')}
            <textarea
              ref={(element: HTMLTextAreaElement) => { field = element; }}
              readonly
              rows={4}
              value={manual()}
              onFocus={(event) => event.currentTarget.select()}
            />
          </label>
        </Show>
        <For each={props.groups}>
          {(group) => (
            <section class="system-device-info__group">
              <h3 class="cw-section-label system-device-info__title">{localizedLabel(group.title, locale())}</h3>
              <div class="system-device-info__card">
                <For each={group.rows}>
                  {(row) => {
                    const labelText = () => localizedLabel(row.label, locale());
                    const valueText = () => deviceInfoValue(row, locale());
                    return (
                      <button
                        type="button"
                        class="system-device-info__row"
                        disabled={row.available === false}
                        title={row.available === false ? undefined : t('systemDeviceInfoCopyRow', {
                          label: labelText(), value: valueText(),
                        })}
                        onClick={() => void copy(valueText(), t('systemDeviceInfoRowCopied', {
                          label: labelText(),
                        }))}
                      >
                        <span class="system-device-info__key">{labelText()}</span>
                        <span
                          class="system-device-info__val"
                          data-mono={row.mono ? 'true' : undefined}
                        >
                          {valueText()}
                        </span>
                      </button>
                    );
                  }}
                </For>
              </div>
            </section>
          )}
        </For>
      </div>
    </Dialog>
  );
}
