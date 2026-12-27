import { createSignal, createUniqueId, onCleanup, onSettled, Show } from 'solid-js';
import { Button, Dialog, Spinner } from '@carrot/ui';
import type { ScreenRecording, ScreenRecordingInfo } from '@carrot/protocol';
import { formatLocalDateTime } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { FileInfoDialog } from '@/shared/ui/screen-card';
import { fileSize } from '../file-size';
import { readInfo } from './catalog';
import { duration, recordedTime } from './format';
import type { RecordingLabels } from './labels';

type DialogProps = { item: ScreenRecording; t: RecordingLabels; close: () => void };

export function RecordingInfo(props: DialogProps & { locale: Locale }) {
  const [info, setInfo] = createSignal<ScreenRecordingInfo>();
  const [error, setError] = createSignal(false);
  const request = new AbortController();
  const load = async () => {
    setError(false);
    try {
      const data = await readInfo(props.item.id, request.signal);
      if (!request.signal.aborted) setInfo(data);
    } catch {
      if (!request.signal.aborted) setError(true);
    }
  };
  onCleanup(() => request.abort());
  // A live file can outgrow its versioned id before this dialog opens.
  onSettled(() => { if (!props.item.active) void load(); });
  const rows = () => {
    const data = info();
    const file = data?.recording ?? props.item;
    const t = props.t;
    const recorded = recordedTime(file.name);
    return [
      [t.duration, duration(file) ?? '—'],
      [t.resolution, data?.width && data.height ? `${data.width} × ${data.height}` : '—'],
      [t.fps, data?.fps?.toLocaleString(props.locale, { maximumFractionDigits: 3 }) ?? '—'],
      [t.frames, data?.frames?.toString() ?? '—'],
      [t.size, fileSize(file.size, props.locale)],
      [t.codec, data?.codec ?? '—'],
      [t.format, file.ext.toUpperCase()],
      recorded ? [t.recorded, recorded] : [t.modified, formatLocalDateTime(file.modified)],
    ];
  };
  return (
    <FileInfoDialog title={props.t.info} closeLabel={props.t.close} name={props.item.name} onClose={props.close} rows={rows()}>
      <Show when={props.item.active}><p class="cw-supporting-text">{props.t.active}</p></Show>
      <Show when={!props.item.active && !info()}>
        <div class="device-logs__status">
          <Show when={error()} fallback={<span role="status"><Spinner />{props.t.loading}</span>}>
            <span role="alert">{props.t.infoError}</span>
            <Button size="sm" onClick={load}>{props.t.retry}</Button>
          </Show>
        </div>
      </Show>
    </FileInfoDialog>
  );
}

export function DeleteRecording(props: DialogProps & { remove: () => Promise<void> }) {
  const description = createUniqueId();
  const [busy, setBusy] = createSignal(false);
  const [error, setError] = createSignal(false);
  const close = () => { if (!busy()) props.close(); };
  const confirm = async () => {
    if (busy() || props.item.active) return;
    setBusy(true);
    setError(false);
    try {
      await props.remove();
    } catch {
      setError(true);
      setBusy(false);
    }
  };
  return (
    <Dialog open class="logs-delete-dialog" title={props.t.confirm} describedBy={description}
      closeLabel={props.t.close} onClose={close}
      footer={<>
        <Button variant="secondary" disabled={busy()} onClick={close}>{props.t.cancel}</Button>
        <Button variant="danger" disabled={busy()} onClick={confirm}>{props.t.remove}</Button>
      </>}>
      <p id={description}>{props.t.warning(props.item.name)}</p>
      <Show when={busy()}><span role="status"><Spinner />{props.t.deleting}</span></Show>
      <Show when={error()}><span role="alert">{props.t.deleteError}</span></Show>
    </Dialog>
  );
}
