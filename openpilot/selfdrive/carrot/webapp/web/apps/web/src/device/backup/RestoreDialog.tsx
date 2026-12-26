import { createEffect, createMemo, createSignal, createUniqueId, For, onSettled, Show } from 'solid-js';
import type { ApplyResult, BackupPreview } from '@carrot/protocol';
import { Button, Checkbox, Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { TrackBatch } from '../settings/batch';
import type { Labels } from './labels';
import { BackupPicker, hasCamera } from './Picker';
import { changeDescription, changeTitles } from './presentation';
import { createReview } from './review';

export type RestoreMode = 'restore-file' | 'qr-restore' | 'previous';
type Change = BackupPreview['changes'][number];
type Review = ReturnType<typeof createReview>;

function Receipt(props: { t: Labels; locale: Locale; result: ApplyResult; changes: Change[] }) {
  const titles = createMemo(() => changeTitles(props.changes, props.locale));
  const names = (keys: string[]) => keys.map(key => titles().get(key) ?? key).join(', ');
  return (
    <div role="status" tabindex="-1" data-backup="result" data-applied={props.result.applied.length} data-failed={props.result.failed.length}>
      <strong>{props.t.result.replace('{applied}', String(props.result.applied.length))
        .replace('{failed}', String(props.result.failed.length))}</strong>
      <Show when={props.result.applied.length}>
        <p class="cw-supporting-text">{names(props.result.applied)}</p>
      </Show>
      <Show when={props.result.failed.length}>
        <p class="cw-supporting-text">{props.t.failures} · {names(props.result.failed)}</p>
      </Show>
      <Show when={props.result.history_failed}><p role="alert" data-backup="history-error">{props.t.historyFailed}</p></Show>
    </div>
  );
}

function Source(props: { t: Labels; mode: RestoreMode; review: Review }) {
  const { review } = props;
  const qr = () => props.mode === 'qr-restore';
  const busy = () => !!review.busy();
  const camera = hasCamera();
  return <>
    <Show when={qr()} fallback={
      <BackupPicker kind="upload" label={props.t.upload} disabled={busy()} primary autofocus inspect={review.inspect} />
    }>
      <BackupPicker kind="scan" label={props.t.scan} disabled={busy()} primary autofocus inspect={review.inspect} />
      <Show when={camera}>
        <BackupPicker kind="camera" label={props.t.camera} disabled={busy()} inspect={review.inspect} />
      </Show>
    </Show>
    <label class="cw-manual-field">
      {props.t.text}
      <textarea data-backup="text" rows={4} value={review.text()} disabled={busy()} autocomplete="off"
        spellcheck={false} autocapitalize="off" onInput={event => review.edit(event.currentTarget.value)} />
    </label>
    <span class="device-backup__step" data-backup="preview">
      <Button size="sm" disabled={busy() || !review.text().trim()} onClick={() => void review.inspect()}>{props.t.preview}</Button>
    </span>
  </>;
}

/** One backup: choose it, choose settings, check them, then see what the device applied. */
export function RestoreDialog(props: {
  t: Labels; locale: Locale; mode: RestoreMode; writable: boolean; trackRestore: TrackBatch; close: () => void;
}) {
  const review = createReview(props.writable, props.trackRestore);
  const [selected, setSelected] = createSignal(new Set<string>());
  const [checking, setChecking] = createSignal(false);
  const note = createUniqueId();
  let body!: HTMLDivElement;
  const snapshot = () => review.preview();
  const changes = () => snapshot()?.data.changes ?? [];
  const writable = () => props.writable && !!snapshot()?.data.revision;
  const chosen = createMemo(() => changes().filter(row => selected().has(row.key)));
  const titles = createMemo(() => changeTitles(changes(), props.locale));
  const title = (row: Change) => titles().get(row.key) ?? row.key;
  const picking = () => props.mode !== 'previous' && !snapshot() && !review.receipt() && !review.warning() && review.busy() !== 'restoring';

  onSettled(() => { if (props.mode === 'previous') void review.inspect('previous'); });
  createEffect(snapshot, value => {
    setSelected(new Set(value?.preselect ? value.data.changes.map(row => row.key) : []));
    setChecking(false);
  });
  // A new step replaces the control that started it, or changes what it does.
  createEffect(() => [checking(), snapshot(), review.receipt(), review.warning(), review.error(), review.noPrevious()], ([step]) => {
    const target = body.querySelector<HTMLElement>(step ? '[data-backup=summary]' : '[tabindex="-1"]');
    target?.focus({ preventScroll: true });
    target?.scrollIntoView({ block: 'nearest' });
  });

  function toggle(key: string, on: boolean) {
    const next = new Set(selected());
    if (on) next.add(key);
    else next.delete(key);
    setSelected(next);
  }
  const counts = () => {
    const data = snapshot()?.data;
    return props.t.summary.replace('{changed}', String(changes().length))
      .replace('{same}', String(data?.same ?? 0)).replace('{skipped}', String(data?.skipped.length ?? 0));
  };
  const heading = () => {
    if (checking()) return props.t.review.replace('{n}', String(chosen().length));
    if (!snapshot()?.retry) return counts();
    return changes().length ? props.t.retryHint : props.t.noRetry;
  };

  return (
    <Dialog open title={props.t.rows[props.mode][0]} closeLabel={props.t.close} onClose={props.close}
      describedBy={checking() ? note : undefined}
      footer={<>
        <Show when={checking()} fallback={
          <Show when={snapshot() && !snapshot()?.retry && props.mode !== 'previous'} fallback={
            <Button size="sm" onClick={props.close}>{props.t.close}</Button>
          }>
            <span data-backup="another"><Button size="sm" onClick={() => review.edit('')}>{props.t.another}</Button></span>
          </Show>
        }>
          <Button size="sm" onClick={() => setChecking(false)}>{props.t.back}</Button>
        </Show>
        <Show when={writable() && changes().length}>
          <Show when={checking()} fallback={
            <span data-backup={snapshot()?.retry ? 'retry' : 'restore'}>
              <Button size="sm" variant="primary" disabled={!chosen().length} onClick={() => setChecking(true)}>
                {props.t.review.replace('{n}', String(chosen().length))}
              </Button>
            </span>
          }>
            <span data-backup="confirm">
              <Button size="sm" variant="primary" disabled={!!review.busy()}
                onClick={() => void review.submit(chosen().map(row => row.key))}>
                {props.t.apply.replace('{n}', String(chosen().length))}
              </Button>
            </span>
          </Show>
        </Show>
      </>}>
      <div ref={body} class="device-backup">
        <Show when={!review.error() && !review.warning() && !review.noPrevious()}>
          <span id={note} role="status" class="cw-supporting-text">{props.t[review.busy() ?? (checking() ? 'replace' : 'scope')]}</span>
        </Show>
        <Show when={review.noPrevious()}><p role="status" tabindex="-1" data-backup="no-previous">{props.t.noPrevious}</p></Show>
        <Show when={review.receipt()}>{receipt =>
          <Receipt t={props.t} locale={props.locale} result={receipt().result} changes={receipt().changes} />
        }</Show>
        <Show when={review.warning()}>{reason => <p data-backup="warning" role="alert" tabindex="-1">{props.t[reason()]}</p>}</Show>
        <Show when={review.error()}>{reason => <p data-backup="error" role="alert" tabindex="-1">{props.t[reason()]}</p>}</Show>
        <Show when={picking()}><Source t={props.t} mode={props.mode} review={review} /></Show>
        <Show when={snapshot()}>{value => <>
          <strong tabindex="-1" role="status" data-backup="summary">{heading()}</strong>
          <Show when={!checking() && !value().retry && value().data.skipped.length}>
            <details data-backup="skipped">
              <summary>{props.t.skipped}</summary>
              {value().data.skipped.join(', ')}
            </details>
          </Show>
          <Show when={!changes().length && !value().retry}>
            <p>{value().data.same ? props.t.same : props.t.noChanges}</p>
          </Show>
          <Show when={changes().length && writable() && !checking()}>
            <span data-backup="all">
              <Checkbox checked={chosen().length === changes().length}
                indeterminate={chosen().length > 0 && chosen().length < changes().length}
                label={props.t.selectAll.replace('{n}', String(chosen().length)).replace('{total}', String(changes().length))}
                onChange={on => setSelected(new Set(on ? changes().map(row => row.key) : []))} />
            </span>
          </Show>
          <ul class="device-backup__changes" aria-label={props.t.compare}>
            <For each={checking() ? chosen() : changes()}>{row =>
              <li data-backup="change">
                <Show when={writable() && !checking()} fallback={
                  <div class="system-row__copy">
                    <strong class="system-row__title">{title(row)}</strong>
                    <span class="cw-supporting-text">{changeDescription(row, props.t)}</span>
                  </div>
                }>
                  <Checkbox label={title(row)} description={changeDescription(row, props.t)}
                    checked={selected().has(row.key)} onChange={on => toggle(row.key, on)} />
                </Show>
              </li>
            }</For>
          </ul>
        </>}</Show>
      </div>
    </Dialog>
  );
}
