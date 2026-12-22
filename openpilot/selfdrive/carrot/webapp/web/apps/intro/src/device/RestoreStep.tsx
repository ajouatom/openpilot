import { createEffect, createMemo, createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { RestoreDraft } from './flow';
import type { DeviceLocale } from '@carrot/device-entry';
import { Button, Checkbox, IconCheck, Spinner } from '@carrot/ui';
import { IconUpload } from '@/shared/ui/icons';
import { labels, setupLabels } from '../../../web/src/device/backup/labels';
import { compare, previewFailure, type Preview } from '../../../web/src/device/backup/source';
import { changeDescription } from '../../../web/src/device/backup/presentation';
import { itemTitle } from '../../../web/src/device/settings/queries';
import { DisclosureRow } from '../../../web/src/shared/ui/disclosure-row';
import { copy } from './labels';
import './restore.css';

type RestoreProps = {
  locale: DeviceLocale;
  preview: boolean;
  features: Capabilities | undefined;
  disabled?: boolean;
  selection: RestoreDraft | null;
  onChange: (value: RestoreDraft | null) => void;
};

// Android chooses an image-only picker if any accepted MIME is an image.
function Picker(props: { image?: boolean; label: string; disabled?: boolean; inspect: (file: File) => void }) {
  let input: HTMLInputElement | undefined;
  return (
    <span>
      <input type="file" hidden disabled={props.disabled} aria-label={props.label}
        ref={(element: HTMLInputElement) => { input = element; }}
        data-backup={props.image ? 'scan' : 'upload'}
        accept={props.image ? 'image/png,image/jpeg,image/webp' : '.json,application/json'}
        onChange={event => {
          const file = event.currentTarget.files?.[0];
          event.currentTarget.value = '';
          if (file) props.inspect(file);
        }} />
      <Button size="sm" disabled={props.disabled} onClick={() => input?.click()}>{props.label}</Button>
    </span>
  );
}

function Comparison(props: RestoreProps & { snapshot: Preview }) {
  const { data, payload } = props.snapshot;
  const all = data.changes.map(row => row.key);
  const [checked, setChecked] = createSignal(new Set<string>());
  const t = () => labels[props.locale];
  const extra = () => setupLabels[props.locale];
  const selectable = () => !!data.revision && !props.disabled;
  const unchanged = !all.length && data.same > 0;
  const ready = () => selectable() && (checked().size > 0 || unchanged);
  let summary: HTMLParagraphElement | undefined;
  onSettled(() => {
    if (document.activeElement === document.body) summary?.focus({ preventScroll: true });
    summary?.scrollIntoView({ block: 'nearest' });
  });

  function toggle(key: string, selected: boolean) {
    const next = new Set(checked());
    if (selected) next.add(key);
    else next.delete(key);
    setChecked(next);
  }

  function confirm() {
    if (!ready() || !data.revision) return;
    const changes = data.changes.filter(row => checked().has(row.key));
    const request = { payload, keys: changes.map(row => row.key), expected_revision: data.revision };
    props.onChange({ request, changes });
  }

  return (
    <div class="intro-block">
      <p class="intro-label" data-backup="summary" role="status" tabindex="-1"
        ref={(element: HTMLParagraphElement) => { summary = element; }}>
        {t().summary.replace('{changed}', String(all.length)).replace('{same}', String(data.same))
          .replace('{skipped}', String(data.skipped.length))}
      </p>
      <Show when={data.skipped.length}>
        <details data-backup="skipped">
          <DisclosureRow label={t().skipped} count={String(data.skipped.length)} />
          <p class="intro-note">{data.skipped.join(', ')}</p>
        </details>
      </Show>
      <Show when={!all.length && !unchanged}><p class="intro-error" role="alert">{extra().noValues}</p></Show>
      <Show when={!data.revision}><p role="status">{extra().readOnly}</p></Show>
      <Show when={all.length}>
        <div data-backup="all">
          <Checkbox label={t().all} disabled={!selectable()} checked={checked().size === all.length}
            indeterminate={checked().size > 0 && checked().size < all.length}
            description={t().selected.replace('{n}', String(checked().size)).replace('{total}', String(all.length))}
            onChange={value => setChecked(new Set(value ? all : []))} />
        </div>
        <ul class="intro-list intro-restore-step__changes" aria-label={t().compare}>
          <For each={data.changes}>{row => {
            const title = () => row.label ? itemTitle(row.label, row.key, props.locale) : row.key;
            return (
              <li class="intro-list__item" data-backup="change">
                <Checkbox disabled={!selectable()} label={title() === row.key ? row.key : title() + ' · ' + row.key}
                  description={changeDescription(row, t())}
                  checked={checked().has(row.key)} onChange={value => toggle(row.key, value)} />
              </li>
            );
          }}</For>
        </ul>
      </Show>
      <Show when={data.revision && (all.length || unchanged)}>
        <div data-backup="confirm">
          <Button variant="primary" disabled={!ready()} onClick={confirm}>
            {unchanged ? extra().confirmSame : extra().confirm}
          </Button>
        </div>
      </Show>
    </div>
  );
}

export function RestoreStep(props: RestoreProps) {
  const t = () => labels[props.locale];
  const extra = () => setupLabels[props.locale];
  const intro = createMemo(() => copy(props.locale));
  const [source, setSource] = createSignal<string | File>('');
  const [snapshot, setSnapshot] = createSignal<Preview>();
  const [error, setError] = createSignal<ReturnType<typeof previewFailure>>();
  const [busy, setBusy] = createSignal(false);
  const [dragging, setDragging] = createSignal(false);
  const supported = () => supportsFeature(props.features, 'preview_backup');
  let request: AbortController | undefined;
  let confirmation: HTMLDivElement | undefined;
  let dropzone: HTMLDivElement | undefined;
  onCleanup(() => request?.abort());
  // Confirmation and re-comparison both remove the button that had focus.
  createEffect(() => !!props.selection, (selected, previous) => {
    if (previous !== undefined && document.activeElement === document.body) {
      (selected ? confirmation : dropzone)?.focus();
    }
  });

  function edit(value: File | string) {
    request?.abort();
    setBusy(false);
    setError(undefined);
    setSnapshot(undefined);
    setSource(value);
    if (props.selection) props.onChange(null);
  }

  async function inspect(input: File | string) {
    if (props.disabled || !supported()) return;
    edit(input);
    request = new AbortController();
    const { signal } = request;
    setBusy(true);
    try {
      const result = await compare(input, signal);
      if (!signal.aborted) setSnapshot(result);
    } catch (reason) {
      if (!signal.aborted) setError(previewFailure(reason));
    } finally {
      if (!signal.aborted) setBusy(false);
    }
  }

  const text = () => {
    const value = source();
    return typeof value === 'string' ? value : '';
  };
  const file = () => {
    const value = source();
    return typeof value === 'string' ? undefined : value;
  };
  return (
    <div class="intro-block intro-restore-step">
      <Show when={!supported()}><p role="status" data-backup="unsupported">{t().unsupported}</p></Show>
      <Show when={supported() && !props.selection}>
        <p class="intro-lead">{props.preview ? t().hint : t().restoreHint}</p>
        <div class={dragging() ? 'intro-dropzone is-dragging' : 'intro-dropzone'}
          ref={el => { dropzone = el; }} tabindex="-1" role="group" aria-label={intro()['restore.dropTitle']}
          onDragOver={event => { event.preventDefault(); if (!props.disabled) setDragging(true); }}
          onDragLeave={() => setDragging(false)}
          onDrop={event => {
            event.preventDefault();
            setDragging(false);
            const input = event.dataTransfer?.files[0];
            if (input) void inspect(input);
          }}>
          <span class="intro-dropzone__icon" aria-hidden="true"><IconUpload /></span>
          <p class="intro-dropzone__title">{intro()['restore.dropTitle']}</p>
          <p class="intro-dropzone__hint">{extra().formats}</p>
          <div class="intro-dropzone__action">
            <span class="intro-dropzone__or" aria-hidden="true">{intro()['restore.dropOr']}</span>
            <Picker label={t().upload} disabled={props.disabled} inspect={inspect} />
            <Picker image label={t().scan} disabled={props.disabled} inspect={inspect} />
          </div>
          <Show when={file()}>{input => <bdi class="intro-note">{input().name}</bdi>}</Show>
        </div>
        <label class="intro-block intro-label">
          {t().text}
          <textarea rows={3} data-backup="text" spellcheck={false} autocomplete="off" autocapitalize="off"
            disabled={props.disabled} value={text()} onInput={event => edit(event.currentTarget.value)} />
        </label>
        <div class="intro-actions" data-backup="preview">
          <Button size="sm" disabled={props.disabled || busy() || (!text().trim() && !file())}
            onClick={() => void inspect(source())}>{error() || snapshot() ? extra().retry : t().preview}</Button>
          <Show when={busy()}><span class="intro-status" role="status"><Spinner size="sm" />{t().comparing}</span></Show>
        </div>
        <Show when={error()}>{reason => <p class="intro-error" role="alert" data-backup="error">{t()[reason()]}</p>}</Show>
        <Show keyed when={snapshot()}>{value => <Comparison {...props} snapshot={value} />}</Show>
      </Show>
      <Show when={props.selection}>{selection => <>
        <div class="intro-restored" role="status" data-backup="confirmed" tabindex="-1"
          ref={el => { confirmation = el; }}>
          <span class="intro-restored__icon" aria-hidden="true"><IconCheck /></span>
          <div class="intro-restored__body">
            <p class="intro-label">{intro().backup}</p>
            <Show when={file()}>{input => <bdi class="intro-restored__file">{input().name}</bdi>}</Show>
            <p class="intro-restored__count">
              {selection().changes.length ? extra().confirmed.replace('{n}', String(selection().changes.length)) : intro().unchanged}
            </p>
          </div>
        </div>
        <div class="intro-actions">
          <span data-backup="clear">
            <Button size="sm" disabled={props.disabled} onClick={() => edit('')}>{intro()['restore.chooseAnother']}</Button>
          </span>
          <span data-backup="recompare">
            <Button size="sm" disabled={props.disabled || !supported()}
              onClick={() => void inspect(selection().request.payload)}>{extra().retry}</Button>
          </span>
        </div>
      </>}</Show>
    </div>
  );
}
