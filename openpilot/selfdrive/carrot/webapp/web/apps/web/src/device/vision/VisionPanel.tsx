import { createSignal, For, Show } from 'solid-js';
import type { Capabilities, VisionStatus } from '@carrot/protocol';
import { Button, Dialog, IconButton, IconExpand, IconReset, SegmentedControl, Skeleton, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { copyField } from '../copy-field';
import { SystemRow } from '../system-row';
import { createDraft, VisionEditor } from './editor';
import { VisionTuning } from './tuning';
import { labels } from './labels';
import { kinds, reading, reason, sides } from './reading';
import { createVisionSource } from './source';
import './vision.css';

const tasks = ['lane', 'bsd', 'editor', 'raw'] as const;
type Task = typeof tasks[number] | 'zoom';

function Raw(props: { status: VisionStatus; locale: Locale; close: () => void }) {
  const t = () => labels[props.locale];
  const [manual, setManual] = createSignal(false);
  let output!: HTMLTextAreaElement;
  // The panel is paused while this is open, so the text cannot move under a selection.
  const text = JSON.stringify(props.status, null, 2);
  return (
    <Dialog open title={t().raw} closeLabel={t().close} onClose={props.close}
      footer={<Button onClick={() => { setManual(!copyField(output, text)); output.focus(); }}>{t().copy}</Button>}>
      <div class="cw-manual-field">
        <textarea class="device-vision__json" aria-label={t().raw} ref={output} readonly rows={10} value={text} />
        <Show when={manual()}><span role="status">{t().manual}</span></Show>
      </div>
    </Dialog>
  );
}

export function VisionPanel(props: { locale: Locale; features: Capabilities | undefined }) {
  const source = createVisionSource();
  const t = () => labels[props.locale];
  const wide = () => source.camera() === 'wide';
  const alt = () => wide() ? t().widePhoto : t().roadPhoto;
  const [task, setTask] = createSignal<Task>();
  // Unsaved points stay while this tab is open, so leaving the editor never loses them.
  const draft = createDraft();
  function open(value: Task) {
    source.pause(true);
    setTask(value);
  }
  function close() {
    const edited = task() === 'editor';
    setTask(undefined);
    if (edited) source.reloadAreas();
    source.pause(false);
  }
  const state = () => source.error() ?? (source.status() ? 'ready' : 'loading');
  // Inference scales each axis independently when the saved coordinate space differs from the JPEG.
  const Photo = () => (
    <Show keyed when={source.photo()}>{url =>
      <div class="device-vision__scene">
        <img src={url} alt={alt()} onError={() => source.invalidPhoto(url)} />
        <Show when={wide() && source.areas()}>{areas =>
          <svg aria-hidden="true" preserveAspectRatio="none" viewBox={`0 0 ${areas().width} ${areas().height}`}>
            <For each={[areas().poly_left, areas().poly_right]}>{points =>
              <polygon points={points.map(point => point.join(',')).join(' ')} vector-effect="non-scaling-stroke" />
            }</For>
          </svg>
        }</Show>
      </div>
    }</Show>
  );
  return (
    <div class="device-vision" data-state={state()}>
      <Show when={source.error()}>{error =>
        <div class="app-prefs-group__actions">
          <p role="alert">{t()[error()]}</p>
          <Button size="sm" onClick={source.retry}>{t().retry}</Button>
        </div>
      }</Show>
      <Show when={state() === 'loading'}>
        <div role="status" class="device-vision__group">
          <span class="cw-supporting-text">{t().loading}</span>
          <Skeleton shape="text" />
        </div>
      </Show>
      <Show when={source.status()}>{data => <>
        <div class="device-vision__workspace">
          <div class="device-vision__results">
            <For each={kinds}>{kind =>
              <div data-vision={kind}>
                <strong>{t()[kind]}</strong>
                <Show when={reason(data(), kind)} fallback={
                  <For each={sides}>{side =>
                    <span class="cw-supporting-text">{t()[side]} · {t()[reading(data(), kind, side).label]}</span>
                  }</For>
                }>{message => <span class="cw-supporting-text">{t()[message()]}</span>}</Show>
              </div>
            }</For>
          </div>
          <section class="device-vision__group device-vision__preview" aria-label={alt()}>
            <div class="device-vision__camera">
              <SegmentedControl ariaLabel={t().camera} appearance="inset" size="sm"
                options={[{ value: 'wide', label: t().wide }, { value: 'road', label: t().road }]}
                value={source.camera()} onChange={source.select} />
              <span data-action="refresh-photo">
                <IconButton label={t().refresh} disabled={!source.available()} onClick={source.refresh}>
                  <IconReset class="cw-icon" aria-hidden="true" />
                </IconButton>
              </span>
              <span data-action="enlarge">
                <IconButton label={t().enlarge} disabled={!source.photo()} aria-haspopup="dialog" onClick={() => open('zoom')}>
                  <IconExpand class="cw-icon" aria-hidden="true" />
                </IconButton>
              </span>
            </div>
            <Show when={source.photo()} fallback={
              <div class="device-vision__empty">
                <span role="status" class="cw-supporting-text">
                  <Show when={source.loading()} fallback={t()[source.photoError() ?? 'frame']}>
                    <Spinner size="sm" /> {t().capture}
                  </Show>
                </span>
              </div>
            }><Photo /></Show>
          </section>
          <div class="device-vision__group">
            <ul class="system-list">
              <For each={tasks}>{name =>
                <li data-task={name}>
                  <SystemRow title={t().tasks[name]}
                    status={name === 'editor' && draft.dirty() ? t().changed : undefined} onClick={() => open(name)} />
                </li>
              }</For>
            </ul>
          </div>
        </div>
        <Show keyed when={task() === 'lane' || task() === 'bsd' ? task() as 'lane' | 'bsd' : undefined}>{kind =>
          <VisionTuning kind={kind} locale={props.locale} status={data()} features={props.features}
            onClose={close} onSaved={source.accept} />
        }</Show>
        <Show when={task() === 'editor'}>
          <VisionEditor locale={props.locale} draft={draft} src={wide() ? source.photo() : undefined} onClose={close} />
        </Show>
        <Show when={task() === 'raw'}><Raw status={data()} locale={props.locale} close={close} /></Show>
        <Show when={task() === 'zoom'}>
          <Dialog open wide focusableBody title={alt() + ' · #' + source.frame()} closeLabel={t().close} onClose={close}><Photo /></Dialog>
        </Show>
      </>}</Show>
    </div>
  );
}
