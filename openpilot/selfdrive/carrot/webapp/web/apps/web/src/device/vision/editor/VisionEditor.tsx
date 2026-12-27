import { createEffect, createMemo, createSignal, For, onCleanup, onSettled, Show } from 'solid-js';
import { clearVisionConfig, saveVisionConfig, visionConfig, visionFailure, visionSnapshot } from '@carrot/protocol';
import { Button, Dialog, SegmentedControl, SelectField, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { type Draft, limit, matches, pixel, validation } from './draft';
import { labels } from './labels';
import { Overlay } from './Overlay';
import './editor.css';

interface Props {
  /** The wide photo already on screen. Without one, the editor takes its own. */
  src: string | undefined;
  draft: Draft;
  locale: Locale;
  onClose: () => void;
}

type Failure = Exclude<ReturnType<typeof visionFailure>, 'cancelled'>;
type Action = 'loading' | 'saving' | 'restoring';
const directions = [
  { label: 'up', icon: '↑', x: 0, y: -1 },
  { label: 'down', icon: '↓', x: 0, y: 1 },
  { label: 'toLeft', icon: '←', x: -1, y: 0 },
  { label: 'toRight', icon: '→', x: 1, y: 0 },
] as const;

function PointControls(props: { draft: Draft; disabled: boolean; locale: Locale }) {
  const d = props.draft;
  const t = () => labels[props.locale];
  const [step, setStep] = createSignal(5);
  const disabled = () => props.disabled || !d.selected();
  function nudge(x: number, y: number) {
    const point = d.selected();
    if (!point || props.disabled) return;
    d.move(pixel(d.config(), point[0] + x * step(), point[1] + y * step()));
  }

  return <>
    <div class="vision-editor__point">
      <Show when={d.points().length > 0}>
        <SelectField label={t().point} value={String(d.index())} disabled={props.disabled}
          onChange={value => d.select(d.side(), Number(value))}
          options={d.points().map((point, i) => ({ label: (i + 1) + ' · ' + point.join(', '), value: String(i) }))} />
      </Show>
      <Button size="sm" variant="ghost" disabled={props.disabled}
        onClick={() => setStep(value => value === 1 ? 5 : value === 5 ? 10 : 1)}>{t().step} {step()} px</Button>
    </div>
    <div class="vision-editor__directions">
      <For each={directions}>{({ label, icon, x, y }) =>
        <Button size="sm" disabled={disabled()} aria-label={t()[label]} onClick={() => nudge(x, y)}>{icon}</Button>
      }</For>
    </div>
    <div class="vision-editor__actions">
      <Button class="vision-editor__add" size="sm" disabled={props.disabled || d.points().length >= limit}
        onClick={() => d.add()}>{t().add}</Button>
      <Button class="vision-editor__remove" size="sm" disabled={disabled()} onClick={d.remove}>{t().remove}</Button>
      <Button class="vision-editor__mirror" size="sm" variant="ghost" disabled={disabled()} onClick={d.mirror}>{t().mirror}</Button>
      <Button class="vision-editor__clear" size="sm" variant="ghost" disabled={disabled()} onClick={d.clear}>{t().clear}</Button>
    </div>
  </>;
}

export function VisionEditor(props: Props) {
  const t = () => labels[props.locale];
  const d = props.draft;
  const [action, setAction] = createSignal<Action | undefined>('loading');
  const [failure, setFailure] = createSignal<Failure>();
  const [confirm, setConfirm] = createSignal(false);
  const [ready, setReady] = createSignal(false);
  const [own, setOwn] = createSignal<string>();
  const busy = () => !!action();
  const invalid = createMemo(() => validation(d.config()));
  const canSave = () => ready() && !busy() && !invalid() && d.dirty();
  const controller = new AbortController();
  const signal = controller.signal;
  let editor!: HTMLDivElement;

  async function size(url: string) {
    const image = new Image();
    image.src = url;
    await image.decode();
    const { naturalWidth: width, naturalHeight: height } = image;
    if (!width || !height || width > 8192 || height > 8192) throw new Error('Unexpected photo size');
    return { width, height };
  }

  async function load() {
    setAction('loading');
    setReady(false);
    setFailure(undefined);
    try {
      const config = await visionConfig(signal);
      let url = props.src ?? own();
      if (!url) {
        const blob = await visionSnapshot('wide', signal);
        if (signal.aborted) return;
        url = URL.createObjectURL(blob);
        setOwn(url);
      }
      let photo;
      try {
        photo = await size(url);
      } catch {
        if (!signal.aborted) setFailure('frame');
        return;
      }
      if (signal.aborted) return;
      d.load(config ?? { ...photo, poly_left: [], poly_right: [] });
      setReady(true);
    } catch (error) {
      const reason = visionFailure(error);
      if (!signal.aborted && reason !== 'cancelled') setFailure(reason);
    } finally {
      if (!signal.aborted) setAction(undefined);
    }
  }

  onSettled(() => { void load(); });
  onCleanup(() => {
    controller.abort();
    const url = own();
    if (url) URL.revokeObjectURL(url);
  });

  async function write(reset: boolean) {
    if (reset ? !ready() || busy() : !canSave()) return;
    setAction(reset ? 'restoring' : 'saving');
    setFailure(undefined);
    try {
      if (reset) {
        await clearVisionConfig(signal);
        if (signal.aborted) return;
        // DELETE reinstates the server's own polygons. Never fabricate them locally.
        d.forget();
      } else {
        const saved = await saveVisionConfig(d.config(), signal);
        if (signal.aborted) return;
        if (!matches(saved, d.config())) {
          setFailure('invalid');
          return;
        }
        d.accept(saved);
      }
      props.onClose();
    } catch (error) {
      const reason = visionFailure(error);
      if (!signal.aborted && reason !== 'cancelled') setFailure(reason);
    } finally {
      if (!signal.aborted) setAction(undefined);
    }
  }

  function close() {
    // A write already sent finishes here, so its result is never hidden.
    if (action() === 'saving' || action() === 'restoring') return;
    props.onClose();
  }

  // The confirmation replaces its trigger inside the same open dialog.
  let asked = false;
  createEffect(confirm, confirming => {
    if (!confirming && !asked) return;
    asked = confirming;
    editor.closest('dialog')
      ?.querySelector<HTMLButtonElement>(confirming ? '.vision-editor__cancel' : '.vision-editor__reset')?.focus();
  });

  // The dialog opens before its first control exists.
  createEffect(ready, value => {
    if (!value) return;
    const frame = requestAnimationFrame(() => {
      const dialog = editor.closest('dialog');
      const active = document.activeElement;
      if (active === document.body || active === dialog || active?.closest('.cw-dialog__head')) {
        editor.querySelector<HTMLElement>('.cw-segmented__item')?.focus({ preventScroll: true });
      }
    });
    return () => cancelAnimationFrame(frame);
  });

  const status = () => {
    const pending = action();
    if (pending) return t()[pending];
    if (d.points().length >= limit && d.dirty() && !invalid()) return t().maximum;
    return ready() && d.dirty() ? t()[invalid() ?? 'dirty'] : '';
  };
  const Feedback = () => <>
    <Show when={failure()}>{reason => <p role="alert" class="vision-editor__error">{t()[reason()]}</p>}</Show>
    <Show when={status()}>{text =>
      <span role="status" class="vision-editor__status"><Show when={busy()}><Spinner size="sm" /></Show>{text()}</span>
    }</Show>
    <Show when={failure() && !ready() && !busy()}>
      <Button class="vision-editor__retry" size="sm" onClick={() => void load()}>{t().retry}</Button>
    </Show>
  </>;

  return (
    <Dialog open wide title={confirm() ? t().reset : t().title} closeLabel={t().close} onClose={close}
      footer={<Show when={confirm()} fallback={<>
        <Button class="vision-editor__undo" disabled={!ready() || busy() || !d.canUndo()} onClick={d.undo}>{t().undo}</Button>
        <Button class="vision-editor__save" variant="primary" disabled={!canSave()} onClick={() => void write(false)}>{t().save}</Button>
      </>}>
        <Button class="vision-editor__cancel" disabled={busy()} onClick={() => { setFailure(undefined); setConfirm(false); }}>{t().cancel}</Button>
        <Button class="vision-editor__confirm" variant="primary" disabled={busy()} onClick={() => void write(true)}>{t().reset}</Button>
      </Show>}>
      <div ref={editor} class="vision-editor">
        <Show when={!confirm()} fallback={<><p>{t().confirm}</p><Feedback /></>}>
          <Show when={ready()} fallback={<Feedback />}>
            <div class="vision-editor__frame">
              <img alt="" src={props.src ?? own()} draggable={false} />
              <Overlay draft={d} label={t().area} disabled={busy()} />
            </div>
            <p class="cw-supporting-text">{t().hint}</p>
            <SegmentedControl ariaLabel={t().area} size="sm" value={d.side()} disabled={busy()}
              options={[
                { value: 'poly_left', label: t().left + ' (' + d.config().poly_left.length + ')' },
                { value: 'poly_right', label: t().right + ' (' + d.config().poly_right.length + ')' },
              ]} onChange={value => d.select(value === 'poly_right' ? 'poly_right' : 'poly_left', 0)} />
            <PointControls draft={d} disabled={busy()} locale={props.locale} />
            <Button class="vision-editor__reset" size="sm" variant="ghost" disabled={busy()}
              onClick={() => { setFailure(undefined); setConfirm(true); }}>{t().reset}</Button>
            <Feedback />
          </Show>
        </Show>
      </div>
    </Dialog>
  );
}
