import { createEffect, createMemo, createSignal, createUniqueId, onCleanup, onSettled, Show } from 'solid-js';
import { clearVisionConfig, saveVisionConfig, visionConfig, visionFailure } from '@carrot/protocol';
import {
  Button, Dialog, IconButton, IconChevronDown, IconChevronLeft, IconChevronRight,
  SegmentedControl, SelectField, Spinner,
} from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { createDraft, type Draft, limit, matches, pixel, validation } from './draft';
import { labels } from './labels';
import { Overlay } from './Overlay';
import './editor.css';

interface Props {
  src: string;
  locale: Locale;
  onClose: () => void;
}

type Failure = Exclude<ReturnType<typeof visionFailure>, 'cancelled'>;
type Action = 'loading' | 'saving' | 'restoring';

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

  return (
    <div class="vision-editor__tools">
      <div class="vision-editor__row">
        <Button class="vision-editor__add" size="sm" disabled={props.disabled || d.points().length >= limit}
          onClick={() => d.add()}>{t().add}</Button>
        <Button class="vision-editor__remove" size="sm" disabled={disabled()} onClick={d.remove}>{t().remove}</Button>
      </div>
      <Show when={d.points().length > 0}>
        <div class="vision-editor__row">
          <SelectField label={t().point} value={String(d.index())} disabled={props.disabled}
            onChange={value => d.select(d.side(), Number(value))}
            options={d.points().map((point, i) => ({ label: (i + 1) + ' · ' + point.join(', '), value: String(i) }))} />
          <Button variant="ghost" size="sm" disabled={props.disabled}
            onClick={() => setStep(value => value === 1 ? 5 : value === 5 ? 10 : value === 10 ? 50 : 1)}>
            {t().step} {step()} px
          </Button>
        </div>
        <div class="vision-editor__row">
          <IconButton label={t().moveLeft} disabled={disabled()} onClick={() => nudge(-1, 0)}><IconChevronLeft /></IconButton>
          <IconButton label={t().moveUp} disabled={disabled()} onClick={() => nudge(0, -1)}><IconChevronDown class="vision-editor__up" /></IconButton>
          <IconButton label={t().moveDown} disabled={disabled()} onClick={() => nudge(0, 1)}><IconChevronDown /></IconButton>
          <IconButton label={t().moveRight} disabled={disabled()} onClick={() => nudge(1, 0)}><IconChevronRight /></IconButton>
        </div>
      </Show>
    </div>
  );
}

export function VisionEditor(props: Props) {
  const t = () => labels[props.locale];
  const [action, setAction] = createSignal<Action | undefined>('loading');
  const [failure, setFailure] = createSignal<Failure>();
  const [result, setResult] = createSignal<'saved' | 'restored'>();
  const [confirm, setConfirm] = createSignal<'confirm' | 'discard'>();
  const [ready, setReady] = createSignal(false);
  const [configured, setConfigured] = createSignal(false);
  const d = createDraft(() => { setFailure(undefined); setResult(undefined); });
  const busy = () => !!action();
  const invalid = createMemo(() => validation(d.config()));
  const canSave = () => ready() && !busy() && !invalid() && d.dirty();
  const controller = new AbortController();
  const signal = controller.signal;
  const promptId = createUniqueId();
  let image!: HTMLImageElement;
  let editor!: HTMLDivElement;
  let returnFocus: HTMLElement | null;

  async function load() {
    setAction('loading');
    setReady(false);
    setFailure(undefined);
    try {
      const config = await visionConfig(signal);
      if (signal.aborted) return;
      try {
        await image.decode();
      } catch {
        if (!signal.aborted) setFailure('frame');
        return;
      }
      if (signal.aborted) return;
      const { naturalWidth: width, naturalHeight: height } = image;
      if (!width || !height || width > 8192 || height > 8192) {
        setFailure('frame');
        return;
      }
      d.reset(config ?? { width, height, poly_left: [], poly_right: [] });
      setConfigured(!!config);
      setReady(true);
    } catch (error) {
      const reason = visionFailure(error);
      if (!signal.aborted && reason !== 'cancelled') setFailure(reason);
    } finally {
      if (!signal.aborted) setAction(undefined);
    }
  }

  onSettled(() => { void load(); });
  onCleanup(() => controller.abort());

  async function write(reset: boolean) {
    if (reset ? !configured() || busy() || confirm() !== 'confirm' : !canSave()) return;
    setAction(reset ? 'restoring' : 'saving');
    setFailure(undefined);
    setResult(undefined);
    try {
      if (reset) {
        await clearVisionConfig(signal);
        if (signal.aborted) return;
        setConfirm(undefined);
        setResult('restored');
        // DELETE reinstates the server's own polygons. Never fabricate them locally.
        await load();
      } else {
        const saved = await saveVisionConfig(d.config(), signal);
        if (signal.aborted) return;
        if (!matches(saved, d.config())) {
          setFailure('invalid');
          return;
        }
        d.reset(saved, true);
        setConfigured(true);
        setResult('saved');
      }
    } catch (error) {
      const reason = visionFailure(error);
      if (!signal.aborted && reason !== 'cancelled') setFailure(reason);
    } finally {
      if (!signal.aborted) setAction(undefined);
    }
  }

  function ask(kind: 'confirm' | 'discard') {
    returnFocus = document.activeElement instanceof HTMLElement ? document.activeElement : null;
    setFailure(undefined);
    setConfirm(kind);
  }

  function close() {
    if (action() === 'saving' || action() === 'restoring') return;
    if (confirm()) {
      setFailure(undefined);
      return setConfirm(undefined);
    }
    if (ready() && d.dirty()) return ask('discard');
    props.onClose();
  }

  createEffect(confirm, current => {
    if (current) editor.closest('dialog')?.querySelector<HTMLButtonElement>('.vision-editor__cancel')?.focus();
    else if (returnFocus) {
      returnFocus.focus();
      returnFocus = null;
    }
  });

  function feedback() {
    const error = failure();
    if (error) return (result() === 'restored' ? t().restored + ' ' : '') + t()[error];
    const pending = action();
    if (pending) return t()[pending];
    if (confirm()) return '';
    if (d.points().length >= limit && d.dirty() && !invalid()) return t().maximum;
    const success = result();
    if (success) return t()[success];
    return d.dirty() ? t()[invalid() ?? 'dirty'] : '';
  }

  return (
    <Dialog open wide class="vision-editor-dialog" title={t().title} closeLabel={t().close} onClose={close}
      describedBy={confirm() ? promptId : undefined}
      footer={<>
        <span role="status" class="cw-supporting-text vision-editor__status" data-failed={failure() ? 'true' : undefined}>
          <Show when={busy()}><Spinner size="sm" /></Show>{feedback()}
        </span>
        <Show when={confirm()} fallback={
          <Show when={ready()} fallback={
            <Show when={failure()}>
              <Button class="vision-editor__retry" onClick={() => void load()}>{t().retry}</Button>
            </Show>
          }>
            <Button class="vision-editor__undo" disabled={busy() || !d.canUndo()} onClick={d.undo}>{t().undo}</Button>
            <Button class="vision-editor__save" variant="primary" disabled={!canSave()} onClick={() => void write(false)}>{t().save}</Button>
          </Show>
        }>
          <Button class="vision-editor__cancel" disabled={busy()} onClick={close}>{t().cancel}</Button>
          <Button class="vision-editor__confirm" variant="danger" disabled={busy()}
            onClick={() => confirm() === 'discard' ? props.onClose() : void write(true)}>
            {confirm() === 'discard' ? t().leave : t().delete}
          </Button>
        </Show>
      </>}>
      <div ref={editor} class="vision-editor">
        <Show when={confirm()}>{kind => <span id={promptId} role="alert">{t()[kind()]}</span>}</Show>
        <div class="vision-editor__workspace" hidden={!ready() || !!confirm()}>
          <SegmentedControl ariaLabel={t().side} value={d.side()} disabled={busy()}
            options={[
              { value: 'poly_left', label: t().left + ' (' + d.config().poly_left.length + ')' },
              { value: 'poly_right', label: t().right + ' (' + d.config().poly_right.length + ')' },
            ]} onChange={value => d.select(value === 'poly_right' ? 'poly_right' : 'poly_left', 0)} />
          <div class="vision-editor__frame">
            <img ref={image} alt={t().image} src={props.src} draggable={false} />
            <Show when={ready()}><Overlay draft={d} disabled={busy() || !!confirm()} /></Show>
          </div>
          <span class="cw-supporting-text">{t().hint}</span>
          <PointControls draft={d} disabled={busy()} locale={props.locale} />
          <Button class="vision-editor__reset" size="sm" variant="ghost" disabled={!configured() || busy()}
            onClick={() => ask('confirm')}>{t().reset}</Button>
        </div>
      </div>
    </Dialog>
  );
}
