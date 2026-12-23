import { downloadText } from '../download';
import { Show, createSignal, onCleanup } from 'solid-js';
import { HttpError, type Capabilities, type DiagnosticDocument } from '@carrot/protocol';
import { Button, IconDownload, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';

export type PanelProps = { locale: Locale; features: Capabilities };
type Stage = 'running' | 'preparing' | 'capturing' | 'saving' | 'sending' | 'checking' | 'syncing' | 'readingSaved';
type Result = 'ready' | 'cleared' | 'cancelled' | 'saved' | 'sent' | 'synced' | 'skipped' | 'zoneOnly'
  | 'downloadStarted' | 'noSavedLog' | 'savedLogFailed'
  | 'denied' | 'failed' | 'stale' | 'saveUnknown' | 'sendUnknown' | 'syncUnknown' | 'partial' | 'clockFailed' | 'zoneFailed' | 'zoneReview';

function failure(stage: Stage, cause: unknown): Result {
  const status = cause instanceof HttpError ? cause.status : undefined;
  if (status === 403) return 'denied';
  if (stage === 'readingSaved') return status === 404 ? 'noSavedLog' : 'savedLogFailed';
  if (stage === 'sending' || stage === 'saving') {
    if (status === 409) return 'stale';
    return stage === 'sending' ? 'sendUnknown' : 'saveUnknown';
  }
  return stage === 'syncing' ? 'syncUnknown' : 'failed';
}

// Cancel only reads and preview generation. Losing a write response cannot undo the operation.
export function createAction() {
  const [busy, setBusy] = createSignal<Stage>();
  const [result, setResult] = createSignal<Result>();
  let active: AbortController | undefined;
  const locked = () => busy() === 'sending' || busy() === 'saving' || busy() === 'syncing';
  function cancel() {
    if (locked()) return;
    active?.abort();
    active = undefined;
    setBusy(undefined);
    setResult('cancelled');
  }
  async function run<T>(stage: Stage, request: (signal: AbortSignal) => Promise<T>, apply: (data: T) => Result | undefined) {
    if (active) return;
    active = new AbortController();
    const signal = active.signal;
    setBusy(stage);
    setResult(undefined);
    try {
      const data = await request(signal);
      if (!signal.aborted) setResult(apply(data));
    } catch (error) {
      if (!signal.aborted) setResult(failure(stage, error));
    } finally {
      if (!signal.aborted) {
        active = undefined;
        setBusy(undefined);
      }
    }
  }
  onCleanup(() => active?.abort());
  return { busy, result, locked, cancel, run, setResult };
}

export function Feedback(props: { action: ReturnType<typeof createAction>; locale: Locale }) {
  const reason = () => props.action.busy() ?? props.action.result();
  const error = () => !props.action.busy() && !!props.action.result()
    && !['ready', 'cleared', 'cancelled', 'saved', 'sent', 'synced', 'skipped', 'zoneOnly', 'downloadStarted'].includes(props.action.result() ?? '');
  return (
    <Show when={reason()}>{message =>
      <p class={message() === 'ready' ? 'cw-visually-hidden' : 'cw-supporting-text'} role={error() ? 'alert' : 'status'} data-reason={message()}>
        <Show when={props.action.busy()}><Spinner size="sm" /> </Show>
        {labels[props.locale][message()]}
      </p>
    }</Show>
  );
}

export function textOf(data: DiagnosticDocument): string {
  if (typeof data?.content !== 'string' || !data.content.trim()) throw new HttpError('invalid');
  return data.content;
}

export function Download(props: { locale: Locale; filename: string; text: string; label?: string; disabled: boolean }) {
  const [failed, setFailed] = createSignal(false);
  function download() {
    if (props.disabled) return;
    setFailed(false);
    try {
      downloadText(props.filename, props.text, 'text/plain');
    } catch {
      setFailed(true);
    }
  }
  return <>
    <Button size="sm" class="diag-download" disabled={props.disabled} onClick={download}>
      <IconDownload class="cw-icon cw-icon--sm" />{props.label ?? labels[props.locale].download}
    </Button>
    <Show when={failed()}><p role="alert">{labels[props.locale].downloadFailed}</p></Show>
  </>;
}
