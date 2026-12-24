import { Show, createSignal, onCleanup } from 'solid-js';
import { HttpError, type Capabilities, type DiagnosticDocument } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from './labels';

export type PanelProps = { locale: Locale; features: Capabilities };
type Stage = 'running' | 'preparing' | 'capturing' | 'sending' | 'checking' | 'syncing';
type Result = 'ready' | 'downloadFailed' | 'sent' | 'synced' | 'skipped' | 'zoneOnly'
  | 'denied' | 'failed' | 'stale' | 'sendUnknown' | 'syncUnknown' | 'partial' | 'clockFailed' | 'zoneFailed';

function failure(stage: Stage, cause: unknown): Result {
  const status = cause instanceof HttpError ? cause.status : undefined;
  if (status === 403) return 'denied';
  if (stage === 'sending') return status === 409 ? 'stale' : 'sendUnknown';
  return stage === 'syncing' ? 'syncUnknown' : 'failed';
}

/** One request at a time. A repeated tap waits for the first answer, so its button keeps the focus. */
export function createAction() {
  const [busy, setBusy] = createSignal<Stage>();
  const [result, setResult] = createSignal<Result>();
  let active: AbortController | undefined;
  const locked = () => busy() === 'sending' || busy() === 'syncing';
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
  return { busy, result, locked, run, setResult };
}

export function Feedback(props: { action: ReturnType<typeof createAction>; locale: Locale }) {
  const reason = () => props.action.busy() ?? props.action.result();
  // The screen already shows what a short read or a finished sync changed.
  const quiet = () => ['running', 'preparing', 'capturing', 'checking', 'ready', 'synced'].includes(reason() ?? '');
  const good = () => !!props.action.busy() || ['ready', 'sent', 'synced', 'skipped', 'zoneOnly'].includes(props.action.result() ?? '');
  return (
    <Show when={reason()}>{message =>
      <p class={quiet() ? 'cw-visually-hidden' : undefined} role={good() ? 'status' : 'alert'} data-reason={message()}>
        {labels[props.locale][message()]}
      </p>
    }</Show>
  );
}

export function textOf(data: DiagnosticDocument): string {
  if (typeof data?.content !== 'string' || !data.content.trim()) throw new HttpError('invalid');
  return data.content;
}
