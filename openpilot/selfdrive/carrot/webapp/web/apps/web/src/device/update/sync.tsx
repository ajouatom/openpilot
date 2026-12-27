import { createEffect, createSignal, Show } from 'solid-js';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import { joined, type Summary } from './describe';
import { JobStatus } from './JobStatus';
import { actionCopy, labels } from './labels';
import type { UpdateSource } from './source';

/** Reads the branches again, and reports any task that has no dialog of its own. */
export function createSync(props: { source: UpdateSource; summary: Summary; locale: Locale; notify: (text: string) => void }) {
  const { report, busy, checking, state, change, check, cancelCheck } = props.source;
  const t = () => labels[props.locale];
  const [asking, setAsking] = createSignal(false);
  // What this page last started, until it ends well or is cancelled.
  const [syncing, setSyncing] = createSignal(false);
  async function sync() {
    setAsking(false);
    props.source.dismiss();
    setSyncing(true);
    const data = await check();
    if (data && data.state !== 'offline') {
      setSyncing(false);
      props.notify(t().synced);
    }
  }
  createEffect(() => props.source.cancelled(), stopped => { if (stopped) setSyncing(false); });
  const failure = () => {
    const last = change();
    if (last && !['applying', 'applied', 'unchanged'].includes(last.outcome)) return props.summary.result().join(' ');
    if (state() === 'error') return props.source.checkFailed() ? t().failed : t().error;
    return syncing() && !busy() && state() === 'offline' ? t().state.offline : undefined;
  };
  const task = () => {
    const last = change();
    if (last?.outcome === 'applying' || (last && failure())) return actionCopy(t(), last.action).title;
    if (checking() || syncing()) return t().sync;
    return state() === 'error' ? t().advanced : undefined;
  };

  const Status = () => (
    <Show when={task()}>{title =>
      <JobStatus title={title()} locale={props.locale} error={busy() ? undefined : failure()}
        cancel={checking() ? cancelCheck : undefined}
        retry={change() ? undefined : () => void (syncing() ? sync() : props.source.retry())} />
    }</Show>
  );
  const Confirm = () => (
    <Show when={asking()}>
      <ConfirmDialog class="device-update__confirm" title={t().confirm.sync.title}
        body={joined(t().confirm.sync.prompt, report()?.upstream)} confirmLabel={t().confirm.sync.action}
        cancelLabel={t().cancel} closeLabel={t().close} onConfirm={() => void sync()} onClose={() => setAsking(false)} />
    </Show>
  );
  return { ask: () => setAsking(true), task, Status, Confirm };
}
