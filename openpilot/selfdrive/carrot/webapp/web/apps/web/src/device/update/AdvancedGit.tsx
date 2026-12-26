import { createEffect, createSignal, Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { Button } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { SystemActionRow } from '@/shared/ui/system-row';
import { ConfirmDialog } from '../confirm';
import type { createRunning, Summary, SystemSource } from './describe';
import { joined } from './describe';
import { JobStatus } from './JobStatus';
import { labels } from './labels';
import type { UpdateSource } from './source';
import { Worktree } from './UndoChanges';
import { Versions } from './Versions';

export type Tool = 'repository' | 'undo' | 'reset' | 'history' | 'branches';

export function AdvancedGit(props: {
  source: UpdateSource; systemSource: SystemSource; running: ReturnType<typeof createRunning>; summary: Summary;
  locale: Locale; features: Capabilities | undefined; repository?: string; open: (tool: Tool) => void; maintain: (action: 'cleanup' | 'repair', head: string) => void;
  /** No tool dialog is open, so this page reports a task itself. */
  idle: boolean; notify: (text: string) => void;
  /** Defined while the installed version waits for a restart. */
  reboot?: () => void;
}) {
  const { report, busy, checking, state, change, check, cancelCheck, canApply, canCheck, canListRemotes } = props.source;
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
    if (last?.outcome === 'applying' || (last && failure())) return t().confirm[last.action === 'recover' ? 'reset' : last.action].title;
    if (checking() || syncing()) return t().sync;
    return state() === 'error' ? t().advanced : undefined;
  };
  const locked = () => busy() || !report();
  return (
    <>
      <div class="maintenance-stack">
        <h2 class="cw-section-title">{report()?.upstream ?? report()?.branch ?? (report() ? t().noBranch : props.summary.title())}</h2>
        <Show when={props.source.canReadWorktree()}><Worktree source={props.source} locale={props.locale} /></Show>
      </div>
      <Show when={props.reboot}>
        <ul class="system-list">
          <li class="system-row system-row--action">
            <span class="system-row__copy cw-supporting-text">{t().restart}</span>
            <Button variant="primary" size="sm" class="device-update__reboot" disabled={busy()}
              aria-haspopup="dialog" onClick={() => props.reboot?.()}>{t().rebootNow}</Button>
          </li>
        </ul>
      </Show>
      <Show when={state() !== 'unsupported'}>
        <ul class="system-list maintenance-tools">
          <SystemActionRow class="device-update__repository" title={t().repository} status={props.repository}
            disabled={busy() || !canListRemotes()} onClick={() => props.open('repository')} />
          <SystemActionRow class="device-update__sync" title={t().sync} status="git sync"
            disabled={busy() || !canCheck()} onClick={() => setAsking(true)} />
          <SystemActionRow class="device-update__cleanup" title={t().confirm.cleanup.title}
            disabled={locked() || !canApply() || !report()?.branch} onClick={() => props.maintain('cleanup', report()!.head)} />
          <SystemActionRow class="device-update__repair" title={t().confirm.repair.title}
            disabled={locked() || !canApply() || !report()} onClick={() => props.maintain('repair', report()!.head)} />
          <SystemActionRow class="device-update__undo" title={t().undo} status="git reset"
            disabled={locked() || !canApply()} onClick={() => props.open('undo')} />
          <SystemActionRow class="device-update__reset" title={t().reset}
            disabled={locked() || !canApply()} onClick={() => props.open('reset')} />
          <Show when={props.idle && task()}>{title =>
            <li class="maintenance-feedback">
              <JobStatus title={title()} locale={props.locale} error={busy() ? undefined : failure()}
                cancel={checking() ? cancelCheck : undefined}
                retry={change() ? undefined : () => void (syncing() ? sync() : props.source.retry())} />
            </li>
          }</Show>
        </ul>
        <details class="device-update__info">
          <summary class="cw-supporting-text">{t().versions}</summary>
          <Versions locale={props.locale} systemSource={props.systemSource} running={props.running}
            data={state() === 'error' ? undefined : report()} build={props.features?.server_build_id} failed={state() === 'error'} />
        </details>
      </Show>
      <Show when={asking()}>
        <ConfirmDialog class="device-update__confirm" title={t().confirm.sync.title}
          body={joined(t().confirm.sync.prompt, report()?.upstream)} confirmLabel={t().confirm.sync.action}
          cancelLabel={t().cancel} closeLabel={t().close} onConfirm={() => void sync()} onClose={() => setAsking(false)} />
      </Show>
    </>
  );
}
