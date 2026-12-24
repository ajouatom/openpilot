import { createEffect, createSignal, Show } from 'solid-js';
import { Dialog, Toast } from '@carrot/ui';
import { supportsFeature, type Capabilities } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { createToast } from '@/shared/lib/toast';
import { SystemActionRow, SystemRowContent } from '@/shared/ui/system-row';
import { ConfirmDialog } from '../confirm';
import { gitToolsPath } from '../menus';
import { AdvancedGit, type Tool } from './AdvancedGit';
import { BranchChoices } from './Branches';
import { createRunning, createSummary, joined, short, tag, type SystemSource } from './describe';
import { History } from './History';
import { JobStatus } from './JobStatus';
import { actionCopy, labels, type Purpose } from './labels';
import { UpdatePolicy } from './policy';
import { RebootDialog } from './RebootDialog';
import { ReleaseCard } from './ReleaseCard';
import { repositoryName } from './remotes';
import { RemoteSettings } from './RemoteSettings';
import type { Selection, UpdateSource } from './source';
import { UndoChanges } from './UndoChanges';
import './update.css';

type Request = { change: Selection; purpose?: Purpose };

export function UpdateView(props: {
  source: UpdateSource; systemSource: SystemSource; locale: Locale; features: Capabilities | undefined; advanced: boolean;
}) {
  const { report, busy, state, canApply, canListRemotes, remotes, check, change, canReadWorktree } = props.source;
  const t = () => labels[props.locale];
  const running = createRunning(props.systemSource, props.source, () => props.locale);
  const summary = createSummary(props.source, () => running().restart, () => props.locale);
  const toast = createToast();
  const [tool, setTool] = createSignal<Tool>();
  const [request, setRequest] = createSignal<Request>();
  const [rebooting, setRebooting] = createSignal(false);
  // The change sent from the open tool. Its result belongs in that dialog.
  const [sent, setSent] = createSignal<Request>();
  let root: HTMLDivElement | undefined;

  const installable = () => canApply() && props.source.pending() && report()?.checked_at != null;
  const detached = () => canApply() && state() === 'detached';
  const reboot = () => running().restart && supportsFeature(props.features, 'preview_power')
    && supportsFeature(props.features, 'apply_power') ? () => setRebooting(true) : undefined;
  const repository = () => {
    const list = remotes()?.remotes;
    const remote = list?.find(item => item.name === (report()?.upstream?.split('/')[0] ?? 'origin')) ?? list?.[0];
    return repositoryName(remote?.url) ?? remote?.name;
  };

  // The name at the end of a row is optional. Dialogs report their own read errors.
  createEffect(() => canListRemotes(), listed => {
    if (!listed) return;
    const controller = new AbortController();
    props.source.listRemotes(controller.signal).catch(() => undefined);
    return () => controller.abort();
  });

  // Each new report can follow an edit, so the confirmation knows what it would replace.
  createEffect(() => canReadWorktree() && report(), data => {
    if (!data) return;
    const controller = new AbortController();
    void props.source.readWorktree(controller.signal);
    return () => controller.abort();
  });

  function choose(action: Selection['action'], target: string, name?: string, purpose?: Purpose, keep = false) {
    const data = report();
    if (data && canApply() && !busy() && state() !== 'error') {
      const selection = { action, target, head: data.head, branch: data.branch, name };
      // Fixed when the window opens. It sends only what the window says.
      setRequest({ change: { ...selection, keep: keep || props.source.replacesWork(selection) }, purpose });
    }
  }
  function install(keep = false) {
    const data = report();
    if (installable() && data?.target) choose('install', data.target, data.upstream ?? undefined, undefined, keep);
  }
  // Read the remote again and ask again. The earlier request is never repeated.
  async function retryInstall() {
    const keep = change()?.keep;
    const data = await check();
    if (data) requestAnimationFrame(() => {
      if (root?.isConnected && !document.querySelector('dialog[open]')) install(keep);
    });
  }
  const copy = (item: Request) => actionCopy(t(), item.change.action, item.change.branch, item.purpose);
  const prompt = (item: Request) => copy(item).prompt + (item.change.keep ? ' ' + t().keep : '');
  function target({ change: { action, target, name } }: Request) {
    const next = report()?.target_version;
    return joined(action === 'install' ? next && tag(next) : name, short(target));
  }
  function submit(item: Request) {
    setRequest(undefined);
    setSent(tool() ? item : undefined);
    void props.source.apply(item.change);
    requestAnimationFrame(() => {
      const place = tool() ? document.querySelector<HTMLElement>('.maintenance-git [role="status"]')
        : root?.querySelector<HTMLElement>('[data-status]');
      place?.focus();
    });
  }
  // A finished change closes the tool that started it. A refused one stays there with its reason.
  createEffect(() => change()?.outcome, outcome => {
    if (outcome !== 'applied' && outcome !== 'unchanged') return;
    if (!sent()) return;
    setSent(undefined);
    toast.show(summary.result().join(' '));
    finish();
  });
  const failure = () => {
    const last = change();
    return sent() && last && last.outcome !== 'applying' ? summary.result().join(' ') : undefined;
  };
  function again(item: Request) {
    const keep = item.change.keep || change()?.keep;
    setSent(undefined);
    props.source.dismiss();
    if (props.source.matchesReport(item.change)) setRequest({ ...item, change: { ...item.change, keep } });
  }
  function finish() {
    const open = tool();
    setTool(undefined);
    // Saving a repository or changing a branch reloads the rows, so the opener can lose focus.
    requestAnimationFrame(() => {
      if (open && document.activeElement === document.body) root?.querySelector<HTMLElement>('.device-update__' + open)?.focus();
    });
  }
  function close() {
    if (sent() && !busy()) props.source.dismiss();
    setSent(undefined);
    finish();
  }
  function openTool(open: Tool) {
    if (!busy()) props.source.dismiss();
    setTool(open);
  }

  return (
    <div ref={root} class="device-update" data-state={state()} data-outcome={change()?.outcome}>
      <Show when={props.advanced} fallback={<>
        <ReleaseCard source={props.source} summary={summary} locale={props.locale}
          install={installable() ? () => install() : undefined} retryInstall={() => void retryInstall()}
          goBack={detached() ? () => openTool('branches') : undefined} reboot={reboot()} />
        <Show when={state() !== 'unsupported'}>
          <ul class="system-list maintenance-tools">
            <SystemActionRow class="device-update__branches" title={t().branches} disabled={busy() || !report()}
              status={report() && (report()!.upstream ?? report()!.branch ?? t().noBranch)} onClick={() => openTool('branches')} />
            <SystemActionRow class="device-update__history" title={t().history} disabled={!report()}
              status={report() && short(report()!.head)} onClick={() => openTool('history')} />
            <li>
              <a class="system-row system-row--link" href={gitToolsPath}>
                <SystemRowContent title={t().advanced} status={repository()} />
              </a>
            </li>
          </ul>
        </Show>
        <UpdatePolicy locale={props.locale} features={props.features} blocked={report()?.blocked} />
      </>}>
        <AdvancedGit source={props.source} systemSource={props.systemSource} running={running} summary={summary}
          locale={props.locale} features={props.features} repository={repository()} open={openTool}
          idle={!tool()} notify={toast.show} reboot={reboot()} />
      </Show>
      <Show when={tool()}>{open =>
        <Dialog open wide={open() === 'history'} focusableBody={open() === 'history'}
          class={'maintenance-git maintenance-git--' + (open() === 'reset' ? 'branches' : open())}
          title={t()[open()]} closeLabel={t().close} onClose={close}>
          <div class="maintenance-stack">
            <Show when={sent()}>{item =>
              <JobStatus title={copy(item()).title} locale={props.locale} error={failure()}
                retry={props.source.matchesReport(item().change) ? () => again(item()) : undefined} />
            }</Show>
            <Show when={open() === 'repository'}>
              <RemoteSettings locale={props.locale} source={props.source}
                tracked={report()?.upstream?.split('/')[0]} saved={text => { toast.show(text); finish(); }} />
            </Show>
            <Show when={report()}>{data => <>
              <Show when={open() === 'branches' || open() === 'reset'}>
                <BranchChoices data={data()} source={props.source} locale={props.locale} choose={choose}
                  reset={open() === 'reset'} close={close} />
              </Show>
              <Show when={open() === 'undo'}>
                <UndoChanges data={data()} source={props.source} locale={props.locale} choose={choose} />
              </Show>
              <Show keyed when={open() === 'history' && props.source.historySession()}>{session =>
                <History data={data()} source={props.source} locale={props.locale} session={session}
                  restore={hash => choose('restore', hash)} />
              }</Show>
            </>}</Show>
          </div>
        </Dialog>
      }</Show>
      <Show keyed when={request()}>{item =>
        <ConfirmDialog class="device-update__confirm" title={copy(item).title} body={joined(prompt(item), target(item))}
          confirmLabel={copy(item).action} cancelLabel={t().cancel} closeLabel={t().close}
          disabled={busy() || !props.source.matchesReport(item.change)}
          onConfirm={() => submit(item)} onClose={() => setRequest(undefined)}>
          <Show when={!props.source.matchesReport(item.change)}><p role="alert">{t().result.conflict}</p></Show>
        </ConfirmDialog>
      }</Show>
      <Show when={rebooting()}>
        <RebootDialog locale={props.locale} features={props.features} notify={toast.show} onClose={() => setRebooting(false)} />
      </Show>
      <Toast message={toast.message()} />
    </div>
  );
}
