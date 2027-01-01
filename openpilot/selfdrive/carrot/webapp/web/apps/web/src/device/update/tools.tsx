import { createEffect, createSignal, Show } from 'solid-js';
import { Dialog } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { ConfirmDialog } from '../confirm';
import type { Tool } from './AdvancedGit';
import { BranchChoices } from './Branches';
import { joined, short, type Summary } from './describe';
import { History } from './History';
import { JobStatus } from './JobStatus';
import { actionCopy, labels, type Purpose } from './labels';
import { repositoryName } from './remotes';
import { RemoteSettings } from './RemoteSettings';
import type { Selection, UpdateSource } from './source';
import { UndoChanges } from './UndoChanges';
import './update.css';

type Request = { change: Selection; purpose?: Purpose };

/** Everything that changes the installed files: the open tool, its confirmation and its result. */
export function createUpdateTools(props: {
  source: UpdateSource; summary: Summary; locale: Locale; notify: (text: string) => void;
  /** Still on the page, with nothing else open over it. */
  ready: () => boolean;
  /** Where the progress of a change without a tool shows. */
  status: () => HTMLElement | null | undefined;
  opener: (tool: Tool) => HTMLElement | null | undefined;
}) {
  const { report, busy, state, canApply, canListRemotes, remotes, check, change, canReadWorktree } = props.source;
  const t = () => labels[props.locale];
  const [tool, setTool] = createSignal<Tool>();
  const [request, setRequest] = createSignal<Request>();
  // The change sent from the open tool. Its result belongs in that dialog.
  const [sent, setSent] = createSignal<Request>();

  const installable = () => canApply() && props.source.pending() && report()?.checked_at != null;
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
      if (props.ready()) install(keep);
    });
  }
  const copy = (item: Request) => actionCopy(t(), item.change.action, item.change.branch, item.purpose);
  const prompt = (item: Request) => copy(item).prompt + (item.change.keep ? ' ' + t().keep : '');
  function target({ change: { target, name } }: Request) {
    return joined(name, short(target));
  }
  function submit(item: Request) {
    setRequest(undefined);
    setSent(tool() ? item : undefined);
    void props.source.apply(item.change);
    requestAnimationFrame(() => {
      const place = tool() ? document.querySelector<HTMLElement>('.maintenance-git [role="status"]')
        : props.status();
      place?.focus();
    });
  }
  // A finished change closes the tool that started it. A refused one stays there with its reason.
  createEffect(() => change()?.outcome, outcome => {
    if (outcome !== 'applied' && outcome !== 'unchanged') return;
    if (!sent()) {
      // Repair runs directly from the menu, without an enclosing tool dialog.
      if (change()?.action === 'repair') props.notify(props.summary.result().join(' '));
      return;
    }
    setSent(undefined);
    props.notify(props.summary.result().join(' '));
    finish();
  });
  const failure = () => {
    const last = change();
    return sent() && last && last.outcome !== 'applying' ? props.summary.result().join(' ') : undefined;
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
      if (open && document.activeElement === document.body) props.opener(open)?.focus();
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

  const Dialogs = () => (
    <>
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
                tracked={report()?.upstream?.split('/')[0]} saved={text => { props.notify(text); finish(); }} />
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
    </>
  );

  return { choose, tool, openTool, installable, install, retryInstall, repository, Dialogs };
}
