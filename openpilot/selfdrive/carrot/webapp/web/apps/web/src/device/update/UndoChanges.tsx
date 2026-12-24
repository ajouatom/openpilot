import { createEffect, createSignal, Show } from 'solid-js';
import type { GitCommit, UpdateReport } from '@carrot/protocol';
import { Button, SelectField } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import type { Choose } from './Branches';
import { joined, short } from './describe';
import { labels } from './labels';
import type { UpdateSource } from './source';

/** Files edited on the device are saved before a change, so show them before a choice is made. */
export function Worktree(props: { source: UpdateSource; locale: Locale }) {
  const t = () => labels[props.locale];
  const text = () => {
    const value = props.source.worktree();
    return !value ? '' : value === 'error' ? t().worktreeError : t().worktree(value.staged, value.unstaged);
  };
  return <p class="cw-supporting-text device-update__worktree">{text()}</p>;
}

/** Moves to an earlier commit, or back to a branch. Edited files are never lost. */
export function UndoChanges(props: { data: UpdateReport; source: UpdateSource; locale: Locale; choose: Choose }) {
  const t = () => labels[props.locale];
  const detached = () => !props.data.branch;
  const [commits, setCommits] = createSignal<GitCommit[]>();
  const [failed, setFailed] = createSignal(false);
  const [chosen, setChosen] = createSignal<string>();
  createEffect(() => [props.data.head, detached()] as const, ([head, branchless]) => {
    setCommits(undefined);
    setFailed(false);
    if (branchless) return;
    if (!props.source.paged()) {
      setCommits(props.data.history);
      return;
    }
    const controller = new AbortController();
    props.source.history({ query: '', date: '', head, offset: 0 }, controller).then(page => setCommits(page.commits), () => {
      if (!controller.signal.aborted) setFailed(true);
    });
    return () => controller.abort();
  });
  const options = () => detached()
    ? (props.data.local_branches ?? []).map(item => ({ value: item.name, label: joined(item.name, short(item.hash)) }))
    : (commits() ?? []).filter(item => item.hash !== props.data.head).slice(0, 20)
      .map(item => ({ value: item.hash, label: joined(short(item.hash), item.message) }));
  const selected = () => options().find(item => item.value === chosen()) ?? options()[0];
  // The field stays reachable while its commits load, so the dialog opens on it.
  const loading = () => !detached() && !commits() && !failed();
  const locked = () => props.source.busy() || props.source.state() === 'error';
  const empty = () => detached() ? t().noReturn : failed() ? t().historyError : commits() ? t().noUndo : t().loadingHistory;
  function submit() {
    const value = selected()?.value;
    if (!value) return;
    if (!detached()) return props.choose('restore', value, undefined, 'undo');
    const branch = props.data.local_branches?.find(item => item.name === value);
    if (branch) props.choose('resume', branch.hash, branch.name, 'undo');
  }
  return (
    <>
      <Show when={props.source.canReadWorktree()}><Worktree source={props.source} locale={props.locale} /></Show>
      <SelectField label={detached() ? t().undoBranch : t().undoTarget} value={selected()?.value ?? ''} disabled={locked() || (!loading() && !options().length)}
        options={options().length ? options() : [{ value: '', label: empty() }]} onChange={setChosen} />
      <Button class="device-update__undo-submit" disabled={locked() || !props.source.canApply() || !options().length}
        aria-haspopup="dialog" onClick={submit}>{t().undo}</Button>
    </>
  );
}
