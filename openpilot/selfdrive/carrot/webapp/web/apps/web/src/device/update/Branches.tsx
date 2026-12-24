import { createEffect, createMemo, createSignal, For, Show } from 'solid-js';
import { HttpError, type GitBranch, type UpdateReport } from '@carrot/protocol';
import { Button, Skeleton, Spinner } from '@carrot/ui';
import type { Locale } from '@/shared/lib/shell-copy';
import { LoadingRegion } from '@/shared/ui/loading';
import { SystemActionRow } from '@/shared/ui/system-row';
import { joined, short, tag } from './describe';
import { labels, type Purpose } from './labels';
import { repositoryName } from './remotes';
import type { RemoteGroup, Selection, UpdateSource } from './source';

export type Choose = (action: Selection['action'], target: string, name?: string, purpose?: Purpose) => void;
type BranchesProps = {
  data: UpdateReport; source: UpdateSource; locale: Locale; choose: Choose; close: () => void;
  /** Match the first repository, the current branch included. */
  reset?: boolean;
};

/** Read every remote while the dialog is open. Closing it stops the remaining reads. */
function createScan(props: BranchesProps, wanted: () => boolean) {
  const { scanRemotes, canBrowseRemote, canListRemotes, groups, remotes } = props.source;
  const supported = () => wanted() && canBrowseRemote() && canListRemotes();
  const [attempt, setAttempt] = createSignal(0);
  const [error, setError] = createSignal<'branchError' | 'branchConflict'>();
  const [pending, setPending] = createSignal(supported);
  createEffect(() => [supported(), attempt()], ([start]) => {
    setError(undefined);
    setPending(!!start);
    if (!start) return;
    const controller = new AbortController();
    void scanRemotes(controller.signal).catch(reason => {
      if (!controller.signal.aborted) {
        setError(reason instanceof HttpError && reason.status === 409 ? 'branchConflict' : 'branchError');
      }
    }).finally(() => { if (!controller.signal.aborted) setPending(false); });
    return () => controller.abort();
  });
  // Without a fresh reading, fall back to the branches in the last report.
  const stored = createMemo(() => {
    const rows = new Map<string, RemoteGroup>();
    for (const item of props.data.branches) {
      const name = item.name.split('/')[0];
      const url = remotes()?.remotes.find(remote => remote.name === name)?.url;
      if (!rows.has(name)) rows.set(name, { name, url, status: 'ready', branches: [] });
      rows.get(name)!.branches.push(item);
    }
    return [...rows.values()];
  });
  const rows = () => {
    if (!wanted()) return [];
    if (!supported()) return stored();
    const list = groups();
    if (pending() && !list?.some(row => row.status !== 'loading')) return;
    return list ?? stored();
  };
  return { rows, pending, error,
    failed: () => !pending() && (!!error() || !!groups()?.some(row => row.status === 'error')),
    retry: () => setAttempt(n => n + 1) };
}

function Loading(props: { locale: Locale; close: () => void }) {
  const t = () => labels[props.locale];
  return (
    <div class="maintenance-stack">
      <LoadingRegion label={t().loadingBranches}>
        <div class="maintenance-stack" aria-hidden="true">
          <Skeleton shape="text" /><Skeleton shape="text" /><Skeleton shape="text" />
        </div>
      </LoadingRegion>
      <Button size="sm" class="device-update__stop" onClick={props.close}>{t().stop}</Button>
    </div>
  );
}

/** Choose a branch of any configured remote. A detached commit first returns to its own branch. */
export function BranchChoices(props: BranchesProps) {
  const t = () => labels[props.locale];
  const attached = () => !!props.data.branch || !props.source.canApply();
  const scan = createScan(props, attached);
  const locked = () => props.source.busy() || props.source.state() === 'error';
  const first = () => props.data.upstream?.split('/')[0] ?? 'origin';
  const rows = () => scan.rows()?.filter(row => !props.reset || row.name === first());
  // A device branch that follows another remote cannot take this one's name.
  const occupied = (entry: GitBranch, name: string) => {
    if (!props.source.canApply()) return;
    const local = props.data.local_branches?.find(item => item.name === name);
    if (local && local.upstream !== entry.name) return local.upstream ? t().occupied(local.upstream) : t().occupiedAlone;
  };
  // Only the followed branch has been read far enough to know its version.
  const version = (entry: GitBranch) => {
    const value = entry.hash === props.data.target ? props.data.target_version
      : entry.hash === props.data.head ? props.data.version : undefined;
    return value && tag(value);
  };
  // Branches that no remote lists can only be reached here.
  const local = () => {
    if (!props.source.canApply() || props.reset && attached()) return [];
    if (!attached()) return props.data.local_branches ?? [];
    if (scan.pending()) return [];
    const listed = new Set(scan.rows()?.flatMap(row => row.branches.map(item => item.name)));
    return (props.data.local_branches ?? []).filter(item => item.name !== props.data.branch && !listed.has(item.upstream ?? ''));
  };

  // When the list replaces the loading controls, keep keyboard focus in the dialog.
  let root: HTMLDivElement | undefined;
  createEffect(() => !!rows()?.length || !!local().length, ready => {
    if (!ready) return;
    const frame = requestAnimationFrame(() => {
      const dialog = root?.closest('dialog');
      if (dialog?.open && (document.activeElement === document.body || document.activeElement === dialog)) {
        root?.querySelector<HTMLElement>('button:enabled')?.focus({ preventScroll: true });
      }
    });
    return () => cancelAnimationFrame(frame);
  });

  return (
    <div ref={root} class="maintenance-stack">
      <Show when={rows()} fallback={<Loading locale={props.locale} close={props.close} />}>{list =>
        <For each={list()} keyed={row => row.name}>{row =>
          <section class="system-action-group" data-group={row().name}>
            <h3 class="cw-section-label">{joined(row().name, repositoryName(row().url))}</h3>
            <Show when={row().status === 'loading'}>
              <p class="cw-supporting-text" role="status"><Spinner size="sm" /> {t().loadingBranches}</p>
            </Show>
            <Show when={row().status === 'error'}><p class="cw-supporting-text" role="status">{t().branchError}</p></Show>
            <Show when={row().status === 'ready'}>
              <ul class="system-card__list">
                <For each={row().branches} fallback={<li class="cw-supporting-text">{t().noBranches}</li>}>{entry => {
                  const name = entry.name.slice(entry.name.indexOf('/') + 1);
                  const current = () => entry.name === props.data.upstream;
                  const blocked = () => current() ? undefined : occupied(entry, name);
                  return (
                    <SystemActionRow class="device-update__branch device-update__switch" title={name}
                      detail={blocked() ?? t().tip(joined(version(entry), short(entry.hash)))} status={current() ? t().here : undefined}
                      disabled={locked() || (current() && !props.reset)}
                      onClick={props.source.canApply() && !blocked()
                        ? () => props.choose('switch', entry.hash, entry.name, props.reset ? 'reset' : undefined) : undefined} />
                  );
                }}</For>
              </ul>
            </Show>
          </section>
        }</For>
      }</Show>
      <Show when={scan.failed()}>
        <Show when={scan.error()}>{key => <p role="alert">{t()[key()]}</p>}</Show>
        <Button size="sm" class="device-update__rescan" onClick={() => scan.retry()}>{t().retry}</Button>
      </Show>
      <Show when={!attached() || local().length}>
        <section class="system-action-group" data-group="">
          <h3 class="cw-section-label">{t().local}</h3>
          <ul class="system-card__list">
            <For each={local()} fallback={<li class="cw-supporting-text">{t().noReturn}</li>}>{entry =>
              <SystemActionRow class="device-update__branch device-update__resume" title={entry.name}
                detail={t().device(short(entry.hash))} disabled={locked()}
                onClick={() => props.choose('resume', entry.hash, entry.name)} />
            }</For>
          </ul>
        </section>
      </Show>
    </div>
  );
}
