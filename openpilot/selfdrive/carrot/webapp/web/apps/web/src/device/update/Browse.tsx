import { createMemo, For, Show } from 'solid-js';
import { Button, Dialog, IconChevronRight } from '@carrot/ui';
import type { GitBranch, UpdateReport } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { CommitHistory } from '@/shared/ui/update';
import { createHistory } from './history';
import type { HistorySession } from './history-session';
import { actionCopy, labels } from './labels';
import type { Selection, UpdateSource } from './source';

export type Panel = 'branches' | 'history' | 'remoteBranches';
type BrowseProps = {
  data: UpdateReport; source: UpdateSource; locale: Locale; advanced: boolean;
  panel?: Panel; open: (panel?: Panel) => void;
  choose: (action: Selection['action'], target: string, name?: string) => void;
};

function History(props: BrowseProps & { session: HistorySession }) {
  const t = () => labels[props.locale];
  const pages = props.session.paged ? createHistory(props.source, props.session, t) : undefined;
  const commits = createMemo(() => pages ? pages.commits()
    : props.data.history.map(item => ({ ...item, committedAt: item.committed_at })));
  return (
    <CommitHistory commits={commits()} current={props.data.head} locale={props.locale} view={props.session.view}
      branch={props.data.branch ?? props.data.head.slice(0, 9)} labels={t()} pages={pages}
      action={props.source.canApply() && props.data.branch ? hash =>
        <Button variant="ghost" size="sm" class="device-update__restore" aria-haspopup="dialog"
          disabled={props.source.busy() || props.source.state() === 'error'} aria-label={t().restore + ' · ' + hash.slice(0, 9)}
          onClick={() => props.choose('restore', hash)}>{t().restore}</Button> : undefined} />
  );
}

function Branches(props: BrowseProps & { local?: boolean }) {
  const t = () => labels[props.locale];
  const action = props.local ? 'resume' : 'switch';
  const inline = () => props.local && !props.advanced;
  const actionable = () => props.source.canApply() && (props.local || !!props.data.branch);
  const label = () => actionCopy(t(), action, props.data.branch).label;
  const current = (entry: GitBranch) => entry.name === (props.local ? props.data.branch : props.data.upstream);
  return (
    <section class={inline() ? 'app-prefs-group' : 'device-update__group'}>
      <Show when={inline()} fallback={
        <Show when={props.advanced && props.source.canApply() && props.panel !== 'remoteBranches'}>
          <h3 class="cw-section-label">{props.local ? t().local : t().remotes}</h3>
        </Show>
      }>
        <h2 class="cw-section-title">{t().local}</h2>
      </Show>
      <ul class={inline() ? 'system-list' : 'app-sheet-list'}>
        <For each={props.local ? props.data.local_branches : props.data.branches}
          fallback={<li class="cw-supporting-text">{t().noBranches}</li>}>{entry =>
          <li class={inline() ? 'system-row device-update__branch' : 'device-update__branch'}>
            <div class="system-row__copy">
              <span class="system-row__title">{entry.name}</span>
              <span class="cw-supporting-text" title={entry.hash}>
                {current(entry) ? (props.local ? t().installed : t().upstream) + ' · ' : ''}{entry.hash.slice(0, 9)}
              </span>
            </div>
            <Show when={actionable() && !current(entry)}>
              <Button size="sm" variant="ghost" class={'device-update__' + action} aria-haspopup="dialog"
                disabled={props.source.busy() || props.source.state() === 'error'} aria-label={label() + ' · ' + entry.name}
                onClick={() => props.choose(action, entry.hash, entry.name)}>{label()}</Button>
            </Show>
          </li>
        }</For>
      </ul>
    </section>
  );
}

export function Browse(props: BrowseProps) {
  const t = () => labels[props.locale];
  const resume = () => props.source.canApply() && !props.data.branch;
  const title = (panel: Panel) => panel === 'remoteBranches'
    ? [t().branches, props.source.discovered()?.name].filter(Boolean).join(' · ') : t()[panel];
  return (
    <>
      <Show when={resume() && !props.advanced}><Branches {...props} local /></Show>
      <ul class="system-list">
        <For each={['branches', 'history'] as const}>{key =>
          <li>
            <button type="button" class={'system-row system-row--button device-update__' + key}
              aria-haspopup="dialog" disabled={key === 'branches' && props.source.busy()} onClick={() => props.open(key)}>
              <span class="system-row__copy"><span class="system-row__title">{t()[key]}</span></span>
              <IconChevronRight class="cw-icon cw-icon--sm system-row__chevron" aria-hidden="true" />
            </button>
          </li>
        }</For>
      </ul>
      <Show when={props.panel}>{open =>
        <Dialog open wide={open() === 'history'} focusableBody class={'maintenance-git--' + open()}
          title={title(open())} closeLabel={t().close} onClose={() => props.open()}>
          <Show when={open() !== 'history'} fallback={
            <Show keyed when={props.source.historySession()}>{session => <History {...props} session={session} />}</Show>
          }>
            <Show when={open() === 'remoteBranches'} fallback={<>
              <Show when={props.advanced && props.source.canApply() && (props.data.local_branches?.length || resume())}>
                <Branches {...props} local />
              </Show>
              <Show when={!props.advanced || !resume()}><Branches {...props} /></Show>
            </>}>
              <Show when={props.source.discovered()} fallback={<p role="alert">{t().result.conflict}</p>}>{result =>
                <Branches {...props} data={{ ...props.data, branches: result().branches }} />
              }</Show>
            </Show>
          </Show>
        </Dialog>
      }</Show>
    </>
  );
}
