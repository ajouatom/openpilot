import { For, createMemo } from 'solid-js';
import { Button } from '@carrot/ui';
import { branchList, branchPreview, commitPageSize, gitLog, type updateSummary } from '@/entities/maintenance';
import { locale, t } from '@/shared/i18n';
import { CommitHistory as History, ReleaseChanges as Changes } from '@/shared/ui/update';
import { SystemActionRow } from './SystemLinkRow';

export function ReleaseChanges(props: { result: ReturnType<typeof updateSummary> }) {
  return <Changes result={props.result} title={t('maintainChangesTitle', { count: props.result.commit_count })}
    expand={t('maintainExpand')} collapse={t('maintainCollapse')} />;
}

export function BranchChoices(props: { reset: boolean; busy: boolean; onChoose: (ref: string) => void }) {
  const repo = createMemo(branchList);
  const groups = createMemo(() => repo().remotes
    .filter(remote => !props.reset || remote === 'origin')
    .map(remote => ({
      remote,
      url: repo().remote_urls[remote],
      entries: repo().branch_items.filter(entry => entry.remote === remote),
    })));
  return (
    <For each={groups()}>{group => (
      <section class="system-action-group">
        <h3 class="cw-section-label">{group.remote} · {group.url}</h3>
        <ul class="system-card__list">
          <For each={group.entries}>{entry => {
            const current = () => entry.ref === repo().upstream;
            const tip = branchPreview(entry.name);
            return (
              <SystemActionRow title={entry.label} detail={t('maintainTip', { version: tip.version, hash: tip.hash })}
                status={current() ? t('maintainHere') : undefined} disabled={props.busy || (!props.reset && current())}
                onClick={() => props.onChoose(entry.ref)} />
            );
          }}</For>
        </ul>
      </section>
    )}</For>
  );
}

export function CommitHistory(props: { busy: boolean; onRestore: (hash: string) => void }) {
  const log = createMemo(gitLog);
  return (
    <History commits={log().commits} branch={branchList().upstream} current={log().current_commit}
      locale={locale()} pageSize={commitPageSize} labels={{
        allDates: t('maintainAllDates'), search: t('maintainHistorySearch'), clear: t('clear'),
        date: t('maintainDate'), empty: t('paletteNoResults'), undated: t('maintainUndated'),
        installed: t('maintainInstalled'), more: t('settingDepthSeeMore'),
      }}
      action={hash =>
        <Button variant="ghost" size="sm" disabled={props.busy} class="maintain-commit" aria-haspopup="dialog"
          aria-label={t('maintainRollback') + ' · ' + hash}
          onClick={() => props.onRestore(hash)}>{t('maintainRollback')}</Button>}
    />
  );
}
