import { createSignal } from 'solid-js';
import { ActionMenu, SegmentedControl, type ActionMenuItem } from '@carrot/ui';
import {
  RECENT_LIMITS, deletedRecordings, logsSnapshot, recentSegments, restoreRecordings,
  newestSegmentFirst, toggleSegmentSort, transferJobs, type LogsFilter, type LogsSort,
} from '@/entities/logs';
import { LogSendDialog, transferMessage } from './LogSendDialog';
import { TransferHistory } from './TransferHistory';
import { t } from '@/shared/i18n';
import './logs-tabbar.css';

export interface LogsHeaderProps {
  meta?: string;
  filter: LogsFilter;
  onFilterChange: (filter: LogsFilter) => void;
  sort: LogsSort;
  onSort: (sort: LogsSort) => void;
  showToast: (message: string) => void;
}

/**
 * Logs page heading following the shared Settings page-head rhythm: title and
 * inline count on the left, with the compact dashcam/recording switcher in the
 * right-action slot beside the Settings-profile position.
 */
export function LogsHeader(props: LogsHeaderProps) {
  const [jobsOpen, setJobsOpen] = createSignal(false);
  const [recent, setRecent] = createSignal<readonly string[]>([]);
  const items = (): ActionMenuItem[] => {
    const menu: ActionMenuItem[] = [
      { label: t('logsNewest'), checked: props.sort === 'newest', onSelect: () => props.onSort('newest') },
      { label: t('logsOldest'), checked: props.sort === 'oldest', onSelect: () => props.onSort('oldest') },
    ];
    if (props.filter === 'dashcam') {
      menu.push({
        label: t('logsNewestSegmentFirst'), checked: newestSegmentFirst(), onSelect: toggleSegmentSort,
      });
      RECENT_LIMITS.forEach((limit, index) => menu.push({
        label: t('logsRecentSend', { count: limit }),
        separatorBefore: index === 0,
        onSelect: () => {
          const batch = recentSegments(logsSnapshot(), limit);
          if (batch.count) setRecent(batch.segments);
          else props.showToast(t('logsSendUnavailable'));
        },
      }));
    } else if (deletedRecordings().size) {
      menu.push({ label: t('logsRestoreFiles'), separatorBefore: true, onSelect: restoreRecordings });
    }
    menu.push({ label: t('logsJobs'), separatorBefore: true, onSelect: () => setJobsOpen(true) });
    return menu;
  };
  return (
    <>
    <header class="cw-page-head logs-header">
      <div class="cw-page-head__main logs-header__main">
        <h1 class="cw-page-head__title logs-header__title">{t('logsTitle')}</h1>
        {props.meta ? (
          <span class="cw-page-head__meta logs-header__meta">{props.meta}</span>
        ) : null}
        <ActionMenu
          class={transferJobs().some((job) => job.status === 'running') ? 'logs-tools logs-tools--busy' : 'logs-tools'}
          label={t('logsTools')} menuLabel={t('logsTools')} items={items()}
        />
      </div>
      <div class="logs-header__actions">
        <LogsTabbar filter={props.filter} onFilterChange={props.onFilterChange} />
      </div>
    </header>
    <TransferHistory open={jobsOpen()} onClose={() => setJobsOpen(false)} />
    <LogSendDialog
      open={recent().length > 0} segments={recent()}
      sourceLabel={t('logsRecentSend', { count: recent().length })}
      onClose={() => setRecent([])}
      onSend={(request) => { setRecent([]); props.showToast(transferMessage(request)); }}
    />
    </>
  );
}

export interface LogsTabbarProps {
  filter: LogsFilter;
  onFilterChange: (filter: LogsFilter) => void;
}

/**
 * Compact Logs filter switcher: the two dashcam/recording tabs sit in the
 * header right-action cluster using the shared small SegmentedControl at 44px
 * height.
 */
export function LogsTabbar(props: LogsTabbarProps) {
  const filterOptions = () => [
    { value: 'dashcam', label: t('logsFilterDashcam') },
    { value: 'screen', label: t('logsFilterScreen') },
  ];

  const changeFilter = (value: string) => {
    props.onFilterChange(value === 'screen' ? 'screen' : 'dashcam');
  };

  return (
    <div class="logs-tabbar">
      <SegmentedControl
        ariaLabel={t('logsFilterLabel')}
        value={props.filter}
        options={filterOptions()}
        onChange={changeFilter}
        size="sm"
        appearance="inset"
        class="cw-page-head__control logs-tabs"
      />
    </div>
  );
}
