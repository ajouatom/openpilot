import type { LogsFilter } from '@/entities/logs';
import { t } from '@/shared/i18n';
import { LogsErrorView, LogsSkeleton } from '@/shared/ui/logs-state';

export function LogsLoadingState(props: { filter: LogsFilter }) {
  return <LogsSkeleton label={t('logsLoading')} screen={props.filter === 'screen'} />;
}

export function LogsErrorState(props: { onRetry: () => void }) {
  return <LogsErrorView title={t('logsLoadErrorTitle')} hint={t('logsLoadErrorHint')} retryLabel={t('retry')} onRetry={props.onRetry} />;
}
