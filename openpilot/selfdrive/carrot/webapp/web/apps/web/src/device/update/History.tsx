import { createMemo } from 'solid-js';
import { Button } from '@carrot/ui';
import type { UpdateReport } from '@carrot/protocol';
import type { Locale } from '@/shared/lib/shell-copy';
import { CommitHistory } from '@/shared/ui/update';
import { short } from './describe';
import { createHistory } from './history-pages';
import type { HistorySession } from './history-session';
import { labels } from './labels';
import type { UpdateSource } from './source';

export function History(props: {
  data: UpdateReport; source: UpdateSource; locale: Locale; session: HistorySession; restore: (hash: string) => void;
}) {
  const t = () => labels[props.locale];
  const pages = props.session.paged ? createHistory(props.source, props.session, t) : undefined;
  const commits = createMemo(() => pages ? pages.commits()
    : props.data.history.map(item => ({ ...item, committedAt: item.committed_at })));
  return (
    <CommitHistory commits={commits()} current={props.data.head} locale={props.locale} view={props.session.view}
      branch={props.data.upstream ?? props.data.branch ?? short(props.data.head)} labels={{ ...t(), installed: t().current }} pages={pages}
      action={props.source.canApply() && props.data.branch ? hash =>
        <Button variant="ghost" size="sm" class="device-update__restore" aria-haspopup="dialog"
          disabled={props.source.busy() || props.source.state() === 'error'} aria-label={t().restore + ' · ' + short(hash)}
          onClick={() => props.restore(hash)}>{t().restore}</Button> : undefined} />
  );
}
