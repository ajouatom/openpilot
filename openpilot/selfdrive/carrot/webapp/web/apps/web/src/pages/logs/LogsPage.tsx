import { For, Show, createEffect, createMemo, createSignal, onSettled, untrack } from 'solid-js';
import { useLocation, useNavigate } from '@solidjs/router';
import { Button, Toast } from '@carrot/ui';
import {
  filterLogs,
  deletedRecordings, catalogPage, CATALOG_PAGE_SIZE, markRecentSegment, resumeTransfers,
  loadLogs,
  logsSnapshot,
  logsStatus,
  normalizeLogsFilter,
  normalizeLogsSort,
  playbackQueue,
  reloadLogs,
  sortLogs,
  type LogsFilter,
  type LogsSort,
} from '@/entities/logs';
import { createToast } from '@/shared/lib/toast';
import { t } from '@/shared/i18n';
import { LogVideoPlayer } from './ui/LogVideoPlayer';
import { LogsDashcamCard, LogsScreenCard } from './ui/LogsRecordCard';
import { LogsErrorState, LogsLoadingState } from './ui/LogsState';
import { LogsHeader } from './ui/LogsTabbar';
import { TripSummaryDialog } from './ui/TripSummaryDialog';
import './logs.css';

function logsRoute(filter: LogsFilter, sort: LogsSort): string {
  const params = new URLSearchParams();
  if (filter === 'screen') params.set('filter', filter);
  if (sort === 'oldest') params.set('sort', 'oldest');
  const query = params.toString();
  return query ? `/logs?${query}` : '/logs';
}

export function LogsPage() {
  const location = useLocation<{ fromLogList?: boolean }>();
  const navigate = useNavigate();
  const { message: toastMessage, show: showToast, clear: clearToast } = createToast();
  const [summaryRoute, setSummaryRoute] = createSignal<string | undefined>(undefined);

  onSettled(() => {
    void loadLogs();
  });
  createEffect(logsSnapshot, (snapshot) => { if (snapshot) resumeTransfers(); });

  const filter = createMemo(() => normalizeLogsFilter(location.query.filter));
  const sort = createMemo(() => normalizeLogsSort(location.query.sort));
  const filtered = createMemo(() => {
    const snapshot = logsSnapshot();
    if (!snapshot) return [];
    const records = filterLogs(snapshot, filter());
    const deleted = filter() === 'screen' ? deletedRecordings() : undefined;
    return sortLogs(deleted?.size
      ? records.filter((item) => item.kind !== 'screen' || !deleted.has(item.id))
      : records, sort());
  });

  const [pageCount, setPageCount] = createSignal(1);
  createEffect(() => [filter(), sort()] as const, () => { setPageCount(1); });
  const pageSize = () => filter() === 'screen' ? 80 : CATALOG_PAGE_SIZE;
  const page = createMemo(() => catalogPage(filtered(), 0, pageCount() * pageSize()));
  const loadMore = () => setPageCount((value) => value + 1);
  let loadAnchor: HTMLDivElement | undefined;
  createEffect(() => page().nextOffset, (offset) => {
    if (offset === null || !loadAnchor || !('IntersectionObserver' in window)) return;
    const observer = new IntersectionObserver(([entry]) => {
      if (entry?.isIntersecting && page().nextOffset === offset) loadMore();
    }, { rootMargin: '160px' });
    observer.observe(loadAnchor);
    return () => observer.disconnect();
  });

  const videoId = () => String(location.query.video ?? '');
  // Recordings share one queue across clips. A dashcam queue belongs to a single trip.
  const playing = createMemo(() => Boolean(videoId()));
  const queue = createMemo(() => {
    if (!playing()) return [];
    const records = filtered();
    return playbackQueue(records, filter() === 'screen' ? untrack(videoId) : videoId());
  });
  const activeIndex = createMemo(() => {
    const id = videoId();
    return queue().findIndex((clip) => clip.id === id);
  });
  createEffect(() => queue()[activeIndex()]?.segmentFolder, (folder) => {
    if (folder) markRecentSegment(folder);
  });
  const fromList = () => Boolean(location.state?.fromLogList ?? window.history.state?.fromLogList);
  const videoLink = (id: string, analysis = false, seconds?: number) => {
    const path = logsRoute(filter(), sort());
    const params = new URLSearchParams({ video: id });
    if (analysis) params.set('analysis', '1');
    if (seconds !== undefined) params.set('at', String(seconds));
    return path + (path.includes('?') ? '&' : '?') + params;
  };
  const play = (id: string, analysis = false, seconds?: number) => {
    // Keep the list mounted. Changes inside a session never add a Back step.
    const replace = activeIndex() >= 0;
    navigate(videoLink(id, analysis, seconds), {
      replace, scroll: false, state: { fromLogList: !replace || fromList() },
    });
  };
  const closePlayer = () => {
    if (fromList()) navigate(-1);
    else navigate(logsRoute(filter(), sort()), { replace: true, scroll: false });
  };

  const changeFilter = (next: LogsFilter) => {
    clearToast();
    navigate(logsRoute(next, sort()), { scroll: false });
  };

  return (
    <div class="cw-page logs-page logs-root">
      <LogsHeader
        meta={logsSnapshot() ? t('logsCount', { count: filtered().length }) : undefined}
        filter={filter()}
        onFilterChange={changeFilter}
        sort={sort()}
        onSort={(value) => navigate(logsRoute(filter(), value), { scroll: false })}
        showToast={showToast}
      />

      <Show when={logsStatus() === 'error'}>
        <LogsErrorState onRetry={() => void reloadLogs()} />
      </Show>

      <Show when={logsStatus() !== 'error'}>
        <Show when={logsSnapshot()} fallback={<LogsLoadingState filter={filter()} />}>
          {(snapshot) => (
            <Show
              when={filtered().length > 0}
              fallback={<p class="logs-empty">{t('logsEmpty')}</p>}
            >
              <ul class="logs-records" aria-label={t('logsTitle')}>
                <For each={page().records}>
                  {(record) => (
                    <li>
                      {record.kind === 'dashcam' ? (
                        <LogsDashcamCard
                          videoLink={videoLink}
                          onPlay={play}
                          onSummary={setSummaryRoute}
                          record={record}
                          showToast={showToast}
                        />
                      ) : (
                        <LogsScreenCard
                          onPlay={play}
                          record={record}
                          showToast={showToast}
                        />
                      )}
                    </li>
                  )}
                </For>
              </ul>
              <Show when={page().hasMore}>
                <div ref={loadAnchor} class="logs-load-more">
                  <Button variant="ghost" onClick={loadMore}>
                    {t('logsMorePage', { count: page().total - page().records.length })}
                  </Button>
                </div>
              </Show>
            </Show>
          )}
        </Show>
      </Show>
      <Show when={logsStatus() === 'ready' && videoId() && activeIndex() < 0}>
        <p class="logs-empty" role="status">{t('logsVideoUnavailable')}</p>
      </Show>
      <TripSummaryDialog route={summaryRoute()} onClose={() => setSummaryRoute(undefined)}
        onPlay={(id, seconds) => { setSummaryRoute(undefined); play(id, true, seconds); }} />
      <LogVideoPlayer
        startSec={Number(location.query.at)}
        queue={queue()}
        index={activeIndex()}
        dashcam={filter() === 'dashcam'}
        analysis={location.query.analysis === '1'}
        onPlay={play}
        onClose={closePlayer}
      />
      <Toast message={toastMessage()} />
    </div>
  );
}
