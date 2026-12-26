import { For, Show, createEffect, createSignal, createMemo } from 'solid-js';
import { Button, Dialog, IconPlay, Spinner } from '@carrot/ui';
import { loadTripSummary, type ReplayEventKind } from '@/entities/drive-replay';
import { formatClock, formatDashcamTimeRange, formatScreenDuration } from '@/entities/logs';
import { formatNumber, locale, t } from '@/shared/i18n';
import { LoadingDelay } from '@/shared/ui/loading';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { EVENT_LABEL_KEYS } from './ReplayInsightsPanel';

export function TripSummaryDialog(props: {
  route?: string;
  onPlay: (id: string, seconds: number) => void;
  onClose: () => void;
}) {
  const [attempt, retry] = createSignal(0);
  const [summary, setSummary] = createSignal<Awaited<ReturnType<typeof loadTripSummary>>>();
  const [failed, setFailed] = createSignal(false);
  createEffect(() => [props.route, attempt()] as const, ([route]) => {
    setSummary(undefined);
    setFailed(false);
    if (!route) return;
    const controller = new AbortController();
    void loadTripSummary(route, controller.signal).then((result) => {
      if (!controller.signal.aborted) setSummary(result);
    }).catch(() => {
      if (!controller.signal.aborted) setFailed(true);
    });
    return () => controller.abort();
  });
  const events = createMemo(() => {
    const list = summary()?.events ?? [];
    const groups = new Map<ReplayEventKind, (typeof list)[number][]>();
    for (const event of list) {
      const group = groups.get(event.kind);
      if (group) group.push(event);
      else groups.set(event.kind, [event]);
    }
    return [...groups];
  });
  const decimalFormats = createMemo(() => ({
    1: new Intl.NumberFormat(locale(), { minimumFractionDigits: 1, maximumFractionDigits: 1 }),
    2: new Intl.NumberFormat(locale(), { minimumFractionDigits: 2, maximumFractionDigits: 2 }),
  }));
  const decimal = (value: number, digits: 1 | 2) => decimalFormats()[digits].format(value);
  return (
    <Dialog open={props.route !== undefined} title={t('driveInsightsSummary')} closeLabel={t('close')}
      onClose={props.onClose} class="log-trip">
      <Show when={props.route !== undefined}>
        <Show when={summary()} fallback={
          <Show when={failed() || summary() === null}
            fallback={
              <LoadingDelay>
                <p role="status"><Spinner size="sm" /> {t('driveReplayLoading')}</p>
              </LoadingDelay>
            }>
            <p role="alert">{t(failed() ? 'rdReportError' : 'logsTripUnavailable')}</p>
            <Button size="sm" onClick={() => retry(attempt() + 1)}>{t('retry')}</Button>
          </Show>
        }>
          {(trip) => (
            <>
              <p class="cw-supporting-text">
                {formatDashcamTimeRange(trip().startEpoch, trip().endEpoch)}
                {' · '}{t('logsSegmentCount', { count: trip().segmentCount })}
              </p>
              <Show when={trip().segmentCount < trip().totalSegmentCount}>
                <p class="cw-supporting-text" role="status">
                  {t('logsTripPartial', {
                    total: formatNumber(trip().totalSegmentCount),
                    count: formatNumber(trip().segmentCount),
                  })}
                  <Button variant="ghost" size="sm" onClick={() => retry(attempt() + 1)}>{t('retry')}</Button>
                </p>
              </Show>
              <dl class="log-trip__metrics">
                <div>
                  <dt>{t('logsTripDuration')}</dt>
                  <dd>{formatScreenDuration(trip().durationSec)}</dd>
                </div>
                <div>
                  <dt>{t('logsTripDistance')}</dt>
                  <dd>{decimal(trip().distanceKm, 2)} km</dd>
                </div>
                <div>
                  <dt>{t('replayAnalysisAvgSpeed')}</dt>
                  <dd>{decimal(trip().avgSpeedKph, 1)} {t('driveSpeedUnit')}</dd>
                </div>
                <div>
                  <dt>{t('replayAnalysisMaxSpeed')}</dt>
                  <dd>{decimal(trip().maxSpeedKph, 1)} {t('driveSpeedUnit')}</dd>
                </div>
              </dl>
              <dl class="replay-kv">
                <div class="replay-kv__row">
                  <dt>{t('rdAutomatic')}</dt>
                  <dd>{formatScreenDuration(trip().autoSec)} · {decimal(trip().autoKm, 2)} km · {decimal(trip().autoSec / trip().durationSec * 100, 1)}%</dd>
                </div>
                <div class="replay-kv__row">
                  <dt>{t('rdManual')}</dt>
                  <dd>{formatScreenDuration(trip().durationSec - trip().autoSec)} · {decimal(trip().distanceKm - trip().autoKm, 2)} km · {decimal((1 - trip().autoSec / trip().durationSec) * 100, 1)}%</dd>
                </div>
              </dl>
              <div class="log-trip__breakdown">
                <details>
                  <DisclosureRow label={t('rdActions')} />
                  <dl class="replay-kv">
                    <div class="replay-kv__row"><dt>{t('rdActive')}</dt><dd>{formatScreenDuration(trip().activeSec)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdPedals')}</dt><dd>{formatScreenDuration(trip().gasSec)} · {formatScreenDuration(trip().brakeSec)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdOverrides')}</dt><dd>{formatNumber(trip().overrides)} · {formatScreenDuration(trip().overrideSec)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdDisengage')}</dt><dd>{formatNumber(trip().disengagements)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdStops')}</dt><dd>{formatNumber(trip().stops)} · {formatScreenDuration(trip().stopSec)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdCorner')}</dt><dd>{formatNumber(trip().corners)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdLateral')}</dt><dd>{decimal(trip().maxLatAccel, 2)} m/s²</dd></div>
                    <div class="replay-kv__row"><dt>{t('rdWarnings')}</dt><dd>{formatNumber(trip().warnings)}</dd></div>
                    <div class="replay-kv__row"><dt>{t('replayAnalysisSamples')}</dt><dd>{formatNumber(trip().samples)}</dd></div>
                  </dl>
                </details>
                <details open>
                  <DisclosureRow label={t('replayTabEvents')} count={formatNumber(trip().events.length)} />
                  <For each={events()} fallback={<p class="cw-supporting-text">{t('logsTripNoEvents')}</p>}>
                    {([kind, group]) => (
                      <details class="log-trip__events">
                        <DisclosureRow label={t(EVENT_LABEL_KEYS[kind])} count={formatNumber(group.length)} />
                        <For each={group}>
                          {(event) => (
                            <Button size="sm" variant="ghost" onClick={() => props.onPlay(event.segmentId, event.timeSec)}>
                              <IconPlay class="cw-icon--sm" />
                              <span>
                                {t('logsSegmentIndex', { index: event.index })} · {formatClock(event.epoch)} · {formatScreenDuration(event.timeSec)}
                                {event.peak !== undefined ? ' · ' + formatNumber(event.peak) + ' m/s²' : ''}
                              </span>
                            </Button>
                          )}
                        </For>
                      </details>
                    )}
                  </For>
                </details>
              </div>
              <p class="cw-supporting-text">{t('logsTripNote')}</p>
            </>
          )}
        </Show>
      </Show>
    </Dialog>
  );
}
