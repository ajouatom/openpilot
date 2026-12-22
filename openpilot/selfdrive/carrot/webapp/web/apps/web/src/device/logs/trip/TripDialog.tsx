import { createEffect, createSignal, Show } from 'solid-js';
import type { DashcamRoute } from '@carrot/protocol';
import type { PreferencesSource } from '@carrot/device-entry';
import { Button, Dialog, ProgressBar } from '@carrot/ui';
import { formatDashcamTimeRange, routeTitle } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { labels } from '../labels';
import { SegmentPlayer } from '../replay/SegmentPlayer';
import { tripLabels } from './labels';
import { loadTrip, type TripResult } from './load';
import { TripSummary } from './TripSummary';
import type { TripEvent } from './types';

export function TripDialog(props: {
  route: DashcamRoute; locale: Locale; source: PreferencesSource; close: () => void;
}) {
  const t = () => tripLabels[props.locale];
  const logs = () => labels[props.locale];
  const [attempt, retry] = createSignal(0);
  const [result, setResult] = createSignal<TripResult>();
  const [failed, setFailed] = createSignal(false);
  const [progress, setProgress] = createSignal({ done: 0, total: props.route.count });
  const [jump, setJump] = createSignal<TripEvent>();
  const range = formatDashcamTimeRange(props.route.start, props.route.end) || routeTitle(props.route.route);
  const again = () => <Button size="sm" variant="ghost" onClick={() => retry(n => n + 1)}>{logs().retry}</Button>;

  createEffect(attempt, () => {
    const request = new AbortController();
    const { signal } = request;
    setFailed(false);
    setResult(undefined);
    setProgress({ done: 0, total: props.route.count });
    void loadTrip(props.route.route, signal, (done, total) => {
      if (!signal.aborted) setProgress({ done, total });
    }).then(data => {
      if (!signal.aborted) setResult(data);
    }).catch(() => {
      if (!signal.aborted) setFailed(true);
    });
    return () => request.abort();
  });

  return (
    <>
      <Dialog open class="log-trip" title={t().title} closeLabel={logs().close} onClose={props.close}>
        <p class="cw-supporting-text">{range} · {logs().segments(result()?.total ?? progress().total)}</p>
        <Show when={result()?.totals} fallback={
          <Show when={failed() || result()} fallback={
            <>
              <p>{t().progress(progress().done, progress().total)}</p>
              <ProgressBar value={progress().done} max={progress().total} ariaLabel={t().title} />
            </>
          }>
            <p role="alert">{failed() ? t().error : t().unavailable}</p>
            {again()}
          </Show>
        }>
          {totals => <>
            <Show when={result()!.included < result()!.total}>
              <div class="log-trip__partial">
                <span class="cw-supporting-text" role="status">{t().partial(result()!.included, result()!.total)}</span>
                {again()}
              </div>
            </Show>
            <TripSummary locale={props.locale} totals={totals()} onPlay={setJump} />
          </>}
        </Show>
      </Dialog>
      <Show keyed when={jump()}>{event =>
        <SegmentPlayer item={event.item} startMs={event.timeMs} locale={props.locale} source={props.source}
          t={logs()} close={() => setJump(undefined)} />
      }</Show>
    </>
  );
}
