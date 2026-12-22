import { createMemo, For, Show } from 'solid-js';
import { Button, IconPlay } from '@carrot/ui';
import { formatClock, formatScreenDuration } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import { DisclosureRow } from '@/shared/ui/disclosure-row';
import { labels } from '../labels';
import { panelLabels } from '../replay/panel-labels';
import { tripLabels } from './labels';
import type { TripEvent, TripKind, TripTotals } from './types';

export function TripSummary(props: {
  locale: Locale;
  totals: TripTotals;
  onPlay: (event: TripEvent) => void;
}) {
  const t = () => tripLabels[props.locale];
  const panel = () => panelLabels[props.locale];
  const logs = () => labels[props.locale];
  const trip = () => props.totals;
  const formats = createMemo(() => ({
    count: new Intl.NumberFormat(props.locale),
    one: new Intl.NumberFormat(props.locale, { minimumFractionDigits: 1, maximumFractionDigits: 1 }),
    two: new Intl.NumberFormat(props.locale, { minimumFractionDigits: 2, maximumFractionDigits: 2 }),
  }));
  const count = (value: number) => formats().count.format(value);
  const speed = (kph: number) => formats().one.format(kph) + ' km/h';
  const distance = (km: number) => formats().two.format(km) + ' km';
  const acceleration = (value: number) => formats().two.format(value) + ' m/s²';
  const driving = (seconds: number, km: number) => {
    const duration = trip().durationSec;
    const share = duration > 0 ? formats().one.format(seconds / duration * 100) + '%' : '—';
    return [formatScreenDuration(seconds), distance(km), share].join(' · ');
  };
  const warnings = () => trip().warnings;
  const warningCount = () => warnings().fcw + warnings().ldw + warnings().distracted;
  const groups = createMemo(() => {
    const { counts, events } = trip();
    return (Object.keys(counts) as TripKind[]).filter(kind => counts[kind] > 0)
      .map(kind => ({ kind, total: counts[kind], details: events.filter(event => event.kind === kind) }));
  });
  const eventCount = () => groups().reduce((sum, group) => sum + group.total, 0);
  const eventText = ({ item, timeMs, peak }: TripEvent) => [
    logs().segment(item.index + 1),
    item.start > 0 && formatClock(item.start + timeMs / 1000),
    formatScreenDuration(Math.floor(timeMs / 1000)),
    acceleration(peak),
  ].filter(Boolean).join(' · ');

  return (
    <>
      <dl class="log-trip__metrics">
        <div><dt>{t().duration}</dt><dd>{formatScreenDuration(trip().durationSec)}</dd></div>
        <div><dt>{t().distance}</dt><dd>{distance(trip().distanceKm)}</dd></div>
        <div>
          <dt>{panel().avgSpeed}</dt>
          <dd>{trip().durationSec > 0 ? speed(trip().distanceKm * 3600 / trip().durationSec) : '—'}</dd>
        </div>
        <div><dt>{panel().maxSpeed}</dt><dd>{speed(trip().maxSpeedKph)}</dd></div>
      </dl>
      <dl class="replay-kv">
        <div class="replay-kv__row"><dt>{t().automatic}</dt><dd>{driving(trip().autoSec, trip().autoKm)}</dd></div>
        <div class="replay-kv__row">
          <dt>{t().manual}</dt>
          <dd>{driving(Math.max(0, trip().durationSec - trip().autoSec), Math.max(0, trip().distanceKm - trip().autoKm))}</dd>
        </div>
      </dl>
      <div class="log-trip__breakdown">
        <details>
          <DisclosureRow label={t().actions} />
          <dl class="replay-kv">
            <div class="replay-kv__row"><dt>{t().active}</dt><dd>{formatScreenDuration(trip().activeSec)}</dd></div>
            <div class="replay-kv__row"><dt>{t().pedals}</dt><dd>{formatScreenDuration(trip().gasSec)} · {formatScreenDuration(trip().brakeSec)}</dd></div>
            <div class="replay-kv__row"><dt>{t().overrides}</dt><dd>{count(trip().overrides)} · {formatScreenDuration(trip().overrideSec)}</dd></div>
            <div class="replay-kv__row"><dt>{t().disengagements}</dt><dd>{count(trip().disengagements)}</dd></div>
            <div class="replay-kv__row"><dt>{t().stops}</dt><dd>{count(trip().stops)} · {formatScreenDuration(trip().stopSec)}</dd></div>
            <div class="replay-kv__row"><dt>{t().corners}</dt><dd>{count(trip().corners)}</dd></div>
            <div class="replay-kv__row"><dt>{t().lateral}</dt><dd>{acceleration(trip().maxLatAccel)}</dd></div>
            <Show when={warningCount() > 0} fallback={
              <div class="replay-kv__row"><dt>{t().warnings}</dt><dd>{count(0)}</dd></div>
            }>
              <For each={['fcw', 'ldw', 'distracted'] as const}>{key =>
                <div class="replay-kv__row"><dt>{t()[key]}</dt><dd>{count(warnings()[key])}</dd></div>
              }</For>
            </Show>
            <div class="replay-kv__row"><dt>{panel().samples}</dt><dd>{count(trip().samples)}</dd></div>
          </dl>
        </details>
        <details open>
          <DisclosureRow label={panel().events} count={count(eventCount())} />
          <For each={groups()} fallback={<p class="cw-supporting-text">{t().noEvents}</p>}>
            {({ kind, total, details }) => (
              <details class="log-trip__events">
                <DisclosureRow label={panel()[kind]} count={count(total)} />
                <Show when={details.length < total}>
                  <p class="cw-supporting-text">{t().limited(details.length, total)}</p>
                </Show>
                <For each={details}>{event => (
                  <Show when={event.item.video} fallback={
                    <p class="cw-supporting-text">{eventText(event)} · {logs().noVideo}</p>
                  }>
                    <Button size="sm" variant="ghost" onClick={() => props.onPlay(event)}
                      aria-label={[logs().play, panel()[kind], eventText(event)].join(' · ')}>
                      <IconPlay class="cw-icon--sm" aria-hidden="true" />
                      <span>{eventText(event)}</span>
                    </Button>
                  </Show>
                )}</For>
              </details>
            )}
          </For>
        </details>
      </div>
    </>
  );
}
