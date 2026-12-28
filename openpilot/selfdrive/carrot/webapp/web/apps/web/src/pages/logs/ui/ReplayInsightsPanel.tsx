import { For, Show, createMemo, createSignal } from 'solid-js';
import { Button, SelectField, IconAlert, IconChevronRight } from '@carrot/ui';
import {
  formatReplayTime,
  sampleReplaySeries, replayForwardAt,
  type ReplayEvent,
  type ReplayEventKind,
  type ReplaySegment,
} from '@/entities/drive-replay';
import type { ReplayTab } from '@/entities/web-settings';
import { formatNumber, t, type MessageKey } from '@/shared/i18n';

export type ReplaySeek = (seconds: number, source: 'jump' | 'scrub') => void;

interface ReplayInsightsPanelProps {
  segment: ReplaySegment;
  activeTab: ReplayTab;
  timeSec: number;
  onSeek: ReplaySeek;
}

export const EVENT_LABEL_KEYS: Record<ReplayEventKind, MessageKey> = {
  hardBrake: 'replayEventHardBrake',
  hardAccel: 'rdHardAccel',
  overAccel: 'rdOverAccel',
  overDecel: 'rdOverDecel',
  laneChange: 'replayEventLaneChange',
  leadCutIn: 'replayEventLeadCutIn',
  speedLimit: 'replayEventSpeedLimit',
};

function graphSeries(values: readonly number[], width: number, height: number, pad: number) {
  if (!values.length) return null;
  let min = Infinity;
  let max = -Infinity;
  for (const value of values) {
    min = Math.min(min, value);
    max = Math.max(max, value);
  }
  const span = max - min || 1;
  const xAt = (progress: number) => pad + progress * (width - pad * 2);
  const yAt = (value: number) => height - pad - ((value - min) / span) * (height - pad * 2);
  const points = values
    .map((value, index) => {
      const x = xAt(index / Math.max(1, values.length - 1));
      const y = yAt(value);
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
  return { min, max, points, xAt, yAt };
}

function eventTitle(event: ReplayEvent): string {
  const label = t(EVENT_LABEL_KEYS[event.kind]);
  if (event.peak !== undefined) return label + ' · ' + formatNumber(event.peak) + ' m/s²';
  if (!event.side) return label;
  return `${label} · ${event.side === 'left' ? t('replayEventLeft') : t('replayEventRight')}`;
}

function ReplayEvents(props: {
  events: readonly ReplayEvent[];
  timeSec: number;
  onSeek: ReplaySeek;
}) {
  const [filter, setFilter] = createSignal('all');
  const kinds = createMemo(() => [...new Set(props.events.map((event) => event.kind))]);
  const selected = () => kinds().find((kind) => kind === filter()) ?? 'all';
  const visible = createMemo(() => props.events.filter((event) => selected() === 'all' || event.kind === selected()));
  return (
    <Show
      when={props.events.length > 0}
      fallback={<p class="replay-empty">{t('replayEventNone')}</p>}
    >
      <Show when={kinds().length > 1}>
        <SelectField label={t('rdFilter')} value={selected()} onChange={(value) => setFilter(value)}
          options={[{ value: 'all', label: t('rdAll') }, ...kinds().map((value) => ({ value, label: t(EVENT_LABEL_KEYS[value]) }))]} />
      </Show>
      <ol class="replay-events">
        <For each={visible()}>
          {(event) => (
            <li class="replay-event" data-tone={event.severity}
              aria-current={props.timeSec === event.timeSec ? 'time' : undefined}>
              <Button
                variant="ghost"
                class="replay-event__jump"
                title={t('driveReplaySeekEvent', {
                  time: formatReplayTime(event.timeSec),
                  event: eventTitle(event),
                })}
                aria-description={event.severity === 'info' ? undefined :
                  t(event.severity === 'danger' ? 'replayEventDanger' : 'replayEventWarning')}
                onClick={() => props.onSeek(event.timeSec, 'jump')}
              >
                <span class="replay-event__time">{formatReplayTime(event.timeSec)}</span>{' '}
                <span class="replay-event__title cw-section-label">{eventTitle(event)}</span>
                <Show when={event.severity !== 'info'}>
                  <IconAlert class="cw-icon--sm replay-event__severity" />
                </Show>
                <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
              </Button>
            </li>
          )}
        </For>
      </ol>
    </Show>
  );
}

function ReplayGraph(props: {
  label: string;
  values: readonly number[];
  progress: number;
  duration: number;
  onSeek: ReplaySeek;
  unit?: string;
  tone: 'speed' | 'steer' | 'gap';
}) {
  const series = createMemo(() => graphSeries(props.values, 300, 82, 6));
  const current = createMemo(() => sampleReplaySeries(props.values, props.progress) ?? 0);
  const rounded = (value: number) => props.tone === 'speed' ? Math.round(value) : Number(value.toFixed(1));
  const valueText = (value: number) => `${formatNumber(rounded(value))}${props.unit ? ` ${props.unit}` : ''}`;
  return (
    <div class={`replay-graph replay-graph--${props.tone}`}>
      <div class="replay-graph__head">
        <h3 class="replay-graph__label cw-section-label">{props.label}</h3>
        <span class="replay-graph__value cw-supporting-text">
          <Show when={series()} fallback={t('replayGraphEmpty')}>
            {t('replayGraphCurrent', { value: valueText(current()) })}
          </Show>
        </span>
      </div>
      <Show when={series()}>
        {(data) => (
          <div class="replay-graph__track">
            <svg
              class="replay-graph__svg"
              viewBox="0 0 300 82"
              preserveAspectRatio="none"
              role="img"
              aria-label={t('replayGraphRange', {
                label: props.label,
                min: valueText(data().min),
                max: valueText(data().max),
              })}
            >
              <path class="replay-graph__grid" d="M0 20 H300 M0 41 H300 M0 62 H300" />
              <polyline class="replay-graph__line" points={data().points} />
              <line class="replay-graph__cursor" x1={data().xAt(props.progress)}
                x2={data().xAt(props.progress)} y1="0" y2="100%" />
              <circle class="replay-graph__sample" cx={data().xAt(props.progress)}
                cy={data().yAt(current())} r="4" />
            </svg>
            <input type="range" aria-label={t('rdSeek', { label: props.label })}
              aria-valuetext={formatReplayTime(Math.round(props.progress * props.duration)) + ' · ' + valueText(current())}
              min="0" max={props.duration} step="1" value={Math.round(props.progress * props.duration)}
              onInput={(event) => props.onSeek(event.currentTarget.valueAsNumber, 'scrub')} />
          </div>
        )}
      </Show>
    </div>
  );
}

type TimedPanel = Omit<ReplayInsightsPanelProps, 'activeTab'>;

function ReplayGraphs(props: TimedPanel) {
  const progress = () => props.segment.durationSec > 0 ? props.timeSec / props.segment.durationSec : 0;
  return (
    <div class="replay-graphs">
      <ReplayGraph
        progress={progress()} duration={props.segment.durationSec} onSeek={props.onSeek}
        label={t('replayGraphSpeed')}
        values={props.segment.graphs.speed}
        unit={t('driveSpeedUnit')}
        tone="speed"
      />
      <ReplayGraph
        progress={progress()} duration={props.segment.durationSec} onSeek={props.onSeek}
        label={t('replayGraphSteering')}
        values={props.segment.graphs.steering}
        unit="°" tone="steer"
      />
      <ReplayGraph
        progress={progress()} duration={props.segment.durationSec} onSeek={props.onSeek}
        label={t('driveInsightsGap')}
        values={props.segment.graphs.gap}
        unit="s"
        tone="gap"
      />
    </div>
  );
}

function ReplayForward(props: TimedPanel) {
  const forward = createMemo(() => replayForwardAt(props.segment, props.timeSec));
  const nearest = createMemo(() => {
    const segment = props.segment;
    let best = 0;
    for (let second = 1; second < segment.durationSec; second++) {
      if (replayForwardAt(segment, second).rangeM < replayForwardAt(segment, best).rangeM) best = second;
    }
    return best;
  });
  const ego = () => sampleReplaySeries(props.segment.graphs.speed, props.timeSec / props.segment.durationSec);
  const speed = () => Number(forward().relSpeedKph.toFixed(1));
  return (
    <div class="replay-forward">
      <div class="replay-forward__plot" role="img" aria-label={t('replayForwardTitle')}>
        <svg viewBox="0 0 300 150" preserveAspectRatio="xMidYMid meet" aria-hidden="true">
          <path class="replay-forward__arc" d="M40 140 Q150 20 260 140" />
          <path class="replay-forward__arc replay-forward__arc--inner" d="M88 140 Q150 70 212 140" />
          <path class="replay-forward__lane" d="M150 140 V30" />
          <Show when={forward().leadPresent}>
            <rect class="replay-forward__lead" x="126" y={Math.max(4, 94 - forward().rangeM * 1.5)} width="48" height="28" rx="8" />
          </Show>
          <rect class="replay-forward__ego" x="128" y="122" width="44" height="14" rx="5" />
        </svg>
      </div>
      <dl class="replay-kv">
        <div class="replay-kv__row">
          <dt>{t('replayForwardObject')}</dt>
          <dd>{forward().leadPresent ? t('replayForwardLead') : t('replayForwardClear')}</dd>
        </div>
        <Show when={forward().leadPresent}>
          <div class="replay-kv__row">
            <dt>{t('replayForwardRange')}</dt>
            <dd>{forward().rangeM.toFixed(1)} m</dd>
          </div>
          <div class="replay-kv__row">
            <dt>{t('replayForwardRelSpeed')}</dt>
            <dd>{speed() > 0 ? '+' : ''}{formatNumber(speed())} {t('driveSpeedUnit')}</dd>
          </div>
          <Show when={ego() !== undefined}>
            <div class="replay-kv__row">
              <dt>{t('rdLeadSpeed')}</dt>
              <dd>{formatNumber(Math.round(ego()! + speed()))} {t('driveSpeedUnit')}</dd>
            </div>
          </Show>
          <div class="replay-kv__row">
            <dt>{t('rdLeadTime')}</dt>
            <dd>{speed() < 0 ? formatNumber(Number((-forward().rangeM * 3.6 / speed()).toFixed(1))) + ' s' : t('rdNotClosing')}</dd>
          </div>
        </Show>
      </dl>
      <Show when={forward().leadPresent}>
        <Button variant="ghost" size="sm" class="replay-forward__nearest" onClick={() => props.onSeek(nearest(), 'jump')}>
          {t('rdNear')} · {formatReplayTime(nearest())}
        </Button>
      </Show>
    </div>
  );
}

function ReplaySignalAnalysis(props: TimedPanel) {
  const [field, setField] = createSignal('speed');
  const range = createMemo(() => {
    const segment = props.segment;
    if (!segment.forward.leadPresent) return [];
    return Array.from({ length: segment.durationSec + 1 }, (_, time) => replayForwardAt(segment, time).rangeM);
  });
  const signals = createMemo(() => [
    { value: 'speed', label: t('replayGraphSpeed'), unit: t('driveSpeedUnit'), tone: 'speed' as const, data: props.segment.graphs.speed },
    { value: 'steering', label: t('replayGraphSteering'), unit: '°', tone: 'steer' as const, data: props.segment.graphs.steering },
    { value: 'gap', label: t('driveInsightsGap'), unit: 's', tone: 'gap' as const, data: props.segment.graphs.gap },
    { value: 'range', label: t('replayForwardRange'), unit: 'm', tone: 'gap' as const, data: range() },
  ]);
  const signal = createMemo(() => signals().find((item) => item.value === field()) ?? signals()[0]);
  const stats = createMemo(() => {
    const values = signal().data;
    if (!values.length) return null;
    const mean = values.reduce((total, n) => total + n, 0) / values.length;
    const point = (value: number) => ({
      value, time: Math.round(values.indexOf(value) / Math.max(1, values.length - 1) * props.segment.durationSec),
    });
    return { mean, min: point(Math.min(...values)), max: point(Math.max(...values)) };
  });
  const display = (value: number) => formatNumber(Number(value.toFixed(2))) + ' ' + signal().unit;
  return (
    <div class="replay-analysis">
      <SelectField label={t('rdField')} value={field()} options={signals()} onChange={(value) => setField(value)} />
      <ReplayGraph progress={props.timeSec / props.segment.durationSec} duration={props.segment.durationSec}
        values={signal().data} label={signal().label} tone={signal().tone} unit={signal().unit} onSeek={props.onSeek} />
      <Show when={stats()}>
        {(data) => (
          <div class="replay-extrema">
            <span class="cw-supporting-text">{t('rdMean')} · {display(data().mean)}</span>
            <For each={['min', 'max'] as const}>
              {(key) => (
                <Button size="sm" variant="ghost" onClick={() => props.onSeek(data()[key].time, 'jump')}>
                  {t(key === 'min' ? 'rdMin' : 'rdMax')} {display(data()[key].value)} · {formatReplayTime(data()[key].time)}
                </Button>
              )}
            </For>
          </div>
        )}
      </Show>
      <dl class="replay-kv">
        <div class="replay-kv__row">
          <dt>{t('replayAnalysisDuration')}</dt>
          <dd>{formatReplayTime(props.segment.durationSec)}</dd>
        </div>
        <div class="replay-kv__row">
          <dt>{t('replayAnalysisSamples')}</dt>
          <dd>{formatNumber(props.segment.analysis.samples)}</dd>
        </div>
        <div class="replay-kv__row">
          <dt>{t('replayAnalysisMaxSpeed')}</dt>
          <dd>{props.segment.analysis.maxSpeedKph} {t('driveSpeedUnit')}</dd>
        </div>
        <div class="replay-kv__row">
          <dt>{t('replayAnalysisAvgSpeed')}</dt>
          <dd>{props.segment.analysis.avgSpeedKph} {t('driveSpeedUnit')}</dd>
        </div>
        <div class="replay-kv__row">
          <dt>{t('replayAnalysisEventCount')}</dt>
          <dd>{props.segment.analysis.eventCount}</dd>
        </div>
      </dl>
      <p class="replay-note cw-supporting-text">
        <IconAlert class="cw-icon cw-icon--sm" aria-hidden="true" />
        <span>{t('replayAnalysisNote')}</span>
      </p>
    </div>
  );
}

export function ReplayInsightsPanel(props: ReplayInsightsPanelProps) {
  return (
    <>
      <Show when={props.activeTab === 'events'}>
        <ReplayEvents events={props.segment.events} timeSec={props.timeSec} onSeek={props.onSeek} />
      </Show>
      <Show when={props.activeTab === 'graphs'}>
        <ReplayGraphs {...props} />
      </Show>
      <Show when={props.activeTab === 'sensors'}>
        <ReplayForward {...props} />
      </Show>
      <Show when={props.activeTab === 'advanced'}>
        <ReplaySignalAnalysis {...props} />
      </Show>
    </>
  );
}
