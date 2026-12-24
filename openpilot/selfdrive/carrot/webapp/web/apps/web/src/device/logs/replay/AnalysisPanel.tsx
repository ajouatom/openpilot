import { createMemo, createSignal, For, Show } from 'solid-js';
import { Button, IconAlert, IconChevronRight, SegmentedControl, SelectField } from '@carrot/ui';
import { formatScreenDuration } from '@/entities/logs/presentation';
import type { Locale } from '@/shared/lib/shell-copy';
import type { ReplayData, ReplayEvent, ReplaySample, ReplayTab } from './data';
import { panelLabels, type PanelLabels } from './panel-labels';
import { fields, reading, series, statistics, units, type Field } from './panel-series';
import '../../../pages/logs/replay.css';
import './panel.css';

type PanelProps = {
  locale: Locale;
  data: ReplayData;
  position: number;
  duration: number;
  sample: ReplaySample | undefined;
  tab: ReplayTab;
  onTab: (tab: ReplayTab) => void;
  /** A jump also brings the playback position back into view. */
  seek: (timeMs: number, jump?: boolean) => void;
};
type View = PanelProps & { t: PanelLabels; format: (value: number) => string };
const tabs: readonly ReplayTab[] = ['events', 'graphs', 'sensors', 'advanced'];
const time = (ms: number) => formatScreenDuration(Math.floor(ms / 1000));
const playableEvents = (props: PanelProps) => props.data.events.filter(event => event.timeMs <= props.duration);

function Events(props: View) {
  const [filter, setFilter] = createSignal('all');
  const events = createMemo(() => playableEvents(props));
  const kinds = createMemo(() => [...new Set(events().map(event => event.kind))]);
  const selected = () => kinds().find(kind => kind === filter()) ?? 'all';
  const visible = createMemo(() => events().filter(event => selected() === 'all' || event.kind === selected()));
  const title = (event: ReplayEvent) => {
    const label = props.t[event.kind];
    if (event.peak !== undefined) return label + ' · ' + props.format(Number(event.peak.toFixed(2))) + ' m/s²';
    return event.side ? label + ' · ' + props.t[event.side] : label;
  };
  return (
    <Show when={events().length} fallback={<p class="replay-empty">{props.t.noEvents}</p>}>
      <Show when={kinds().length > 1}>
        <SelectField label={props.t.filter} value={selected()} onChange={value => setFilter(value)}
          options={[{ value: 'all', label: props.t.all }, ...kinds().map(value => ({ value, label: props.t[value] }))]} />
      </Show>
      <ol class="replay-events">
        <For each={visible()}>{event =>
          <li class="replay-event" data-tone={event.severity}
            aria-current={props.position >= event.timeMs && props.position < event.timeMs + 1000 ? 'time' : undefined}>
            <Button variant="ghost" class="replay-event__jump" onClick={() => props.seek(event.timeMs, true)}
              title={props.t.jump(title(event), time(event.timeMs))}
              aria-description={event.severity === 'info' ? undefined : props.t[event.severity]}>
              <span class="replay-event__time">{time(event.timeMs)}</span>{' '}
              <span class="replay-event__title cw-section-label">{title(event)}</span>
              <Show when={event.severity !== 'info'}><IconAlert class="cw-icon--sm replay-event__severity" /></Show>
              <IconChevronRight class="cw-icon cw-icon--sm" aria-hidden="true" />
            </Button>
          </li>
        }</For>
      </ol>
    </Show>
  );
}

function Graph(props: View & { field: Field; details?: boolean }) {
  const plot = createMemo(() => series(props.data.samples, props.field, props.duration));
  const current = createMemo(() => reading(props.sample, props.field));
  const round = (value: number) => Number(value.toFixed(props.field === 'speed' ? 0 : 1));
  const display = (value: number) => props.format(round(value)) + ' ' + units[props.field];
  const exact = (value: number) => props.format(Number(value.toFixed(2))) + ' ' + units[props.field];
  const text = () => current() === undefined ? props.t.noReading : display(current()!);
  const name = () => props.t[props.field];
  const step = (event: KeyboardEvent) => {
    const delta = event.key === 'ArrowRight' || event.key === 'ArrowUp' ? 1000
      : event.key === 'ArrowLeft' || event.key === 'ArrowDown' ? -1000 : 0;
    if (!delta) return;
    event.preventDefault();
    props.seek(Math.max(0, Math.min(props.duration, props.position + delta)));
  };
  return <>
    <div class={`replay-graph replay-graph--${props.field === 'distance' ? 'gap' : props.field}`}>
      <div class="replay-graph__head">
        <h3 class="replay-graph__label cw-section-label">{name()}</h3>
        <span class="replay-graph__value cw-supporting-text">{current() !== undefined && props.t.now + ' '}{text()}</span>
      </div>
      <Show when={plot()}>{data =>
        <div class="replay-graph__track">
          <svg class="replay-graph__svg" viewBox="0 0 300 82" preserveAspectRatio="none" role="img"
            aria-label={props.t.range(name(), display(data().min.value), display(data().max.value))}>
            <path class="replay-graph__grid" d="M0 20 H300 M0 41 H300 M0 62 H300" />
            <path class="replay-graph__line" d={data().path} />
            <line class="replay-graph__cursor" x1={data().xAt(props.position)} x2={data().xAt(props.position)} y1="0" y2="82" />
            <Show when={current() !== undefined}>
              <circle class="replay-graph__sample" cx={data().xAt(props.position)} cy={data().yAt(current()!)} r="4" />
            </Show>
          </svg>
          <input type="range" min="0" max={props.duration} step="1" value={props.position} disabled={!props.duration}
            aria-label={props.t.scrub(name())} aria-valuetext={time(props.position) + ' · ' + text()}
            onInput={event => props.seek(event.currentTarget.valueAsNumber)} onKeyDown={step} />
        </div>
      }</Show>
    </div>
    <Show when={props.details && plot()}>{data =>
      <div class="replay-extrema">
        <span class="cw-supporting-text">{props.t.mean} · {exact(data().mean)}</span>
        <For each={['min', 'max'] as const}>{key =>
          <Button size="sm" variant="ghost" onClick={() => props.seek(data()[key].timeMs, true)}>
            {props.t[key]} {exact(data()[key].value)} · {time(data()[key].timeMs)}
          </Button>
        }</For>
      </div>
    }</Show>
  </>;
}

function Row(props: { label: string; value: string }) {
  return <div class="replay-kv__row"><dt>{props.label}</dt><dd>{props.value}</dd></div>;
}

function Forward(props: View) {
  const lead = () => props.sample?.lead;
  const nearest = createMemo(() => statistics(props.data.samples, 'distance', props.duration)?.min);
  return (
    <div class="replay-forward">
      <div class="replay-forward__plot" role="img" aria-label={props.t.sensor}>
        <svg viewBox="0 0 300 150" preserveAspectRatio="xMidYMid meet" aria-hidden="true">
          <path class="replay-forward__arc" d="M40 140 Q150 20 260 140" />
          <path class="replay-forward__arc replay-forward__arc--inner" d="M88 140 Q150 70 212 140" />
          <path class="replay-forward__lane" d="M150 140 V30" />
          <Show when={lead()}>{car =>
            <rect class="replay-forward__lead" x="126" y={Math.max(4, 94 - car().distanceM * 1.5)} width="48" height="28" rx="8" />
          }</Show>
          <rect class="replay-forward__ego" x="128" y="122" width="44" height="14" rx="5" />
        </svg>
      </div>
      <dl class="replay-kv">
        <Row label={props.t.object} value={lead() ? props.t.lead : lead() === null ? props.t.clear : props.t.noReading} />
        <Show when={lead()}>{car => <>
          <Row label={props.t.distance} value={car().distanceM.toFixed(1) + ' m'} />
          <Row label={props.t.relative} value={(car().relSpeedKph > 0 ? '+' : '') + props.format(Number(car().relSpeedKph.toFixed(1))) + ' km/h'} />
          <Show when={car().speedKph !== undefined}>
            <Row label={props.t.leadSpeed} value={props.format(Math.round(car().speedKph!)) + ' km/h'} />
          </Show>
          <Row label={props.t.closing} value={car().relSpeedKph < 0
            ? props.format(Number((-car().distanceM * 3.6 / car().relSpeedKph).toFixed(1))) + ' s' : props.t.notClosing} />
        </>}</Show>
      </dl>
      <Show when={nearest()}>{point =>
        <Button variant="ghost" size="sm" class="replay-forward__nearest" onClick={() => props.seek(point().timeMs, true)}>
          {props.t.nearest} · {time(point().timeMs)}
        </Button>
      }</Show>
    </div>
  );
}

function Details(props: View) {
  const [field, setField] = createSignal<Field>('speed');
  const speed = createMemo(() => statistics(props.data.samples, 'speed', props.duration));
  return (
    <div class="replay-analysis">
      <SelectField label={props.t.field} value={field()} options={fields.map(value => ({ value, label: props.t[value] }))}
        onChange={value => {
          const next = fields.find(item => item === value);
          if (next) setField(next);
        }} />
      <Graph {...props} field={field()} details />
      <dl class="replay-kv">
        <Row label={props.t.length} value={time(props.duration)} />
        <Row label={props.t.samples} value={props.format(props.data.samples.length)} />
        <Show when={speed()}>{stats => <>
          <Row label={props.t.maxSpeed} value={props.format(Math.round(stats().max.value)) + ' km/h'} />
          <Row label={props.t.avgSpeed} value={props.format(Math.round(stats().mean)) + ' km/h'} />
        </>}</Show>
        <Row label={props.t.eventCount} value={props.format(playableEvents(props).length)} />
      </dl>
    </div>
  );
}

export function AnalysisPanel(props: PanelProps) {
  let body!: HTMLDivElement;
  const t = () => panelLabels[props.locale];
  const options = createMemo(() => tabs.map(value => ({ value, label: t()[value] })));
  const format = createMemo(() => new Intl.NumberFormat(props.locale, { maximumFractionDigits: 2 }).format);
  const view = { get t() { return t(); }, get format() { return format(); } };
  return <>
    <SegmentedControl value={props.tab} options={options()} appearance="inset" size="sm" class="replay-side__tabs"
      ariaLabel={t().analysis} onChange={value => {
        const tab = tabs.find(tab => tab === value);
        if (!tab || tab === props.tab) return;
        body.scrollTop = 0;
        props.onTab(tab);
      }} />
    <div ref={body} class="replay-side__body" role="region" tabindex="0" data-tab={props.tab} aria-label={t()[props.tab]}>
      <Show when={props.tab === 'events'}><Events {...props} {...view} /></Show>
      <Show when={props.tab === 'graphs'}>
        <div class="replay-graphs">
          <For each={fields.slice(0, 3)}>{field => <Graph {...props} {...view} field={field} />}</For>
        </div>
      </Show>
      <Show when={props.tab === 'sensors'}><Forward {...props} {...view} /></Show>
      <Show when={props.tab === 'advanced'}><Details {...props} {...view} /></Show>
    </div>
  </>;
}
