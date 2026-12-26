import { Show, createMemo, createSignal } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconInsights, SelectField } from '@carrot/ui';

export interface InsightPoint {
  timeMs: number;
  value: number;
}

type Label = 'driveInsightsTitle' | 'driveInsightsNoData' | 'liveChart' | 'liveWindow'
  | 'liveChartRange' | 'liveChartSample' | 'liveHistory' | 'liveMotion';

interface PanelProps<T extends string> {
  text: (key: Label) => string;
  format: (value: number) => string;
  channels: readonly { value: T; label: string; unit: string }[];
  series: (channel: T) => readonly InsightPoint[];
  metrics: (seconds: number) => JSX.Element;
}

const chart = { width: 300, height: 92, pad: 6 };
const grid = [1, 2, 3].map(n => `M0 ${chart.height * n / 4} H${chart.width}`).join(' ');

function plot(series: readonly InsightPoint[], seconds: number) {
  const latest = series.at(-1);
  if (!latest) return;
  const samples = series.filter(point => latest.timeMs - point.timeMs <= seconds * 1000);
  const values = samples.map(point => point.value);
  const min = Math.min(...values);
  const max = Math.max(...values);
  const { width, height, pad } = chart;
  const age = (point: InsightPoint) => (latest.timeMs - point.timeMs) / 1000;
  const x = (point: InsightPoint) => pad + (1 - age(point) / seconds) * (width - pad * 2);
  const y = (point: InsightPoint) => min === max ? height / 2
    : height - pad - (point.value - min) / (max - min) * (height - pad * 2);
  const points = samples.map(point => `${x(point).toFixed(1)},${y(point).toFixed(1)}`).join(' ');
  return { samples, min, max, age, x, y, points };
}

export function InsightMetric(props: { channel: string; label: string; reading: string; unit: string }) {
  return (
    <div class="drive-insights__metric" data-channel={props.channel}>
      <span class="drive-insights__metric-label">{props.label}</span>
      <strong class="drive-insights__metric-value">
        {props.reading}<span class="drive-insights__metric-unit"> {props.unit}</span>
      </strong>
    </div>
  );
}

export function InsightsPanel<T extends string>(props: PanelProps<T>) {
  const [selected, setSelected] = createSignal<string>(props.channels[0].value);
  const [seconds, setSeconds] = createSignal(30);
  const channel = createMemo(() => props.channels.find(item => item.value === selected()) ?? props.channels[0]);
  const view = createMemo(() => plot(props.series(channel().value), seconds()));
  const history = (n: number) => props.text('liveHistory').replace('{seconds}', String(n));
  const reading = (value: number) => props.format(value) + ' ' + channel().unit;

  return (
    <section class="drive-pane drive-insights" aria-label={props.text('driveInsightsTitle')}>
      <header class="drive-insights__head">
        <span class="drive-insights__title">
          <IconInsights class="cw-icon cw-icon--sm" />
          {props.text('driveInsightsTitle')}
        </span>
        <Show when={view()}>
          <span class="drive-pane__status">
            <span class="drive-pane__status-mark" aria-hidden="true" />
            {history(seconds())}
          </span>
        </Show>
      </header>
      <div class="drive-insights__metrics">{props.metrics(seconds())}</div>
      <div class="drive-insights__chart">
        <div class="live-chart-options">
          <SelectField class="live-chart-signal" label={props.text('liveChart')} value={selected()}
            options={props.channels} onChange={setSelected} />
          <SelectField class="live-chart-window" label={props.text('liveWindow')} value={String(seconds())}
            options={[15, 30, 60].map(n => ({ value: String(n), label: history(n) }))}
            onChange={value => setSeconds(Number(value))} />
        </div>
        <Show when={view()} fallback={<span class="drive-insights__empty">{props.text('driveInsightsNoData')}</span>}>
          {data => {
            // Scrub actual observations only. The plot keeps the time before the first observation blank.
            const [offset, setOffset] = createSignal(() => {
              selected();
              seconds();
              return 0;
            });
            const last = () => data().samples.length - 1;
            const index = () => Math.max(0, last() - offset());
            const point = () => data().samples[index()];
            const description = () => props.text('liveChartSample')
              .replace('{seconds}', props.format(data().age(point()))) + ' · ' + reading(point().value);
            const range = () => props.text('liveChartRange')
              .replace('{min}', reading(data().min)).replace('{max}', reading(data().max));
            return (
              <>
                <strong>{description()}</strong>
                <svg class="drive-insights__svg" viewBox={`0 0 ${chart.width} ${chart.height}`} preserveAspectRatio="none" aria-hidden="true">
                  <path class="drive-insights__grid" d={grid} />
                  <polyline class="drive-insights__line drive-insights__line--speed" points={data().points} />
                  <line x1={data().x(point())} x2={data().x(point())} y1="0" y2={chart.height}
                    stroke="var(--cw-drive-workspace-insights-line-steer)" />
                  <rect x={data().x(point()) - 2} y={data().y(point()) - 2} width="4" height="4"
                    fill="var(--cw-drive-workspace-insights-line-speed)" />
                </svg>
                <input type="range" class="live-chart-scrub" min="0" max={last()} step="1" disabled={!last()}
                  value={index()} aria-label={props.text('liveMotion')} aria-valuetext={description()}
                  onInput={event => setOffset(last() - event.currentTarget.valueAsNumber)} />
                <span class="drive-insights__legend">{range()}</span>
              </>
            );
          }}
        </Show>
      </div>
    </section>
  );
}
