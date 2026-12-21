import { Show, createMemo, createSignal } from 'solid-js';
import { IconInsights, SelectField } from '@carrot/ui';
import type { DriveInsightsSnapshot } from '@/entities/drive-state';
import { formatNumber, t, type MessageKey } from '@/shared/i18n';
import { DriveEmptyState } from './DriveEmptyState';

export interface DriveInsightsPaneProps {
  insights: DriveInsightsSnapshot | null;
}

const chart = { width: 300, height: 92, pad: 6 };
const chartX = (fraction: number) => chart.pad + fraction * (chart.width - chart.pad * 2);

function seriesPoints(values: readonly number[]): string {
  const { height, pad } = chart;
  if (!values.length) return '';
  const min = Math.min(...values);
  const max = Math.max(...values);
  const span = max - min || 1;
  return values
    .map((value, index) => {
      const x = chartX(index / Math.max(1, values.length - 1));
      const y = height - pad - ((value - min) / span) * (height - pad * 2);
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
}

const channels = {
  speedSeries: 'liveSpeed', steerSeries: 'liveSteering',
  gapSeries: 'driveInsightsGap', accelerationSeries: 'liveAcceleration',
} as const satisfies Record<string, MessageKey>;
type Channel = keyof typeof channels;

export function DriveInsightsPane(props: DriveInsightsPaneProps) {
  const [channel, setChannel] = createSignal<Channel>('speedSeries');
  const [seconds, setSeconds] = createSignal(30);
  const [offset, setOffset] = createSignal(0);
  const unit = () => ({ speedSeries: t('driveSpeedUnit'), steerSeries: '°', gapSeries: 's', accelerationSeries: 'm/s²' })[channel()];
  return (
    <Show
      when={props.insights}
      fallback={
        <section class="drive-pane drive-insights drive-pane--empty" aria-label={t('driveInsightsTitle')}>
          <DriveEmptyState
            variant="pane"
            name={t('driveInsightsTitle')}
            state={t('driveDisconnected')}
            hint={t('driveInsightsNoData')}
          />
        </section>
      }
    >
      {(insights) => {
        const values = createMemo(() => insights()[channel()].slice(-(seconds() + 1)));
        const points = createMemo(() => seriesPoints(values()));
        const markerX = () => chartX(1 - offset() / seconds());
        const average = () => {
          const speeds = insights().speedSeries.slice(-seconds());
          if (!speeds.length) return insights().avgSpeedKph;
          return Math.round(10 * speeds.reduce((sum, speed) => sum + speed, 0) / speeds.length) / 10;
        };
        const reading = () => formatNumber(values()[seconds() - offset()]) + ' ' + unit();
        const description = () => t('liveChartSample', { seconds: offset() }) + ' · ' + reading();
        const range = () => t('liveChartRange', {
          min: formatNumber(Math.min(...values())) + ' ' + unit(),
          max: formatNumber(Math.max(...values())) + ' ' + unit(),
        });

        return (
          <section class="drive-pane drive-insights" aria-label={t('driveInsightsTitle')}>
            <header class="drive-insights__head">
              <span class="drive-insights__title">
                <IconInsights class="cw-icon cw-icon--sm" />
                {t('driveInsightsTitle')}
              </span>
              <span class="drive-pane__status">
                <span class="drive-pane__status-mark" aria-hidden="true" />
                {t('liveHistory', { seconds: seconds() })}
              </span>
            </header>

            <div class="drive-insights__metrics">
              <div class="drive-insights__metric">
                <span class="drive-insights__metric-label">{t('driveInsightsAvgSpeed')}</span>
                <strong class="drive-insights__metric-value">
                  {formatNumber(average())}
                  <span class="drive-insights__metric-unit"> {t('driveSpeedUnit')}</span>
                </strong>
              </div>
              <div class="drive-insights__metric">
                <span class="drive-insights__metric-label">{t('driveInsightsGap')}</span>
                <strong class="drive-insights__metric-value">
                  {insights().gapSec.toFixed(1)}
                  <span class="drive-insights__metric-unit"> s</span>
                </strong>
              </div>
              <div class="drive-insights__metric">
                <span class="drive-insights__metric-label">{t('liveSteering')}</span>
                <strong class="drive-insights__metric-value">
                  {insights().steeringAngleDeg}
                  <span class="drive-insights__metric-unit">°</span>
                </strong>
              </div>
            </div>

            <div class="drive-insights__chart">
              <div class="live-chart-options">
                <SelectField class="live-chart-signal" label={t('liveChart')} value={channel()}
                  options={Object.entries(channels).map(([value, label]) => ({ value, label: t(label) }))}
                  onChange={(value) => setChannel(value as Channel)} />
                <SelectField class="live-chart-window" label={t('liveWindow')} value={String(seconds())}
                  options={[15, 30, 60].map((n) => ({ value: String(n), label: t('liveHistory', { seconds: n }) }))}
                  onChange={(value) => { setSeconds(Number(value)); setOffset(0); }} />
              </div>
              <strong>{description()}</strong>
              <svg class="drive-insights__svg" viewBox={`0 0 ${chart.width} ${chart.height}`} preserveAspectRatio="none" aria-hidden="true">
                <path class="drive-insights__grid" d={[1, 2, 3].map(n => `M0 ${chart.height * n / 4} H${chart.width}`).join(' ')} />
                <polyline class="drive-insights__line drive-insights__line--speed" points={points()} />
                <line x1={markerX()} x2={markerX()} y1="0" y2={chart.height}
                  stroke="var(--cw-drive-workspace-insights-line-steer)" />
              </svg>
              <input type="range" class="live-chart-scrub" min="0" max={seconds()} step="1"
                value={seconds() - offset()} aria-label={t('liveMotion')} aria-valuetext={description()}
                onInput={(event) => setOffset(seconds() - event.currentTarget.valueAsNumber)} />
              <span class="drive-insights__legend">{range()}</span>
            </div>
          </section>
        );
      }}
    </Show>
  );
}
