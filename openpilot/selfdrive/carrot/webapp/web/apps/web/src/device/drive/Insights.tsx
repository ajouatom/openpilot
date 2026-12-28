import { Show, createMemo } from 'solid-js';
import type { StateSample } from '@carrot/protocol';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { InsightMetric, InsightsPanel, type InsightPoint } from '@/widgets/drive-workspace/insights';
import { DriveBlank } from '@/widgets/drive-workspace/tools';
import { advanceHistory, type History } from './history';
import { driveLabels } from './labels';
import './insights.css';

export function Insights(props: { locale: Locale; sample?: StateSample; radar?: StateSample }) {
  const copy = () => driveLayoutCopy[props.locale];
  const labels = () => driveLabels[props.locale];
  const format = createMemo(() => new Intl.NumberFormat(props.locale, { maximumFractionDigits: 2 }).format);
  const history = createMemo<History | undefined>(previous => advanceHistory(previous, props.sample, props.radar));
  const connected = createMemo(() => !!history());
  const channels = createMemo(() => [
    { value: 'speedSeries', label: copy().liveSpeed, unit: copy().driveSpeedUnit },
    { value: 'steerSeries', label: copy().liveSteering, unit: '°' },
    { value: 'gapSeries', label: labels().gap, unit: 's' },
    { value: 'accelerationSeries', label: copy().liveAcceleration, unit: 'm/s²' },
  ] as const);
  const average = (seconds: number) => {
    const latest = history()?.speedSeries.at(-1);
    if (!latest) return;
    const speeds = history()!.speedSeries.filter(point => latest.timeMs - point.timeMs <= seconds * 1000);
    return { value: Math.round(10 * speeds.reduce((sum, point) => sum + point.value, 0) / speeds.length) / 10 };
  };
  const reading = (point?: Pick<InsightPoint, 'value'>) => point ? format()(point.value) : '-';

  return (
    <Show when={connected()} fallback={
      <section class="drive-pane drive-insights drive-pane--empty" aria-label={copy().driveInsightsTitle}>
        <DriveBlank variant="pane" name={copy().driveInsightsTitle} state={labels().disconnected}
          hint={copy().driveInsightsNoData} />
      </section>
    }>
      <InsightsPanel text={key => copy()[key]} format={format()} channels={channels()}
        series={channel => history()?.[channel] ?? []}
        metrics={seconds => (
          <>
            <InsightMetric channel="speedSeries" label={labels().averageSpeed}
              reading={reading(average(seconds))} unit={copy().driveSpeedUnit} />
            <InsightMetric channel="gapSeries" label={labels().gap}
              reading={history()?.gapSeries.at(-1)?.value.toFixed(1) ?? '-'} unit="s" />
            <InsightMetric channel="steerSeries" label={copy().liveSteering}
              reading={reading(history()?.steerSeries.at(-1))} unit="°" />
          </>
        )} />
    </Show>
  );
}
