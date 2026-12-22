import { For, Show, createMemo } from 'solid-js';
import type { StateSample } from '@carrot/protocol';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import type { Locale } from '@/shared/lib/shell-copy';
import { InsightMetric, InsightsPanel } from '@/widgets/drive-workspace/insights';
import { advanceHistory, type History } from './history';
import './insights.css';

export function Insights(props: { locale: Locale; sample?: StateSample }) {
  const copy = () => driveLayoutCopy[props.locale];
  const format = createMemo(() => new Intl.NumberFormat(props.locale, { maximumFractionDigits: 2 }).format);
  const history = createMemo<History | undefined>(previous => advanceHistory(previous, props.sample));
  const channels = createMemo(() => [
    { value: 'speedSeries', label: copy().liveSpeed, unit: copy().driveSpeedUnit },
    { value: 'steerSeries', label: copy().liveSteering, unit: '°' },
    { value: 'accelerationSeries', label: copy().liveAcceleration, unit: 'm/s²' },
  ] as const);

  return (
    <InsightsPanel text={key => copy()[key]} format={format()} channels={channels()}
      series={channel => history()?.[channel] ?? []}
      metrics={() => (
        <For each={channels()}>
          {channel => (
            <Show when={history()?.[channel.value].at(-1)}>
              {point => (
                <InsightMetric channel={channel.value} label={channel.label}
                  reading={format()(point().value)} unit={channel.unit} />
              )}
            </Show>
          )}
        </For>
      )} />
  );
}
