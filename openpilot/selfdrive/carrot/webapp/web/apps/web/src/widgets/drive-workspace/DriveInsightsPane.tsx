import { Show } from 'solid-js';
import type { DriveInsightsSnapshot } from '@/entities/drive-state';
import { formatNumber, t } from '@/shared/i18n';
import { DriveEmptyState } from './DriveEmptyState';
import { InsightMetric, InsightsPanel } from './insights';

export interface DriveInsightsPaneProps {
  insights: DriveInsightsSnapshot | null;
}

export function DriveInsightsPane(props: DriveInsightsPaneProps) {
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
        const average = (seconds: number) => {
          const speeds = insights().speedSeries.slice(-seconds);
          if (!speeds.length) return insights().avgSpeedKph;
          return Math.round(10 * speeds.reduce((sum, speed) => sum + speed, 0) / speeds.length) / 10;
        };
        return (
          <InsightsPanel text={t} format={formatNumber}
            channels={[
              { value: 'speedSeries', label: t('liveSpeed'), unit: t('driveSpeedUnit') },
              { value: 'steerSeries', label: t('liveSteering'), unit: '°' },
              { value: 'gapSeries', label: t('driveInsightsGap'), unit: 's' },
              { value: 'accelerationSeries', label: t('liveAcceleration'), unit: 'm/s²' },
            ] as const}
            series={channel => insights()[channel].map((value, index) => ({ timeMs: index * 1000, value }))}
            metrics={seconds => (
              <>
                <InsightMetric channel="speedSeries" label={t('driveInsightsAvgSpeed')}
                  reading={formatNumber(average(seconds))} unit={t('driveSpeedUnit')} />
                <InsightMetric channel="gapSeries" label={t('driveInsightsGap')}
                  reading={insights().gapSec.toFixed(1)} unit="s" />
                <InsightMetric channel="steerSeries" label={t('liveSteering')}
                  reading={formatNumber(insights().steeringAngleDeg)} unit="°" />
              </>
            )} />
        );
      }}
    </Show>
  );
}
