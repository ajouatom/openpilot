import { createMemo } from 'solid-js';
import { SegmentedControl } from '@carrot/ui';
import type { ReplaySegment } from '@/entities/drive-replay';
import { isReplayTab, setReplayTab, webSettings, type ReplayTab } from '@/entities/web-settings';
import { t, type MessageKey } from '@/shared/i18n';
import { ReplayInsightsPanel, type ReplaySeek } from './ReplayInsightsPanel';
import '../replay.css';

const TAB_OPTIONS: readonly { value: ReplayTab; labelKey: MessageKey }[] = [
  { value: 'events', labelKey: 'replayTabEvents' },
  { value: 'graphs', labelKey: 'replayTabGraphs' },
  { value: 'sensors', labelKey: 'replayTabForward' },
  { value: 'advanced', labelKey: 'replayTabAnalysis' },
];

export function ReplayAnalysis(props: {
  segment: ReplaySegment;
  timeSec: number;
  onSeek: ReplaySeek;
  embedded?: boolean;
}) {
  const tabOptions = createMemo(() => TAB_OPTIONS.map((option) => ({
    value: option.value,
    label: t(props.embedded && option.value === 'advanced' ? 'logsSegmentDetails' : option.labelKey),
  })));
  return (
    <aside class="replay-side" aria-label={t('driveReplayInsights')}>
      <SegmentedControl
        value={webSettings().replayTab}
        options={tabOptions()}
        onChange={(value) => {
          if (isReplayTab(value)) setReplayTab(value);
        }}
        ariaLabel={t('driveReplayInsights')}
        size="sm"
        appearance="inset"
        class="replay-side__tabs"
      />
      <div class="replay-side__body" role="region" tabindex="0"
        aria-label={tabOptions().find((item) => item.value === webSettings().replayTab)?.label}>
        <ReplayInsightsPanel
          segment={props.segment}
          activeTab={webSettings().replayTab}
          timeSec={props.timeSec}
          onSeek={props.onSeek}
        />
      </div>
    </aside>
  );
}
