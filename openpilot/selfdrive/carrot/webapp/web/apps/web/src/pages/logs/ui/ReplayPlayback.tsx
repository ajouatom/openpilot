import { createPlaybackRate } from '@/entities/logs/presentation';
export { createPlaybackRate, replayClock } from '@/entities/logs/presentation';
import { Button } from '@carrot/ui';
import { t } from '@/shared/i18n';

export function PlaybackRateButton(props: {
  rate: ReturnType<typeof createPlaybackRate>;
  class: string;
  variant: 'secondary' | 'ghost';
}) {
  const label = () => t('driveReplaySpeedValue', { speed: props.rate.value() });
  return (
    <Button size="sm" variant={props.variant} class={props.class}
      aria-label={`${t('driveReplaySpeed')} ${label()}`} onClick={props.rate.cycle}>
      {label()}
    </Button>
  );
}
