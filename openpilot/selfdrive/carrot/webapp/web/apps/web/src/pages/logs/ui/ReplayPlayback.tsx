import { createSignal } from 'solid-js';
import { Button } from '@carrot/ui';
import { t } from '@/shared/i18n';

const RATES = [1, 2, 4] as const;

/** Both the simulated timeline and HTML video keep their rate across segments. */
export function createPlaybackRate(onChange?: (rate: number) => void) {
  const [index, setIndex] = createSignal(0);
  const value = () => RATES[index()];
  const cycle = () => {
    const next = (index() + 1) % RATES.length;
    setIndex(next);
    onChange?.(RATES[next]);
  };
  return { value, cycle };
}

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

export function replayClock(startEpoch: number, seconds: number) {
  return new Date((startEpoch + seconds) * 1000).toTimeString().slice(0, 8);
}
