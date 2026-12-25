import { createEffect, createSignal } from 'solid-js';
import { STAGE_CONTROLS_IDLE_MS } from '@/shared/lib/stage-controls';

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

export function replayClock(startEpoch: number, seconds: number) {
  return new Date((startEpoch + seconds) * 1000).toTimeString().slice(0, 8);
}

/** Only expanded, playing video can hide its controls. */
export function createPlaybackVisibility(canHide: () => boolean) {
  const [quiet, setQuiet] = createSignal(false);
  let idle: number | undefined;
  const clear = () => window.clearTimeout(idle);
  const reveal = () => {
    clear();
    setQuiet(false);
    if (canHide()) idle = window.setTimeout(() => setQuiet(true), STAGE_CONTROLS_IDLE_MS);
  };
  createEffect(canHide, () => {
    reveal();
    return clear;
  });
  return { quiet, reveal };
}
