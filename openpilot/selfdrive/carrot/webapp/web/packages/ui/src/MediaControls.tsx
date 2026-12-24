import { Show, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconButton } from './IconButton';
import { IconPause, IconPlay } from './icons';

export interface MediaControlsProps {
  label: string;
  playLabel: string;
  pauseLabel: string;
  seekLabel: string;
  valueText: string;
  playing: boolean;
  currentTime: number;
  duration: number;
  onTogglePlay: () => void;
  onSeek: (seconds: number) => void;
  onSeekingChange?: (seeking: boolean) => void;
  seekRef?: (input: HTMLInputElement) => void;
  step?: number;
  disabled?: boolean;
  previous?: JSX.Element;
  next?: JSX.Element;
  actions?: JSX.Element;
  /** Optional consumer block class. Its element classes mirror the public parts. */
  class?: string;
}

function clock(seconds: number) {
  const whole = Math.floor(seconds);
  return `${Math.floor(whole / 60)}:${String(whole % 60).padStart(2, '0')}`;
}

/** Controlled transport. The caller owns the playback clock and all media I/O. */
export function MediaControls(props: MediaControlsProps) {
  const duration = () => Number.isFinite(props.duration) ? Math.max(0, props.duration) : 0;
  const position = () => Number.isFinite(props.currentTime)
    ? Math.max(0, Math.min(props.currentTime, duration()))
    : 0;
  const step = () => props.step && Number.isFinite(props.step) && props.step > 0 ? props.step : 1;
  const classes = (part = '') => {
    const suffix = part ? `__${part}` : '';
    return ['cw-media-controls', ...(props.class?.split(/\s+/) ?? [])]
      .filter(Boolean).map((name) => name + suffix).join(' ');
  };

  let drag: AbortController | undefined;
  const startSeek = (event: PointerEvent) => {
    if (!props.onSeekingChange || event.button !== 0 || !event.isPrimary || drag) return;
    // Native range inputs can release outside the track.
    const pointer = event.pointerId;
    const finish = (end: PointerEvent | FocusEvent) => {
      if ('pointerId' in end && end.pointerId !== pointer) return;
      drag?.abort();
      drag = undefined;
      props.onSeekingChange?.(false);
    };
    drag = new AbortController();
    const options = { signal: drag.signal, capture: true };
    window.addEventListener('pointerup', finish, options);
    window.addEventListener('pointercancel', finish, options);
    window.addEventListener('blur', finish, { signal: drag.signal });
    props.onSeekingChange(true);
  };

  // A normal release may resume playback. Disposal must only detach listeners.
  onSettled(() => () => drag?.abort());

  return (
    <div class={classes()} role="group" aria-label={props.label}>
      <input
        ref={(input: HTMLInputElement) => { props.seekRef?.(input); }}
        class={classes('progress')}
        type="range"
        min={0}
        max={duration()}
        step={step()}
        value={position()}
        disabled={props.disabled || duration() <= 0}
        aria-label={props.seekLabel}
        aria-valuetext={props.valueText}
        style={{ '--_media-progress': `${duration() ? position() / duration() * 100 : 0}%` }}
        onPointerDown={startSeek}
        onInput={(event) => props.onSeek(event.currentTarget.valueAsNumber)}
      />
      <span class={classes('time')}>
        <strong>{clock(position())}</strong> / {clock(duration())}
      </span>
      <div class={classes('row')}>
        {props.previous}
        <IconButton
          class={classes('play')}
          label={props.playing ? props.pauseLabel : props.playLabel}
          disabled={props.disabled}
          onClick={() => props.onTogglePlay()}
        >
          <Show when={props.playing} fallback={<IconPlay class="cw-icon" />}>
            <IconPause class="cw-icon" />
          </Show>
        </IconButton>
        {props.next}
        {props.actions}
      </div>
    </div>
  );
}

export const mediaControlsMeta = {
  name: 'MediaControls',
  status: 'alpha',
  summary: '영상과 리플레이의 재생·일시정지, 시간 탐색, 현재 위치와 전체 길이 표시.',
  tokens: ['media.panel.*', 'media.time.*', 'media.seek.*', 'media.play.*', 'media.focus', 'media.fade.*'],
} as const;
