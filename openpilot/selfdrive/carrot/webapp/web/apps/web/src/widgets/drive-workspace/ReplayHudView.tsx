import { createEffect, createMemo, createSignal, onSettled } from 'solid-js';
// @ts-expect-error The original HUD widgets are plain JS.
import { createReplayOverlay } from './legacy/hud/replay.js';
import './replay-hud.css';

interface ReplayHudViewProps {
  telemetry: {
    speedKph?: number;
    setSpeedKph?: number;
    speedLimitKph?: number;
    gear?: string;
    followingGapLevel?: number;
    isMetric?: boolean;
  };
  locale: string;
  labels: { hud: string; set: string; limit: string; gear: string; gap: string };
  fontUrl?: string;
  clock?: string;
  video?: HTMLVideoElement;
  class?: string;
}

interface ReplayOverlay {
  root: HTMLElement;
  update(sample: {
    speed: number;
    setSpeed?: number;
    speedLimit?: number;
    gap?: number;
    gear?: string;
    clock?: string;
  }): void;
  destroy(): void;
}

/** Intersect the painted video with the space left by the player's controls. */
function observePicture(host: HTMLElement, root: HTMLElement, video: HTMLVideoElement) {
  // Hide the previous frame's readings while the next frame is being selected.
  // Keep the host measurable so the observer can position it before revealing.
  const suspend = () => { host.style.visibility = 'hidden'; };
  const sync = () => {
    if (video.seeking || !video.videoWidth || !video.videoHeight) return suspend();
    const bounds = host.getBoundingClientRect();
    const box = video.getBoundingClientRect();
    const scale = Math.min(box.width / video.videoWidth, box.height / video.videoHeight);
    const width = video.videoWidth * scale;
    const height = video.videoHeight * scale;
    const x = box.left + (box.width - width) / 2;
    const y = box.top + (box.height - height) / 2;
    const left = Math.max(x, bounds.left);
    const top = Math.max(y, bounds.top);
    const right = Math.min(x + width, bounds.right);
    const bottom = Math.min(y + height, bounds.bottom);
    if (right <= left || bottom <= top) return suspend();
    root.style.setProperty('--carrot-viewport-left', `${left - bounds.left}px`);
    root.style.setProperty('--carrot-viewport-top', `${top - bounds.top}px`);
    root.style.setProperty('--carrot-viewport-width', `${right - left}px`);
    root.style.setProperty('--carrot-viewport-height', `${bottom - top}px`);
    host.style.removeProperty('visibility');
  };
  // Metadata, video resize and host observation can fire in the same frame.
  let frame: number | undefined;
  const schedule = () => {
    frame ??= requestAnimationFrame(() => {
      frame = undefined;
      sync();
    });
  };
  // The HUD root is absolutely positioned, so sizing it cannot resize either
  // observed box. Align before paint on fullscreen and orientation changes.
  const observer = new ResizeObserver(sync);
  observer.observe(video);
  observer.observe(host);
  video.addEventListener('seeking', suspend);
  video.addEventListener('emptied', suspend);
  video.addEventListener('seeked', schedule);
  video.addEventListener('resize', schedule);
  video.addEventListener('loadedmetadata', schedule);
  suspend();
  schedule();
  return () => {
    if (frame !== undefined) cancelAnimationFrame(frame);
    observer.disconnect();
    video.removeEventListener('seeking', suspend);
    video.removeEventListener('emptied', suspend);
    video.removeEventListener('seeked', schedule);
    video.removeEventListener('resize', schedule);
    video.removeEventListener('loadedmetadata', schedule);
  };
}

export function ReplayHudView(props: ReplayHudViewProps) {
  let host!: HTMLDivElement;
  const [overlay, setOverlay] = createSignal<ReplayOverlay | null>(null);
  const metric = createMemo(() => props.telemetry.isMetric !== false);
  const speedFormat = createMemo(() => new Intl.NumberFormat(props.locale, {
    style: 'unit',
    unit: metric() ? 'kilometer-per-hour' : 'mile-per-hour',
    maximumFractionDigits: 0,
  }));
  const data = createMemo(() => {
    const { speedKph, setSpeedKph, speedLimitKph, followingGapLevel, gear } = props.telemetry;
    if (speedKph === undefined || !Number.isFinite(speedKph) || speedKph < 0) return;
    const positive = (n?: number): n is number => n !== undefined && Number.isFinite(n) && n > 0;
    const units = (kph: number) => Math.round(metric() ? kph : kph * 0.621371);
    const speed = units(speedKph);
    return {
      speed,
      setSpeed: positive(setSpeedKph) ? units(setSpeedKph) : undefined,
      speedLimit: speed > 0 && positive(speedLimitKph) ? units(speedLimitKph) : undefined,
      gap: positive(followingGapLevel) ? Math.round(followingGapLevel) : undefined,
      gear: gear?.trim().toUpperCase().slice(0, 2),
      clock: props.clock,
    };
  });
  const description = () => {
    const sample = data();
    const labels = props.labels;
    if (!sample) return labels.hud;
    const format = speedFormat();
    return [
      labels.hud,
      sample.clock,
      format.format(sample.speed),
      sample.setSpeed && `${labels.set} ${format.format(sample.setSpeed)}`,
      sample.speedLimit && `${labels.limit} ${format.format(sample.speedLimit)}`,
      sample.gap && `${labels.gap} ${sample.gap}`,
      sample.gear && `${labels.gear} ${sample.gear}`,
    ].filter(Boolean).join(', ');
  };

  onSettled(() => {
    const hud = createReplayOverlay(host, props.fontUrl) as ReplayOverlay;
    const disconnect = props.video && observePicture(host, hud.root, props.video);
    setOverlay(hud);
    return () => {
      disconnect?.();
      hud.destroy();
    };
  });

  createEffect(
    () => ({ hud: overlay(), sample: data() }),
    ({ hud, sample }) => { if (sample) hud?.update(sample); },
  );

  return (
    <div
      ref={host}
      class={`replay-hud${props.class ? ' ' + props.class : ''}`}
      hidden={!data()}
      role="img"
      aria-label={description()}
    />
  );
}
