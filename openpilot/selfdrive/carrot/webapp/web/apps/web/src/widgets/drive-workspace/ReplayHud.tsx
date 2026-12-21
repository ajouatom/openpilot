import { createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import type { DriveTelemetry } from '@/entities/drive-state';
import { locale, t } from '@/shared/i18n';
import { buildLegacyHudPayload, type LegacyHudOverlay } from './drive-vision';
// @ts-expect-error Unmodified Carrot Web HUD renderer has no TypeScript declarations.
import { createHudOverlay } from './legacy/hud/index.js';
import './replay-hud.css';

export interface ReplayHudProps {
  telemetry: DriveTelemetry;
  /** Recording time (HH:mm:ss). Never substitute the viewer's local clock. */
  clock?: string;
  /** Centered, object-fit: contain video in the same viewport. */
  video?: HTMLVideoElement;
  class?: string;
}

interface ReplayOverlay extends LegacyHudOverlay {
  root: HTMLElement;
  stopClock(): void;
}

/** Intersect the painted video with the space left by the player's controls. */
function observePicture(host: HTMLElement, root: HTMLElement, video: HTMLVideoElement) {
  const sync = () => {
    if (!video.videoWidth || !video.videoHeight) return;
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
    root.style.setProperty('--carrot-viewport-left', `${left - bounds.left}px`);
    root.style.setProperty('--carrot-viewport-top', `${top - bounds.top}px`);
    root.style.setProperty('--carrot-viewport-width', `${Math.max(0, right - left)}px`);
    root.style.setProperty('--carrot-viewport-height', `${Math.max(0, bottom - top)}px`);
  };
  // Metadata, video resize and host observation can fire in the same frame.
  let frame: number | undefined;
  const schedule = () => {
    frame ??= requestAnimationFrame(() => {
      frame = undefined;
      sync();
    });
  };
  const observer = new ResizeObserver(schedule);
  observer.observe(video);
  observer.observe(host);
  video.addEventListener('resize', schedule);
  video.addEventListener('loadedmetadata', schedule);
  schedule();
  return () => {
    if (frame !== undefined) cancelAnimationFrame(frame);
    observer.disconnect();
    video.removeEventListener('resize', schedule);
    video.removeEventListener('loadedmetadata', schedule);
  };
}

export function ReplayHud(props: ReplayHudProps) {
  let host!: HTMLDivElement;
  const [overlay, setOverlay] = createSignal<ReplayOverlay | null>(null);
  const validSpeed = () => Number.isFinite(props.telemetry.speedKph) && props.telemetry.speedKph >= 0;
  const metric = createMemo(() => props.telemetry.isMetric !== false);
  const speedFormat = createMemo(() => new Intl.NumberFormat(locale(), {
    style: 'unit',
    unit: metric() ? 'kilometer-per-hour' : 'mile-per-hour',
    maximumFractionDigits: 0,
  }));
  const description = () => {
    const sample = props.telemetry;
    const speed = (kph: number) => speedFormat().format(metric() ? kph : kph * 0.621371);
    return [
      t('driveHudLabel'),
      props.clock,
      validSpeed() && speed(sample.speedKph),
      sample.setSpeedKph > 0 && `${t('driveSetSpeed')} ${speed(sample.setSpeedKph)}`,
      sample.speedKph > 0 && sample.speedLimitKph > 0 && `${t('driveSpeedLimit')} ${speed(sample.speedLimitKph)}`,
      sample.gear && `${t('driveGear')} ${sample.gear}`,
    ].filter(Boolean).join(', ');
  };

  onSettled(() => {
    // Use the original factory directly. installCarrotHudOverlay is a window
    // singleton and could otherwise attach to, or destroy, the live Drive HUD.
    const hud = createHudOverlay(host.ownerDocument) as ReplayOverlay;
    const root = hud.root;
    // The replay stream has no LFA, network, gauge, temperature, TPMS or
    // turn-signal samples. Some original widgets show defaults when absent.
    for (const node of root.querySelectorAll(
      '.chud-lfa, .chud-wifi, .chud-zone--tr, .chud-zone--br, .chud-zone--tc, .chud-corner--bl',
    )) node.setAttribute('hidden', '');
    root.style.setProperty('--chud-devtemp-height', '0px');
    host.appendChild(root);
    const disconnect = props.video && observePicture(host, root, props.video);
    hud.startLayout?.(globalThis);
    hud.activate();
    hud.stopClock();
    setOverlay(hud);
    return () => {
      disconnect?.();
      hud.destroy();
    };
  });

  createEffect(
    () => ({ hud: overlay(), telemetry: props.telemetry, clock: props.clock, valid: validSpeed() }),
    ({ hud, telemetry, clock, valid }) => {
      if (!hud || !valid) return;
      hud.root.querySelector('.chud-row')?.toggleAttribute('hidden', !clock);
      hud.update({ ...buildLegacyHudPayload(telemetry), clock });
    },
  );

  return (
    <div
      ref={host}
      class={`replay-hud${props.class ? ' ' + props.class : ''}`}
      hidden={!validSpeed()}
      role="img"
      aria-label={description()}
    />
  );
}
