import { Show } from 'solid-js';
import type { DriveTelemetry } from '@/entities/drive-state';
import type { DisplayMode } from '@/entities/web-settings';
import { t } from '@/shared/i18n';

export interface DriveSceneProps {
  telemetry: DriveTelemetry;
  displayMode: DisplayMode;
}

/** Shared road illustration for replay and recordings without a decoded frame. */
export function DriveRoad() {
  return (
    <svg
      class="drive-scene__svg"
      viewBox="0 0 1600 900"
      preserveAspectRatio="xMidYMid slice"
    >
      <rect class="drive-scene__sky" x="0" y="0" width="1600" height="900" />
      <path class="drive-scene__road" d="M520 900 L1040 900 L826 420 L774 420 Z" />
      <path class="drive-scene__road-edge" d="M532 900 L770 428" />
      <path class="drive-scene__road-edge" d="M1068 900 L830 428" />
      <path class="drive-scene__lane" d="M624 900 L782 432" />
      <path class="drive-scene__lane" d="M712 900 L791 432" />
      <path class="drive-scene__lane" d="M888 900 L809 432" />
      <path class="drive-scene__lane" d="M976 900 L818 432" />
      <path
        class="drive-scene__path-halo"
        d="M802 900 C 792 760, 795 588, 801 432"
      />
      <path
        class="drive-scene__path"
        d="M802 900 C 792 760, 795 588, 801 432"
      />
      <path class="drive-scene__tick" d="M601 860 h78 M651 730 h46 M685 620 h30 M712 520 h18" />
      <path class="drive-scene__tick" d="M921 860 h78 M903 730 h46 M885 620 h30 M870 520 h18" />
    </svg>
  );
}

export function DriveScene(props: DriveSceneProps) {
  const lead = () => props.telemetry.lead;
  return (
    <div
      class={`drive-scene drive-scene--${props.displayMode}`}
      role="img"
      aria-label={t('driveSceneLabel')}
    >
      <div class="drive-scene__frame" aria-hidden="true">
        <DriveRoad />

        <span class="drive-scene__ego" />

        <Show when={lead().present}>
          <div class="drive-scene__lead">
            <span class="drive-scene__lead-box" />
            <span class="drive-scene__lead-label">
              <span class="drive-scene__lead-name">{t('driveLead')} · </span>
              {t('driveLeadDistance', { distance: lead().distanceM.toFixed(1) })}
            </span>
          </div>
        </Show>
      </div>
    </div>
  );
}
