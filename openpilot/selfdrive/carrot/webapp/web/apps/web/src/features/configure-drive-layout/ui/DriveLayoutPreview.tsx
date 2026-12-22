import { Show } from 'solid-js';
import { createDriveDivider } from '../drive-divider';
import {
  RATIO_MAX,
  RATIO_MIN,
  type DriveContentId,
  type DriveLayoutMode,
  type DriveOrientation,
} from '@/entities/web-settings/layout';
import type { DriveLayoutCopy } from '@/shared/lib/drive-copy';
import { DRIVE_CONTENT_LABELS } from '../content-labels';

export interface DriveLayoutPreviewProps {
  copy: DriveLayoutCopy;
  disabled?: boolean;
  orientation: DriveOrientation;
  mode: DriveLayoutMode;
  area1: DriveContentId;
  area2: DriveContentId;
  ratio: number;
  onRatioChange: (ratio: number) => void;
}

/** Interactive fixed-height stage preview with draggable split divider. */
export function DriveLayoutPreview(props: DriveLayoutPreviewProps) {
  let stageRef: HTMLDivElement | undefined;
  const isSplit = () => props.mode === 'split';
  const show1 = () => props.mode !== 'area_2';
  const show2 = () => props.mode !== 'area_1';
  const { ratio, percent: percent1, dragging, pointerDown, keyDown } = createDriveDivider({
    orientation: () => props.orientation,
    enabled: () => isSplit() && !props.disabled,
    track: () => stageRef,
    ratio: () => props.ratio,
    commit: value => props.onRatioChange(value),
  });
  const percent2 = () => 100 - percent1();

  return (
    <div
      ref={stageRef}
      class="drive-layout__stage"
      data-orientation={props.orientation}
      data-mode={props.mode}
      data-dragging={dragging() ? 'true' : undefined}
      style={{ '--preview-ratio': String(ratio()) }}
    >
      <div
        class="drive-layout__pane drive-layout__pane--1"
        data-hidden={!show1() ? 'true' : undefined}
      >
        <span class="drive-layout__pane-tag">
          <span>{props.copy.driveLayoutArea1}</span>
          <Show when={isSplit()}>
            <span class="drive-layout__pane-sep" aria-hidden="true">·</span>
            <span class="drive-layout__pane-pct">{percent1()}%</span>
          </Show>
        </span>
        <strong class="drive-layout__pane-name">{props.copy[DRIVE_CONTENT_LABELS[props.area1]]}</strong>
      </div>

      <Show when={isSplit()}>
        <div
          class="drive-layout__divider"
          role="slider"
          tabindex={props.disabled ? -1 : 0}
          aria-disabled={props.disabled ? 'true' : undefined}
          aria-label={props.copy.driveLayoutRatio}
          aria-orientation={props.orientation}
          aria-valuemin={RATIO_MIN * 100}
          aria-valuemax={RATIO_MAX * 100}
          aria-valuenow={percent1()}
          aria-valuetext={`${percent1()}%`}
          onPointerDown={pointerDown}
          onKeyDown={keyDown}
        />
      </Show>

      <div
        class="drive-layout__pane drive-layout__pane--2"
        data-hidden={!show2() ? 'true' : undefined}
      >
        <span class="drive-layout__pane-tag">
          <span>{props.copy.driveLayoutArea2}</span>
          <Show when={isSplit()}>
            <span class="drive-layout__pane-sep" aria-hidden="true">·</span>
            <span class="drive-layout__pane-pct">{percent2()}%</span>
          </Show>
        </span>
        <strong class="drive-layout__pane-name">{props.copy[DRIVE_CONTENT_LABELS[props.area2]]}</strong>
      </div>
    </div>
  );
}
