import { createEffect, createMemo } from 'solid-js';
import { Button, IconSwap, SelectField } from '@carrot/ui';
import {
  DRIVE_CONTENT_IDS,
  type DriveContentId,
  type DriveLayoutMode,
  type DriveOrientation,
} from '@/entities/web-settings/layout';
import type { DriveLayoutCopy } from '@/shared/lib/drive-copy';
import { DRIVE_CONTENT_LABELS } from '../content-labels';

export interface DriveAreaFieldsProps {
  copy: DriveLayoutCopy;
  disabled?: boolean;
  area1: DriveContentId;
  area2: DriveContentId;
  mode: DriveLayoutMode;
  orientation: DriveOrientation;
  onSelect: (area: 'area1' | 'area2', content: DriveContentId) => void;
  onSwap: () => void;
}

/** Area 1/2 content pickers with directional cues, cross-slide swap motion, and active emphasis. */
export function DriveAreaFields(props: DriveAreaFieldsProps) {
  let fields!: HTMLDivElement;
  let revision = 0;
  const clearMotion = () => {
    revision++;
    delete fields.dataset.motion;
  };
  createEffect(() => props.orientation, () => clearMotion);

  const contentOptions = createMemo(() =>
    DRIVE_CONTENT_IDS.map((id) => ({ value: id, label: props.copy[DRIVE_CONTENT_LABELS[id]] })),
  );
  const area1Options = () => contentOptions().filter(({ value }) => value !== 'mapbox');
  const area2Options = () => props.area2 === 'mapbox'
    ? contentOptions().filter(({ value }) => value !== props.area1)
    : contentOptions();

  const area1Cue = () => (props.orientation === 'horizontal' ? '←' : '↑');
  const area2Cue = () => (props.orientation === 'horizontal' ? '→' : '↓');
  const area1Inactive = () => props.mode === 'area_2';
  const area2Inactive = () => props.mode === 'area_1';

  const showChange = (target: 'area1' | 'area2' | 'swap') => {
    if (!fields.getAnimations) return;
    const current = ++revision;
    fields.dataset.motion = target;
    const animations = fields.getAnimations({ subtree: true }).filter(
      (animation) => animation instanceof CSSAnimation && animation.animationName.startsWith('drive-area-'),
    );
    // Restart repeated selections. Cancellation also settles the pending cleanup.
    for (const animation of animations) animation.currentTime = 0;
    void Promise.allSettled(animations.map((animation) => animation.finished)).then(() => {
      if (revision === current) clearMotion();
    });
  };

  const handleSwap = () => {
    props.onSwap();
    showChange('swap');
  };

  const handleSelect = (area: 'area1' | 'area2', next: DriveContentId) => {
    const other = area === 'area1' ? props.area2 : props.area1;
    props.onSelect(area, next);
    showChange(next === other ? 'swap' : area);
  };

  return (
    <div class="drive-layout__areas" ref={fields}>
      <label
        class="drive-layout__field drive-layout__field--1"
        data-inactive={area1Inactive() ? 'true' : undefined}
      >
        <span class="drive-layout__label">
          <span>{props.copy.driveLayoutArea1}</span>
          <span class="drive-layout__cue" aria-hidden="true">
            {area1Cue()}
          </span>
        </span>
        <SelectField
          disabled={props.disabled}
          value={props.area1}
          options={area1Options()}
          onChange={(value) => handleSelect('area1', value as DriveContentId)}
          label={`${props.copy.driveLayoutArea1} · ${props.copy.driveLayoutMode}`}
        />
      </label>
      <Button
        variant="secondary"
        size="sm"
        class="drive-layout__swap"
        disabled={props.disabled || props.area2 === 'mapbox'}
        aria-label={props.copy.driveLayoutSwap}
        title={props.area2 === 'mapbox' ? props.copy.liveSecondaryOnly : props.copy.driveLayoutSwap}
        onClick={handleSwap}
      >
        <IconSwap class="cw-icon cw-icon--sm drive-layout__swap-icon" />
        <span class="drive-layout__swap-text">{props.copy.driveLayoutSwap}</span>
      </Button>
      <label
        class="drive-layout__field drive-layout__field--2"
        data-inactive={area2Inactive() ? 'true' : undefined}
      >
        <span class="drive-layout__label">
          <span>{props.copy.driveLayoutArea2}</span>
          <span class="drive-layout__cue" aria-hidden="true">
            {area2Cue()}
          </span>
        </span>
        <SelectField
          disabled={props.disabled}
          value={props.area2}
          options={area2Options()}
          onChange={(value) => handleSelect('area2', value as DriveContentId)}
          label={`${props.copy.driveLayoutArea2} · ${props.copy.driveLayoutMode}`}
        />
      </label>
    </div>
  );
}
