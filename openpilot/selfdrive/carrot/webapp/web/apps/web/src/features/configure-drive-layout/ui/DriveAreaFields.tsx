import { createEffect } from 'solid-js';
import { Button, IconSwap, SelectField } from '@carrot/ui';
import {
  DRIVE_CONTENT_IDS,
  type DriveContentId,
  type DriveLayoutMode,
  type DriveOrientation,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { DRIVE_CONTENT_LABELS } from '../content-labels';

export interface DriveAreaFieldsProps {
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

  const contentOptions = (primary: boolean) =>
    DRIVE_CONTENT_IDS.filter((id) => primary ? id !== 'mapbox' : props.area2 !== 'mapbox' || id !== props.area1)
      .map((id) => ({ value: id, label: t(DRIVE_CONTENT_LABELS[id]) }));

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
          <span>{t('driveLayoutArea1')}</span>
          <span class="drive-layout__cue" aria-hidden="true">
            {area1Cue()}
          </span>
        </span>
        <SelectField
          value={props.area1}
          options={contentOptions(true)}
          onChange={(value) => handleSelect('area1', value as DriveContentId)}
          label={`${t('driveLayoutArea1')} · ${t('driveLayoutMode')}`}
        />
      </label>
      <Button
        variant="secondary"
        size="sm"
        class="drive-layout__swap"
        disabled={props.area2 === 'mapbox'}
        aria-label={t('driveLayoutSwap')}
        title={props.area2 === 'mapbox' ? t('liveSecondaryOnly') : t('driveLayoutSwap')}
        onClick={handleSwap}
      >
        <IconSwap class="cw-icon cw-icon--sm drive-layout__swap-icon" />
        <span class="drive-layout__swap-text">{t('driveLayoutSwap')}</span>
      </Button>
      <label
        class="drive-layout__field drive-layout__field--2"
        data-inactive={area2Inactive() ? 'true' : undefined}
      >
        <span class="drive-layout__label">
          <span>{t('driveLayoutArea2')}</span>
          <span class="drive-layout__cue" aria-hidden="true">
            {area2Cue()}
          </span>
        </span>
        <SelectField
          value={props.area2}
          options={contentOptions(false)}
          onChange={(value) => handleSelect('area2', value as DriveContentId)}
          label={`${t('driveLayoutArea2')} · ${t('driveLayoutMode')}`}
        />
      </label>
    </div>
  );
}
