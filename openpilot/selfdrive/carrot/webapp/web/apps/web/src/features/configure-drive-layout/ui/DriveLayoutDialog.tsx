import { Show, createEffect, createMemo, createSignal } from 'solid-js';
import {
  Button,
  Dialog,
  IconReset,
  SegmentedControl,
  Switch,
} from '@carrot/ui';
import {
  isDefaultLayouts,
  resetLayoutDefaults,
  setAreaContent,
  setHudVisible,
  setLayoutMode,
  setLayoutRatio,
  swapLayoutAreas,
  webSettings,
  type DriveContentId,
  type DriveLayoutMode,
  type DriveOrientation,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { DriveAreaFields } from './DriveAreaFields';
import { DriveLayoutPreview } from './DriveLayoutPreview';
import { DriveLayoutSection } from './DriveLayoutSection';
import './drive-layout.css';

export interface DriveLayoutDialogProps {
  open: boolean;
  activeOrientation: DriveOrientation;
  onClose: () => void;
  onReset?: () => void;
}

export function DriveLayoutDialog(props: DriveLayoutDialogProps) {
  const [manualOrientation, setManualOrientation] = createSignal<DriveOrientation | null>(null);
  const editingOrientation = () => manualOrientation() ?? props.activeOrientation;

  createEffect(
    () => props.open,
    (open) => {
      if (open) setManualOrientation(null);
    },
  );

  const settings = () => webSettings();
  const layout = createMemo(() => settings().layouts[editingOrientation()]);

  const orientationOptions = () => [
    { value: 'horizontal', label: t('driveLayoutHorizontal') },
    { value: 'vertical', label: t('driveLayoutVertical') },
  ];

  const modeOptions = () => [
    { value: 'split', label: t('driveLayoutModeSplit') },
    { value: 'area_1', label: t('driveLayoutModeArea1') },
    { value: 'area_2', label: t('driveLayoutModeArea2') },
  ];

  const handleOrientation = (value: string) => {
    if (value === 'horizontal' || value === 'vertical') setManualOrientation(value);
  };

  const handleOrientationKey = (event: KeyboardEvent & { currentTarget: HTMLDivElement }) => {
    if (event.altKey || event.ctrlKey || event.metaKey || event.isComposing) return;
    const buttons = Array.from(event.currentTarget.querySelectorAll('button'));
    const index = buttons.findIndex((button) => button === event.target);
    if (index < 0) return;
    let next: number;
    switch (event.key) {
      case 'Home': next = 0; break;
      case 'End': next = buttons.length - 1; break;
      case 'ArrowLeft':
      case 'ArrowRight':
      case 'ArrowUp':
      case 'ArrowDown': next = 1 - index; break;
      default: return;
    }
    event.preventDefault();
    buttons[next].focus({ preventScroll: true });
    buttons[next].click();
  };

  const handleMode = (value: string) => {
    if (value === 'split' || value === 'area_1' || value === 'area_2') {
      setLayoutMode(editingOrientation(), value as DriveLayoutMode);
    }
  };

  const handleAreaSelect = (area: 'area1' | 'area2', content: DriveContentId) => {
    setAreaContent(editingOrientation(), area, content);
  };

  const handleReset = () => {
    resetLayoutDefaults();
    props.onReset?.();
  };

  return (
    <Dialog
      open={props.open}
      title={
        <Show when={t('driveLayoutTitle') !== t('driveLayout')} fallback={t('driveLayoutTitle')}>
          <span class="drive-layout__title-full">{t('driveLayoutTitle')}</span>
          <span class="drive-layout__title-short">{t('driveLayout')}</span>
        </Show>
      }
      closeLabel={t('close')}
      onClose={props.onClose}
      class="drive-layout-dialog"
      wide
      headerActions={
        <div class="drive-layout__directions" onKeyDown={handleOrientationKey}>
          <SegmentedControl
            class="drive-layout__orientation"
            appearance="inset"
            value={editingOrientation()}
            options={orientationOptions()}
            onChange={handleOrientation}
            ariaLabel={t('driveLayoutOrientationLabel')}
            size="sm"
          />
        </div>
      }
      footer={
        <>
          <Button
            variant="ghost"
            size="sm"
            class="drive-layout__reset"
            disabled={isDefaultLayouts(settings())}
            onClick={handleReset}
          >
            <IconReset class="cw-icon cw-icon--sm" />
            {t('driveLayoutReset')}
          </Button>
          <span class="drive-layout__spacer" />
          <Button variant="primary" size="sm" onClick={() => props.onClose()}>
            {t('driveLayoutDone')}
          </Button>
        </>
      }
    >
      <div class="drive-layout">
        <DriveLayoutSection>
          <DriveLayoutPreview
            orientation={editingOrientation()}
            mode={layout().mode}
            area1={layout().area1}
            area2={layout().area2}
            ratio={layout().ratio}
            onRatioChange={(ratio) => setLayoutRatio(editingOrientation(), ratio)}
          />
        </DriveLayoutSection>

        <DriveLayoutSection title={t('driveLayoutMode')}>
          <SegmentedControl
            value={layout().mode}
            options={modeOptions()}
            onChange={handleMode}
            ariaLabel={t('driveLayoutMode')}
            size="sm"
          />
        </DriveLayoutSection>

        <DriveLayoutSection divided>
          <DriveAreaFields
            area1={layout().area1}
            area2={layout().area2}
            mode={layout().mode}
            orientation={editingOrientation()}
            onSelect={handleAreaSelect}
            onSwap={() => swapLayoutAreas(editingOrientation())}
          />
        </DriveLayoutSection>

        <DriveLayoutSection divided>
          <div class="drive-layout__switch-row">
            <div class="drive-layout__copy">
              <span class="drive-layout__label">{t('driveLayoutHud')}</span>
              <p class="drive-layout__desc">{t('driveLayoutHudDesc')}</p>
            </div>
            <Switch
              checked={settings().hudVisible}
              onChange={setHudVisible}
              label={t('driveLayoutHud')}
            />
          </div>
        </DriveLayoutSection>
      </div>
    </Dialog>
  );
}

export const driveLayoutDialogMeta = {
  name: 'DriveLayoutDialog',
  status: 'alpha',
  summary: '주행 무대의 가로/세로 레이아웃, 영역 콘텐츠, 분할 비율, HUD 표시를 편집하는 대화상자.',
  tokens: [
    'drive-layout.*',
    'dialog.*',
    'segmented.*',
    'select.*',
    'switch.*',
    'button.*',
  ],
} as const;

export type DriveLayoutDialogContentId = DriveContentId;
