import { Show, createEffect, createMemo, createSignal } from 'solid-js';
import type { JSX } from '@solidjs/web';
import {
  Button,
  Dialog,
  IconReset,
  SegmentedControl,
  Switch,
} from '@carrot/ui';
import {
  isDefaultLayouts,
  isDriveLayoutMode,
  resetLayouts,
  setAreaContent,
  type DriveContentId,
  type DriveLayoutSettings,
  type DriveOrientation,
  type OrientationLayout,
} from '@/entities/web-settings/layout';
import { driveLayoutCopy } from '@/shared/lib/drive-copy';
import { enShell, koShell, zhShell, type Locale } from '@/shared/lib/shell-copy';
import { DriveAreaFields } from './DriveAreaFields';
import { DriveLayoutPreview } from './DriveLayoutPreview';
import { DriveLayoutSection } from './DriveLayoutSection';
import './drive-layout.css';

const shell = { ko: koShell, en: enShell, 'zh-Hans': zhShell };

export interface DriveLayoutDialogProps {
  locale: Locale;
  settings: DriveLayoutSettings;
  disabled?: boolean;
  status?: JSX.Element;
  /** More settings of the same screen, shown after the layout. */
  children?: JSX.Element;
  onChange: (next: DriveLayoutSettings) => void;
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

  const copy = () => driveLayoutCopy[props.locale];
  const layout = createMemo(() => props.settings.layouts[editingOrientation()]);

  const orientationOptions = () => [
    { value: 'horizontal', label: copy().driveLayoutHorizontal },
    { value: 'vertical', label: copy().driveLayoutVertical },
  ];

  const modeOptions = () => [
    { value: 'split', label: copy().driveLayoutModeSplit },
    { value: 'area_1', label: copy().driveLayoutModeArea1 },
    { value: 'area_2', label: copy().driveLayoutModeArea2 },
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

  const updateLayout = (next: OrientationLayout) => {
    if (props.disabled || next === layout()) return;
    props.onChange({
      layouts: { ...props.settings.layouts, [editingOrientation()]: next },
      hudVisible: props.settings.hudVisible,
    });
  };

  const handleMode = (value: string) => {
    if (isDriveLayoutMode(value) && layout().mode !== value) updateLayout({ ...layout(), mode: value });
  };

  const handleAreaSelect = (area: 'area1' | 'area2', content: DriveContentId) => {
    updateLayout(setAreaContent(layout(), area, content));
  };

  const handleReset = () => {
    if (props.disabled) return;
    props.onChange(resetLayouts(props.settings));
    props.onReset?.();
  };

  return (
    <Dialog
      open={props.open}
      title={
        <Show when={copy().driveLayoutTitle !== copy().driveLayout} fallback={copy().driveLayoutTitle}>
          <span class="drive-layout__title-full">{copy().driveLayoutTitle}</span>
          <span class="drive-layout__title-short">{copy().driveLayout}</span>
        </Show>
      }
      closeLabel={shell[props.locale].close}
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
            ariaLabel={copy().driveLayoutOrientationLabel}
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
            disabled={props.disabled || isDefaultLayouts(props.settings)}
            onClick={handleReset}
          >
            <IconReset class="cw-icon cw-icon--sm" />
            {copy().driveLayoutReset}
          </Button>
          <span class="drive-layout__spacer" />
          <Button variant="primary" size="sm" onClick={() => props.onClose()}>
            {copy().driveLayoutDone}
          </Button>
        </>
      }
    >
      <div class="drive-layout">
        {props.status}
        <DriveLayoutSection>
          <DriveLayoutPreview
            copy={copy()}
            disabled={props.disabled}
            orientation={editingOrientation()}
            mode={layout().mode}
            area1={layout().area1}
            area2={layout().area2}
            ratio={layout().ratio}
            onRatioChange={(ratio) => {
              if (layout().ratio !== ratio) updateLayout({ ...layout(), ratio });
            }}
          />
        </DriveLayoutSection>

        <DriveLayoutSection title={copy().driveLayoutMode}>
          <SegmentedControl
            value={layout().mode}
            disabled={props.disabled}
            options={modeOptions()}
            onChange={handleMode}
            ariaLabel={copy().driveLayoutMode}
            size="sm"
          />
        </DriveLayoutSection>

        <DriveLayoutSection divided>
          <DriveAreaFields
            copy={copy()}
            disabled={props.disabled}
            area1={layout().area1}
            area2={layout().area2}
            mode={layout().mode}
            orientation={editingOrientation()}
            onSelect={handleAreaSelect}
            onSwap={() => handleAreaSelect('area1', layout().area2)}
          />
        </DriveLayoutSection>

        <DriveLayoutSection divided>
          <div class="drive-layout__switch-row">
            <div class="drive-layout__copy">
              <span class="drive-layout__label">{copy().driveLayoutHud}</span>
              <p class="drive-layout__desc">{copy().driveLayoutHudDesc}</p>
            </div>
            <Switch
              checked={props.settings.hudVisible}
              disabled={props.disabled}
              onChange={(hudVisible) => props.onChange({ layouts: props.settings.layouts, hudVisible })}
              label={copy().driveLayoutHud}
            />
          </div>
        </DriveLayoutSection>
        {props.children}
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
