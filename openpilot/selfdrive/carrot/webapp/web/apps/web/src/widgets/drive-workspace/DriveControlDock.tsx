import { Show, createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import { demoActive } from '@/entities/drive-state';
import {
  Button,
  IconChevronDown,
  IconLayout,
  IconNavigation,
  IconRecord,
  IconSound,
  IconSoundOff,
  Spinner,
} from '@carrot/ui';
import { activeDestination, destinationName } from '@/entities/destinations';
import {
  recording,
  recordingPending,
  toggleRecording,
} from '@/entities/screen-recording';
import {
  toggleSound,
  webSettings,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { STAGE_CONTROLS_IDLE_MS } from '@/shared/lib';

export interface DriveControlDockProps {
  onOpenLayout: () => void;
  onOpenDestination: () => void;
}

const SWIPE_COMMIT_PX = 18;
const DRAG_ACTIVATION_PX = 5;

/**
 * 작업공간 공통 툴바. 화면 구성·목적지·소리·녹화를 고정하고
 * 4초 무조작 시 하단 반투명 풀-필로 자동 접힘되어 주행 시야를 확보한다.
 * 탭/클릭과 실시간 손가락 추종 위·아래 스와이프 제스처를 모두 지원한다.
 */
export function DriveControlDock(props: DriveControlDockProps) {
  const settings = () => webSettings();
  const recordLabel = () => t(recording() ? 'driveRecording' : 'driveRecord');
  const destinationTitle = () => {
    const place = activeDestination();
    return place ? `${t('destinationMenu')} · ${destinationName(place)}` : t('destinationMenu');
  };

  const [collapsed, setCollapsed] = createSignal(false);
  const [dragging, setDragging] = createSignal(false);
  const [dragY, setDragY] = createSignal(0);

  let collapseTimer: number | undefined;
  let hovered = false;
  let focused = false;
  let pointerId: number | null = null;
  let pointerStartY: number | null = null;
  let pointerMode: 'handle' | 'dock' | null = null;
  let suppressNextClick = false;

  const clearTimer = () => {
    if (collapseTimer !== undefined) {
      window.clearTimeout(collapseTimer);
      collapseTimer = undefined;
    }
  };

  const scheduleCollapse = () => {
    clearTimer();
    if (hovered || focused || dragging()) return;
    collapseTimer = window.setTimeout(() => {
      if (!hovered && !focused && !dragging()) setCollapsed(true);
    }, STAGE_CONTROLS_IDLE_MS);
  };

  const expand = () => {
    setCollapsed(false);
    scheduleCollapse();
  };

  const runAction = (action: () => void) => {
    if (suppressNextClick) {
      suppressNextClick = false;
      return;
    }
    scheduleCollapse();
    action();
  };

  const collapseNow = () => {
    clearTimer();
    setCollapsed(true);
  };

  // Keep the lower corners of the camera free when the demo starts.
  createEffect(() => demoActive(), (active, previous) => {
    if (active) collapseNow();
    else if (previous) expand();
  });

  onSettled(() => {
    scheduleCollapse();
  });

  onCleanup(() => {
    clearTimer();
  });

  const resetGesture = (el?: HTMLElement) => {
    if (el && pointerId !== null && el.hasPointerCapture?.(pointerId)) {
      try {
        el.releasePointerCapture(pointerId);
      } catch {
        // Ignore if already released.
      }
    }
    pointerId = null;
    pointerStartY = null;
    pointerMode = null;
    setDragging(false);
    setDragY(0);
  };

  // A cancelled touch may report (0, 0). Never treat that as a completed swipe.
  const cancelGesture = (event: PointerEvent) => {
    if (event.pointerId !== pointerId) return;
    if (event.type === 'lostpointercapture' && event.target !== event.currentTarget) return;
    resetGesture(event.currentTarget as HTMLElement);
    suppressNextClick = false;
    if (!collapsed()) scheduleCollapse();
  };

  const onHandlePointerDown = (event: PointerEvent) => {
    if (event.button !== 0 || !event.isPrimary) return;
    pointerId = event.pointerId;
    pointerStartY = event.clientY;
    pointerMode = 'handle';
    suppressNextClick = false;
    clearTimer();
    (event.currentTarget as HTMLElement).setPointerCapture?.(event.pointerId);
  };

  const onHandlePointerMove = (event: PointerEvent) => {
    if (pointerMode !== 'handle' || pointerStartY === null || event.pointerId !== pointerId) return;
    const dy = event.clientY - pointerStartY;
    if (!dragging() && Math.abs(dy) >= DRAG_ACTIVATION_PX) {
      setDragging(true);
      suppressNextClick = true;
    }
    if (dragging()) setDragY(dy);
  };

  const onHandlePointerEnd = (event: PointerEvent) => {
    if (pointerMode !== 'handle' || pointerStartY === null || event.pointerId !== pointerId) return;
    const dy = event.clientY - pointerStartY;
    const wasDragging = dragging();
    resetGesture(event.currentTarget as HTMLElement);
    if (wasDragging) {
      if (dy <= -SWIPE_COMMIT_PX) {
        expand();
      }
    }
  };

  const onDockPointerDown = (event: PointerEvent) => {
    if (event.button !== 0 || !event.isPrimary) return;
    pointerId = event.pointerId;
    pointerStartY = event.clientY;
    pointerMode = 'dock';
    suppressNextClick = false;
    clearTimer();
  };

  const onDockPointerMove = (event: PointerEvent) => {
    if (pointerMode !== 'dock' || pointerStartY === null || event.pointerId !== pointerId) return;
    const dy = event.clientY - pointerStartY;
    if (!dragging() && dy >= DRAG_ACTIVATION_PX) {
      setDragging(true);
      suppressNextClick = true;
      (event.currentTarget as HTMLElement).setPointerCapture?.(event.pointerId);
    }
    if (dragging()) setDragY(dy);
  };

  const onDockPointerEnd = (event: PointerEvent) => {
    if (pointerMode !== 'dock' || pointerStartY === null || event.pointerId !== pointerId) return;
    const dy = event.clientY - pointerStartY;
    const wasDragging = dragging();
    resetGesture(event.currentTarget as HTMLElement);
    if (wasDragging && dy >= SWIPE_COMMIT_PX) {
      collapseNow();
    } else {
      scheduleCollapse();
    }
  };

  return (
    <div
      class="drive-dock-wrap"
      data-collapsed={collapsed() ? 'true' : 'false'}
      data-dragging={dragging() ? 'true' : 'false'}
      style={{ '--drive-dock-drag-y': `${dragY()}px` }}
    >
      <button
        type="button"
        class="drive-dock-handle"
        aria-label={t('driveDockExpand')}
        aria-expanded={collapsed() ? 'false' : 'true'}
        tabindex={collapsed() ? 0 : -1}
        onClick={() => {
          if (suppressNextClick) {
            suppressNextClick = false;
            return;
          }
          expand();
        }}
        onPointerDown={onHandlePointerDown}
        onPointerMove={onHandlePointerMove}
        onPointerUp={onHandlePointerEnd}
        onPointerCancel={cancelGesture}
        onLostPointerCapture={cancelGesture}
      >
        <span class="drive-dock-handle__pill" aria-hidden="true">
          <IconChevronDown class="drive-dock-handle__chevron" />
          <span class="drive-dock-handle__label">{t('driveDockExpand')}</span>
          <IconNavigation class={activeDestination()
            ? 'drive-dock-handle__icon drive-dock-handle__icon--active'
            : 'drive-dock-handle__icon'} />
          <Show
            when={settings().soundEnabled}
            fallback={<IconSoundOff class="drive-dock-handle__icon" />}
          >
            <IconSound class="drive-dock-handle__icon drive-dock-handle__icon--active" />
          </Show>
          <Show when={recording()}>
            <IconRecord class="drive-dock-handle__icon drive-dock-handle__icon--record" />
          </Show>
        </span>
      </button>

      <div
        class="drive-dock"
        role="group"
        aria-label={t('driveWorkspaceTools')}
        onPointerEnter={() => {
          hovered = true;
          clearTimer();
        }}
        onPointerLeave={() => {
          hovered = false;
          scheduleCollapse();
        }}
        onFocusIn={() => {
          focused = true;
          setCollapsed(false);
          clearTimer();
        }}
        onFocusOut={(event) => {
          const next = event.relatedTarget as Node | null;
          if (!next || !event.currentTarget.contains(next)) {
            focused = false;
            scheduleCollapse();
          }
        }}
        onPointerDown={onDockPointerDown}
        onPointerMove={onDockPointerMove}
        onPointerUp={onDockPointerEnd}
        onPointerCancel={cancelGesture}
        onLostPointerCapture={cancelGesture}
      >
        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--layout"
          aria-label={t('driveLayout')}
          aria-haspopup="dialog"
          onClick={() => runAction(props.onOpenLayout)}
        >
          <IconLayout class="cw-icon cw-icon--sm" />
          <span class="drive-dock__text">{t('driveLayout')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--destination"
          aria-label={t('destinationMenu')}
          title={destinationTitle()}
          aria-haspopup="dialog"
          onClick={() => runAction(props.onOpenDestination)}
        >
          <IconNavigation class={activeDestination() ? 'cw-icon--sm drive-dock__destination-active' : 'cw-icon--sm'} />
          <span class="drive-dock__text">{t('destinationMenu')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn"
          aria-label={t('driveSound')}
          pressed={settings().soundEnabled}
          onClick={() => runAction(toggleSound)}
        >
          <Show
            when={settings().soundEnabled}
            fallback={<IconSoundOff class="cw-icon cw-icon--sm" />}
          >
            <IconSound class="cw-icon cw-icon--sm" />
          </Show>
          <span class="drive-dock__text">{t('driveSound')}</span>
        </Button>

        <Button
          variant="secondary"
          size="sm"
          class="drive-dock__btn drive-dock__btn--record"
          aria-label={recordLabel()}
          title={recording() ? t('driveRecordStop') : t('driveRecordStart')}
          pressed={recording()}
          disabled={recordingPending()}
          onClick={() => runAction(toggleRecording)}
        >
          <Show when={recordingPending()} fallback={<IconRecord class="cw-icon cw-icon--sm" />}>
            <Spinner size="sm" />
          </Show>
          <span class="drive-dock__text">{recordLabel()}</span>
        </Button>
      </div>
    </div>
  );
}
