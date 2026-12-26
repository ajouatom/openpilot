import { createEffect, createSignal, onCleanup, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconChevronDown } from '@carrot/ui';
import { STAGE_CONTROLS_IDLE_MS } from '@/shared/lib/stage-controls';

const SWIPE_COMMIT_PX = 18;
const DRAG_ACTIVATION_PX = 5;

export function DriveDock(props: {
  autoCollapse?: boolean;
  expandLabel: string;
  label: string;
  status?: JSX.Element;
  children: (run: (action: () => void) => void) => JSX.Element;
}) {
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

  // Keep the lower corners of the camera free when the stage starts.
  createEffect(() => props.autoCollapse, (active, previous) => {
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
        aria-label={props.expandLabel}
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
          <span class="drive-dock-handle__label">{props.expandLabel}</span>
          {props.status}
        </span>
      </button>

      <div
        class="drive-dock"
        role="group"
        aria-label={props.label}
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
        {props.children(runAction)}
      </div>
    </div>
  );
}
