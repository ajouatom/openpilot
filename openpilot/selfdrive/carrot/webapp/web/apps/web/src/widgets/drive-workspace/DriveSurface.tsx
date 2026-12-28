import { Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { IconButton, IconCollapse, IconExpand } from '@carrot/ui';
import { createDriveDivider } from '@/features/configure-drive-layout/presentation';
import {
  RATIO_MAX,
  RATIO_MIN,
  orientationForSize,
  type DriveAreaKey,
  type DriveContentId,
  type DriveOrientation,
  type OrientationLayout,
} from '@/entities/web-settings/layout';
import { createDriveFullscreen } from './drive-fullscreen';
import { createVisionLobbyAmbient, type VisionLobbyAmbient } from './drive-ambient';
import './drive-workspace.css';

export interface DriveSurfaceProps {
  layouts: Record<DriveOrientation, OrientationLayout>;
  onRatio: (orientation: DriveOrientation, ratio: number) => void;
  ratioDisabled?: boolean;
  onOrientationChange: (orientation: DriveOrientation) => void;
  dividerLabel: string;
  expandLabel: string;
  restoreLabel: string;
  fullscreen?: boolean;
  onFullscreenChange?: (expanded: boolean) => void;
  ambientActive?: boolean | ((layout: OrientationLayout) => boolean);
  status?: string;
  'data-demo'?: string;
  fallback?: JSX.Element;
  renderHeader?: (layout: () => OrientationLayout) => JSX.Element;
  renderPane: (content: () => DriveContentId, area: DriveAreaKey) => JSX.Element;
  children?: JSX.Element;
}

/** The host owns the data, saved layouts, toolbar and optional navigation state. */
export function DriveSurface(props: DriveSurfaceProps) {
  let workspaceRef: HTMLDivElement | undefined;
  let slotsRef: HTMLDivElement | undefined;
  let ambientCanvasRef: HTMLCanvasElement | undefined;
  const [ambient, setAmbient] = createSignal<VisionLobbyAmbient | null>(null);

  const [orientation, setOrientation] = createSignal<DriveOrientation>(
    typeof window !== 'undefined'
      ? orientationForSize(window.innerWidth, window.innerHeight)
      : 'horizontal',
  );

  const fullscreen = createDriveFullscreen(orientation, props);
  const ready = () => (props.status ?? 'ready') === 'ready';
  const layout = () => props.layouts[orientation()];
  const ambientActive = createMemo(() => {
    const active = props.ambientActive;
    return typeof active === 'function' ? active(layout()) : active ?? true;
  });
  const mode = () => layout().mode;
  const visibleArea1 = () => mode() !== 'area_2';
  const visibleArea2 = () => mode() !== 'area_1';
  const isSplit = () => mode() === 'split';
  const divider = createDriveDivider({
    orientation,
    enabled: () => ready() && isSplit() && !props.ratioDisabled,
    track: () => slotsRef,
    ratio: () => layout().ratio,
    commit: value => props.onRatio(orientation(), value),
  });
  const ratioPercent = divider.percent;
  const slotVars = () => {
    const ratio = divider.ratio();
    return `--drive-grow-a:${ratio};--drive-grow-b:${1 - ratio};--drive-ratio-a:${ratio * 100}%;--drive-ratio-b:${(1 - ratio) * 100}%`;
  };

  onSettled(() => {
    const element = workspaceRef;
    if (!element) return;
    const apply = (width: number, height: number) => {
      if (width <= 0 || height <= 0) return;
      const next = fullscreen.resolveOrientation(width, height);
      if (next !== orientation()) divider.cancel();
      setOrientation(next);
      props.onOrientationChange(next);
    };
    const rect = element.getBoundingClientRect();
    apply(rect.width, rect.height);
    let observer: ResizeObserver | undefined;
    if (typeof ResizeObserver !== 'undefined') {
      observer = new ResizeObserver((entries) => {
        const entry = entries[0];
        if (!entry) return;
        apply(entry.contentRect.width, entry.contentRect.height);
      });
      observer.observe(element);
    }
    let lobby: VisionLobbyAmbient | null = null;
    if (ambientCanvasRef) {
      lobby = createVisionLobbyAmbient(element, ambientCanvasRef, ambientActive());
      setAmbient(lobby);
    }
    return () => {
      lobby?.destroy();
      observer?.disconnect();
    };
  });

  createEffect(
    () => ({ lobby: ambient(), active: ambientActive() }),
    (state) => {
      state.lobby?.setActive(state.active);
    },
  );

  function Pane(pane: { area: DriveAreaKey }) {
    return (
      <div class={'drive-workspace__slot drive-workspace__slot--' + pane.area} data-slot={pane.area}>
        {props.renderPane(() => layout()[pane.area], pane.area)}
      </div>
    );
  }

  return (
    <div
      class="drive-workspace"
      ref={workspaceRef}
      data-orientation={orientation()}
      data-fullscreen={fullscreen.expanded() ? 'true' : undefined}
      data-mode={mode()}
      data-status={props.status ?? 'ready'}
      data-demo={props['data-demo']}
    >
      <canvas ref={ambientCanvasRef} class="drive-ambient" data-active={ambientActive() ? 'true' : 'false'} aria-hidden="true" />
      <Show when={ready()} fallback={props.fallback}>
        {props.renderHeader?.(layout)}
        <div
          class={`drive-workspace__slots drive-workspace__slots--${orientation()}${isSplit() ? ' drive-workspace__slots--split' : ''}`}
          ref={slotsRef}
          onPointerDown={fullscreen.pointerDown}
          onPointerMove={fullscreen.pointerMove}
          onPointerCancel={fullscreen.cancelTap}
          onClick={fullscreen.tap}
          style={slotVars()}
          data-resizing={divider.dragging() ? 'true' : 'false'}
          data-settling={divider.settling() ? 'true' : 'false'}
        >
          <Show when={visibleArea1()}>
            <Pane area="area1" />
          </Show>

          <Show when={isSplit()}>
            <div
              class={`drive-divider drive-divider--${orientation() === 'horizontal' ? 'vertical' : 'horizontal'}`}
              role="separator"
              tabindex={props.ratioDisabled ? -1 : 0}
              aria-disabled={props.ratioDisabled ? 'true' : undefined}
              aria-label={props.dividerLabel}
              aria-orientation={orientation() === 'horizontal' ? 'vertical' : 'horizontal'}
              aria-valuemin={RATIO_MIN * 100}
              aria-valuemax={RATIO_MAX * 100}
              aria-valuenow={ratioPercent()}
              aria-valuetext={`${ratioPercent()}%`}
              data-dragging={divider.dragging() ? 'true' : 'false'}
              onPointerDown={divider.pointerDown}
              onKeyDown={divider.keyDown}
            >
              <span class="drive-divider__readout" aria-hidden="true">
                {ratioPercent()}%
              </span>
              <span class="drive-divider__handle" aria-hidden="true" />
            </div>
          </Show>

          <Show when={visibleArea2()}>
            <Pane area="area2" />
          </Show>
        </div>
        <IconButton variant="floating" class="drive-fullscreen-toggle" label={fullscreen.expanded() ? props.restoreLabel : props.expandLabel}
          onClick={fullscreen.toggle}>
          <Show when={fullscreen.expanded()} fallback={<IconExpand />}><IconCollapse /></Show>
        </IconButton>
        {props.children}
      </Show>
    </div>
  );
}
