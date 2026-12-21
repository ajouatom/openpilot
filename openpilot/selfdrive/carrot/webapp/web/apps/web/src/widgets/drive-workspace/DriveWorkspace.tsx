import { Match, Show, Switch, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { Button, IconAlert, IconButton, IconCollapse, IconExpand, Spinner } from '@carrot/ui';
import { createDriveDivider } from '@/features/configure-drive-layout';
import { activeDestination } from '@/entities/destinations';
import {
  driveSnapshot,
  driveStatus,
  advanceDemo,
  demoActive,
  demoNavigation,
  demoSeconds,
  loadDriveState,
  reloadDriveState,
  visionPhase,
  type DriveSnapshot,
} from '@/entities/drive-state';
import {
  RATIO_MAX,
  RATIO_MIN,
  orientationForSize,
  type DriveAreaKey,
  setLayoutRatio,
  webSettings,
  type DisplayMode,
  type DriveContentId,
  type DriveOrientation,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { LoadingDelay } from '@/shared/ui/loading';
import { createDriveFullscreen } from './drive-fullscreen';
import { createVisionLobbyAmbient, type VisionLobbyAmbient } from './drive-ambient';
import { DriveControlDock } from './DriveControlDock';
import { DriveInsightsPane } from './DriveInsightsPane';
import { DriveNaviPane, navigationPaneState } from './DriveNaviPane';
import { DriveStage } from './DriveStage';
import { DriveLiveBar, type DemoView } from './DriveLiveBar';
import { DriveDemoStart } from './DriveEmptyState';
import './drive-workspace.css';
import './drive-live.css';

export interface DriveWorkspaceProps {
  onOpenLayout: () => void;
  onOpenDestination: (billing?: boolean) => void;
  onStopDemo: () => void;
  onOrientationChange: (orientation: DriveOrientation) => void;
}

interface DriveContentProps {
  content: DriveContentId;
  snapshot: DriveSnapshot;
  displayMode: DisplayMode;
  hudVisible: boolean;
  onOpenDestination: DriveWorkspaceProps['onOpenDestination'];
}

function DriveContent(props: DriveContentProps) {
  return (
    <Switch>
      <Match when={props.content === 'vision'}>
        <DriveStage
          snapshot={props.snapshot}
          displayMode={props.displayMode}
          hudVisible={props.hudVisible}
        />
      </Match>
      <Match when={props.content === 'navigation'}>
        <DriveNaviPane navigation={props.snapshot.navigation} onOpenDestination={props.onOpenDestination} />
      </Match>
      <Match when={props.content === 'mapbox'}>
        <DriveNaviPane navigation={props.snapshot.navigation} onOpenDestination={props.onOpenDestination} mapbox />
      </Match>
      <Match when={props.content === 'drive_insights'}>
        <DriveInsightsPane insights={props.snapshot.insights} />
      </Match>
    </Switch>
  );
}

function DriveWorkspaceState(props: { tone: 'loading' | 'error'; onRetry?: () => void }) {
  return (
    <div class="drive-state">
      <div
        class="drive-state__panel"
        role={props.tone === 'error' ? 'alert' : 'status'}
        aria-live={props.tone === 'error' ? undefined : 'polite'}
      >
        <Show
          when={props.tone === 'error'}
          fallback={
            <>
              <Spinner size="lg" />
              <p class="drive-state__text">{t('driveLoading')}</p>
            </>
          }
        >
          <span class="drive-state__icon" aria-hidden="true">
            <IconAlert class="cw-icon" />
          </span>
          <h2 class="drive-state__title">{t('driveLoadError')}</h2>
          <p class="drive-state__text">{t('driveLoadErrorHint')}</p>
          <Button variant="primary" size="sm" onClick={() => props.onRetry?.()}>
            {t('retry')}
          </Button>
        </Show>
      </div>
    </div>
  );
}

export const driveWorkspaceMeta = {
  name: 'DriveWorkspace',
  status: 'alpha',
  summary: '전체 화면 주행 작업공간. 테마별 2영역 레이아웃, 공통 작업공간 툴바, Vision 로비·상태, Navi·Insights 빈 상태를 조립한다.',
  tokens: ['drive-workspace.*', 'drive-dock.*', 'drive-empty-state.*', 'hud.*', 'stage.*', 'layout.*', 'button.*'],
} as const;

// Keep demo progress across visits without changing the saved layout.
const [view, setView] = createSignal<DemoView>('layout');
const [routeStart, setRouteStart] = createSignal(0);
let routeIdentity: string | undefined;

export function DriveWorkspace(props: DriveWorkspaceProps) {
  let workspaceRef: HTMLDivElement | undefined;
  let slotsRef: HTMLDivElement | undefined;
  let ambientCanvasRef: HTMLCanvasElement | undefined;
  const [ambient, setAmbient] = createSignal<VisionLobbyAmbient | null>(null);

  const [orientation, setOrientation] = createSignal<DriveOrientation>(
    typeof window !== 'undefined'
      ? orientationForSize(window.innerWidth, window.innerHeight)
      : 'horizontal',
  );

  const settings = () => webSettings();
  createEffect(
    () => demoActive(),
    (active) => {
      if (!active) setView('layout');
    },
  );
  const fullscreen = createDriveFullscreen(orientation);
  // Previewing a single source never rewrites the user's saved layout.
  const layout = createMemo(() => {
    const saved = settings().layouts[orientation()];
    const content = view();
    if (!demoActive() || content === 'layout') return saved;
    return content === 'mapbox'
      ? { ...saved, mode: 'area_2' as const, area2: content }
      : { ...saved, mode: 'area_1' as const, area1: content };
  });
  createEffect(
    () => demoActive() ? activeDestination()?.id : undefined,
    (id) => {
      if (id !== routeIdentity) setRouteStart(demoSeconds());
      routeIdentity = id;
    },
  );
  const snapshotWithRoute = createMemo(() => {
    const snapshot = driveSnapshot();
    const place = activeDestination();
    if (!snapshot || !place || !demoActive() || visionPhase() !== 'live') return snapshot;
    return { ...snapshot, navigation: demoNavigation(place.distanceKm, place.etaMin, routeStart(), demoSeconds()) };
  });
  createEffect(
    () => demoActive() && visionPhase() === 'live',
    (live) => {
      if (!live) return;
      const timer = window.setInterval(() => { if (!document.hidden) advanceDemo(); }, 250);
      return () => window.clearInterval(timer);
    },
  );
  const mode = () => layout().mode;
  const visibleArea1 = () => mode() !== 'area_2';
  const visibleArea2 = () => mode() !== 'area_1';
  const hasVision = () => (visibleArea1() && layout().area1 === 'vision') || (visibleArea2() && layout().area2 === 'vision');
  const isSplit = () => mode() === 'split';
  const divider = createDriveDivider({
    orientation, enabled: isSplit, track: () => slotsRef, ratio: () => layout().ratio,
    commit: value => setLayoutRatio(orientation(), value),
  });
  const ratioPercent = divider.percent;
  const slotVars = () => {
    const ratio = divider.ratio();
    return `--drive-grow-a:${ratio};--drive-grow-b:${1 - ratio};--drive-ratio-a:${ratio * 100}%;--drive-ratio-b:${(1 - ratio) * 100}%`;
  };

  const waiting = (content: DriveContentId) => {
    if (content === 'vision') return visionPhase() !== 'live';
    if (content === 'drive_insights') return !driveSnapshot()?.insights;
    return navigationPaneState(content === 'mapbox', !!snapshotWithRoute()?.navigation) !== 'ready';
  };
  const ambientActive = createMemo(() =>
    driveStatus() !== 'ready' ||
    (visibleArea1() && waiting(layout().area1)) ||
    (visibleArea2() && waiting(layout().area2)),
  );

  onSettled(() => {
    void loadDriveState();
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

  function Pane(pane: { area: DriveAreaKey; snapshot: DriveSnapshot }) {
    return (
      <div class={'drive-workspace__slot drive-workspace__slot--' + pane.area} data-slot={pane.area}>
        <DriveContent content={layout()[pane.area]} snapshot={pane.snapshot} onOpenDestination={props.onOpenDestination}
          displayMode={settings().displayMode} hudVisible={settings().hudVisible} />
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
      data-status={driveStatus()}
      data-demo={demoActive() ? visionPhase() : undefined}
    >
      <canvas ref={ambientCanvasRef} class="drive-ambient" data-active={ambientActive() ? 'true' : 'false'} aria-hidden="true" />
      <Show when={driveStatus() === 'ready' && demoActive()}>
        <DriveLiveBar view={view()} onView={setView} onStop={() => { setView('layout'); props.onStopDemo(); }} />
      </Show>
      <Show when={driveStatus() === 'ready' && !demoActive() && !hasVision()}>
        <div class="live-drive-pane-start"><DriveDemoStart /></div>
      </Show>

      <Show
        when={driveStatus() === 'ready' ? snapshotWithRoute() : null}
        fallback={
          <Show
            when={driveStatus() === 'error'}
            fallback={<LoadingDelay><DriveWorkspaceState tone="loading" /></LoadingDelay>}
          >
            <DriveWorkspaceState tone="error" onRetry={() => void reloadDriveState()} />
          </Show>
        }
      >
        {(snapshot) => (
          <div
            class={`drive-workspace__slots drive-workspace__slots--${orientation()}${isSplit() ? ' drive-workspace__slots--split' : ''}`}
            ref={slotsRef}
            onPointerDown={fullscreen.pointerDown}
            onClick={fullscreen.tap}
            style={slotVars()}
            data-resizing={divider.dragging() ? 'true' : 'false'}
            data-settling={divider.settling() ? 'true' : 'false'}
          >
            <Show when={visibleArea1()}>
              <Pane area="area1" snapshot={snapshot()} />
            </Show>

            <Show when={isSplit()}>
              <div
                class={`drive-divider drive-divider--${orientation() === 'horizontal' ? 'vertical' : 'horizontal'}`}
                role="separator"
                tabindex="0"
                aria-label={t('driveDividerLabel')}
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
              <Pane area="area2" snapshot={snapshot()} />
            </Show>
          </div>
        )}
      </Show>

      <Show when={driveStatus() === 'ready'}>
        <IconButton class="drive-fullscreen-toggle" label={t(fullscreen.expanded() ? 'liveRestoreDrive' : 'liveExpandDrive')}
          onClick={fullscreen.toggle}>
          <Show when={fullscreen.expanded()} fallback={<IconExpand />}><IconCollapse /></Show>
        </IconButton>
        <DriveControlDock onOpenLayout={() => { setView('layout'); props.onOpenLayout(); }}
          onOpenDestination={props.onOpenDestination} />
      </Show>
    </div>
  );
}
