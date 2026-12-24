import { Match, Show, Switch, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import { Button, IconAlert, Spinner } from '@carrot/ui';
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
  type OrientationLayout,
  setLayoutRatio,
  webSettings,
  type DisplayMode,
  type DriveContentId,
  type DriveOrientation,
} from '@/entities/web-settings';
import { t } from '@/shared/i18n';
import { LoadingDelay } from '@/shared/ui/loading';
import { DriveSurface } from './DriveSurface';
import { DriveControlDock } from './DriveControlDock';
import { DriveInsightsPane } from './DriveInsightsPane';
import { DriveNaviPane, navigationPaneState } from './DriveNaviPane';
import { DriveStage } from './DriveStage';
import { DriveLiveBar, type DemoView } from './DriveLiveBar';
import { DriveDemoStart } from './DriveEmptyState';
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
  const settings = () => webSettings();
  createEffect(
    () => demoActive(),
    (active) => {
      if (!active) setView('layout');
    },
  );
  // Previewing a single source never rewrites the user's saved layout.
  const layouts = createMemo(() => {
    const saved = settings().layouts;
    const content = view();
    if (!demoActive() || content === 'layout') return saved;
    const preview = (layout: OrientationLayout): OrientationLayout => content === 'mapbox'
      ? { ...layout, mode: 'area_2', area2: content }
      : { ...layout, mode: 'area_1', area1: content };
    return { horizontal: preview(saved.horizontal), vertical: preview(saved.vertical) };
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
  onSettled(() => { void loadDriveState(); });

  const hasPane = (layout: OrientationLayout, match: (content: DriveContentId) => boolean) =>
    (layout.mode !== 'area_2' && match(layout.area1)) || (layout.mode !== 'area_1' && match(layout.area2));
  const waiting = (content: DriveContentId) => {
    if (content === 'vision') return visionPhase() !== 'live';
    if (content === 'drive_insights') return !driveSnapshot()?.insights;
    return navigationPaneState(content === 'mapbox', !!snapshotWithRoute()?.navigation) !== 'ready';
  };

  return (
    <DriveSurface
      layouts={layouts()}
      onRatio={setLayoutRatio}
      onOrientationChange={props.onOrientationChange}
      dividerLabel={t('driveDividerLabel')}
      expandLabel={t('liveExpandDrive')}
      restoreLabel={t('liveRestoreDrive')}
      status={driveStatus()}
      data-demo={demoActive() ? visionPhase() : undefined}
      ambientActive={layout => driveStatus() !== 'ready' || hasPane(layout, waiting)}
      fallback={
        <Show
          when={driveStatus() === 'error'}
          fallback={<LoadingDelay><DriveWorkspaceState tone="loading" /></LoadingDelay>}
        >
          <DriveWorkspaceState tone="error" onRetry={() => void reloadDriveState()} />
        </Show>
      }
      renderHeader={layout => (
        <>
          <Show when={demoActive()}>
            <DriveLiveBar view={view()} onView={setView} onStop={() => { setView('layout'); props.onStopDemo(); }} />
          </Show>
          <Show when={!demoActive() && !hasPane(layout(), content => content === 'vision')}>
            <div class="live-drive-pane-start"><DriveDemoStart /></div>
          </Show>
        </>
      )}
      renderPane={content => (
        <Show when={snapshotWithRoute()}>
          {snapshot => (
            <DriveContent content={content()} snapshot={snapshot()} onOpenDestination={props.onOpenDestination}
              displayMode={settings().displayMode} hudVisible={settings().hudVisible} />
          )}
        </Show>
      )}
    >
      <DriveControlDock onOpenLayout={() => { setView('layout'); props.onOpenLayout(); }}
        onOpenDestination={props.onOpenDestination} />
    </DriveSurface>
  );
}
