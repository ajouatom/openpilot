import { lazyPage } from './lazyPage';
import { createRouter, defineRoutes, hashHistory } from '@solidjs/router';
import { classifyRouteTransition, gitToolsPath, runRouteViewTransition } from '@/shared/navigation';
import { systemPreferences } from '@/entities/system';
import { AppFrame } from './AppFrame';
import { resolveStartPage } from './start-page';
import { createLayerHistory } from '@/shared/lib/layer-history';

const AssistantPage = lazyPage(() => import('@/pages/assistant'), 'AssistantPage');
const BluetoothPage = lazyPage(() => import('@/pages/bluetooth'), 'BluetoothPage');
const ObdDiagnosticsPage = lazyPage(() => import('@/pages/bluetooth'), 'ObdDiagnosticsPage');
const NavigationPage = lazyPage(() => import('@/pages/navigation'), 'NavigationPage');
const DrivePage = lazyPage(() => import('@/pages/drive'), 'DrivePage');
const LegacyReplayLink = lazyPage(() => import('@/pages/logs'), 'LegacyReplayLink');
const LogsPage = lazyPage(() => import('@/pages/logs'), 'LogsPage');
const LogsReplayPage = lazyPage(() => import('@/pages/logs'), 'LogsReplayPage');
const NotFoundPage = lazyPage(() => import('@/pages/not-found'), 'NotFoundPage');
const SettingsPage = lazyPage(() => import('@/pages/settings'), 'SettingsPage');
const TerminalPage = lazyPage(() => import('@/pages/terminal'), 'TerminalPage');
const LegacyTerminalLink = lazyPage(() => import('@/pages/terminal'), 'LegacyTerminalLink');
const SystemPreferencesPage = lazyPage(() => import('@/pages/system'), 'SystemPreferencesPage');
const SystemPage = lazyPage(() => import('@/pages/system'), 'SystemPage');
const SystemTaskPage = lazyPage(() => import('@/pages/system'), 'SystemTaskPage');
const AdvancedGitPage = lazyPage(() => import('@/pages/system'), 'AdvancedGitPage');
const LegacyPreferencesLink = lazyPage(() => import('@/pages/system'), 'LegacyPreferencesLink');

function extractPath(raw: unknown, fallback: string): string {
  if (typeof raw === 'string') return raw;
  if (raw && typeof raw === 'object' && 'value' in raw && typeof (raw as { value: unknown }).value === 'string') {
    return (raw as { value: string }).value;
  }
  return fallback;
}

function transitionHashHistory() {
  const base = hashHistory();
  const layers = createLayerHistory();
  let lastPath = extractPath(base.get(), '/settings');
  return {
    ...base,
    set(next: Parameters<typeof base.set>[0]) {
      lastPath = extractPath(next.value, lastPath);
      layers.navigate(() => base.set(next));
    },
    init(notify: (value?: string | { value: string }) => void) {
      if (!base.init) return () => {};
      const stopLayers = layers.listen();
      const stopHistory = base.init((value) => {
        const nextPath = extractPath(value ?? base.get(), lastPath);
        const kind = classifyRouteTransition(lastPath, nextPath);
        lastPath = nextPath;
        runRouteViewTransition(kind, () => notify(value));
      });
      return () => {
        stopLayers();
        stopHistory?.();
      };
    },
  };
}

/**
 * Hash history keeps the playground build portable under /apps/web/dist/.
 * Production moves to browser history with server fallback.
 */
const routes = defineRoutes([
  {
    path: '/',
    component: AppFrame,
    children: [
      { path: '/', component: SettingsPage },
      { path: 'settings/:category?', component: SettingsPage },
      { path: 'drive', component: DrivePage },
      { path: 'navigation', component: NavigationPage },
      { path: 'drive/replay/:segment', component: LegacyReplayLink },
      { path: 'logs/replay/:segment', component: LogsReplayPage },
      { path: 'logs', component: LogsPage },
      { path: 'logs/trips/:id', component: LogsPage },
      { path: 'terminal', component: TerminalPage },
      { path: 'system/terminal', component: LegacyTerminalLink },
      { path: 'system', component: SystemPage },
      { path: gitToolsPath.slice(1), component: AdvancedGitPage },
      { path: 'system/diagnostics/obd', component: ObdDiagnosticsPage },
      { path: 'system/diagnostics/assistant', component: AssistantPage },
      { path: 'system/diagnostics/bluetooth', component: BluetoothPage },
      { path: 'system/web', component: LegacyPreferencesLink },
      { path: 'system/display', component: LegacyPreferencesLink },
      ...systemPreferences.map(({ path }) => ({ path: path.slice(1), component: SystemPreferencesPage })),
      { path: 'system/:task', component: SystemTaskPage },
      { path: '*', component: NotFoundPage },
    ],
  },
]);

resolveStartPage();
export const Router = createRouter({ routes, history: transitionHashHistory() });
