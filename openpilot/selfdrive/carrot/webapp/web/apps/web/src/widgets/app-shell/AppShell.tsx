import { Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { useLocation } from '@solidjs/router';
import { IconBell, IconButton, IconRecord } from '@carrot/ui';
import { NotificationCenter, createNotificationCenter } from './ui/NotificationCenter';
import { pendingCommitCount } from '@/entities/maintenance';
import { recording } from '@/entities/screen-recording';
import { systemCatalog, systemStatus, systemPreference, systemTaskHeading } from '@/entities/system';
import { gitToolsPath } from '@/shared/navigation';
import { emblemSquareUrl } from '@/shared/brand';
import { LOCALES, locale, setLocale, t, type MessageKey } from '@/shared/i18n';
import { setThemeMode, themeMode } from '@/shared/theme';
import { NAV_ITEMS, Shell, ShellCountBadge, type ShellNavKey } from '@/shared/ui/shell';

export interface AppShellProps {
  children?: JSX.Element;
  onOpenSearch: () => void;
}

function normalizePath(pathname: string): string {
  if (!pathname || pathname === '/') return '/settings';
  return pathname.replace(/\/+$/, '') || '/settings';
}

export function AppShell(props: AppShellProps) {
  const location = useLocation();
  const [notificationsOpen, setNotificationsOpen] = createSignal(false);
  let notificationControls: HTMLSpanElement | undefined;

  onSettled(() => {
    const closeNotifications = () => setNotificationsOpen(false);
    window.addEventListener('hashchange', closeNotifications);
    return () => window.removeEventListener('hashchange', closeNotifications);
  });

  const openNotifications = () => {
    // The update tip can disappear. Give the native dialog a persistent return target.
    notificationControls?.querySelector<HTMLButtonElement>('.app-notifications')?.focus({ preventScroll: true });
    setNotificationsOpen(true);
  };

  const currentSystem = () => systemStatus() === 'ready' ? systemCatalog() : null;
  const accelerator = createMemo(() => {
    const device = currentSystem()?.accelerator;
    if (!device) return undefined;
    const jetson = device.kind === 'jetson';
    const title = jetson
      ? t(device.connected ? 'appJetsonConnected' : 'appJetsonDisconnected')
      : t(device.connected ? 'appGpuConnected' : 'appGpuDisconnected');
    return { label: jetson ? 'Jetson' : 'eGPU', title, connected: device.connected };
  });
  const center = createNotificationCenter();
  const unreadCount = center.unreadCount;

  const pathname = () => normalizePath(location.pathname);
  const workspace = () => {
    const path = pathname();
    return path === '/drive' || path === '/terminal' || path.startsWith('/logs/replay/');
  };
  const notificationsLabel = () => {
    const count = unreadCount();
    return count > 0 ? `${t('appNotifications')} ${count}` : t('appNotifications');
  };

  const sectionKey = (): ShellNavKey => {
    const path = pathname();
    if (path === '/navigation') return 'navDrive';
    return NAV_ITEMS.find(({ href }) => path === href || path.startsWith(href + '/'))?.labelKey ?? 'navSettings';
  };

  const titleKey = (): MessageKey => {
    if (pathname() === gitToolsPath) return 'maintainAdvanced';
    if (pathname() === '/system/diagnostics/assistant') return 'asTitle';
    if (pathname() === '/system/diagnostics/obd') return 'depthObdDiagnostics';
    const preference = systemPreference(pathname());
    if (preference) return preference.title;
    if (pathname() === '/navigation') return 'destinationTitle';
    if (pathname() === '/system/diagnostics/bluetooth') return 'bluetoothTitle';
    return sectionKey();
  };

  const pageTitle = () => {
    if (pathname().startsWith('/system/')) {
      const task = systemTaskHeading(systemCatalog(), pathname().slice('/system/'.length), locale());
      if (task) return task.name;
    }
    return t(titleKey());
  };
  createEffect(
    () => `${pageTitle()} · ${t('appName')}`,
    (title) => {
      document.title = title;
    },
  );

  const status = () => (
    <>
      <Show when={accelerator()}>
        {(device) => (
          <a
            class="app-gpu"
            href="#/system/models"
            data-connected={device().connected ? 'true' : 'false'}
            aria-label={device().title}
            title={device().title}
          >
            {device().label}
          </a>
        )}
      </Show>

      <Show when={recording()}>
        <span class="app-rec" role="status" aria-label={t('recordingActive')}>
          <IconRecord class="cw-icon cw-icon--sm" />
          <span class="app-rec__text">{t('recordingShort')}</span>
        </span>
      </Show>
    </>
  );

  const notifications = () => (
    <span class="app-topbar__notifications" ref={notificationControls}>
      <Show when={center.hasUpdate() && !notificationsOpen()}>
        <button type="button" class="app-tip" aria-haspopup="dialog" onClick={openNotifications}>
          <span class="app-tip__text">{t('appTipUpdateAvailable')}</span>
        </button>
      </Show>

      <IconButton
        class="app-notifications"
        aria-haspopup="dialog"
        label={notificationsLabel()}
        onClick={openNotifications}
      >
        <IconBell />
        <ShellCountBadge class="app-notifications__count" count={unreadCount()} />
      </IconButton>
    </span>
  );

  return (
    <>
      <Shell
        activeKey={sectionKey()}
        pageTitle={pageTitle()}
        emblemSquareUrl={emblemSquareUrl}
        href={(path) => `#${path}`}
        t={t}
        locale={locale()}
        locales={LOCALES}
        onChangeLocale={setLocale}
        theme={themeMode()}
        onChangeTheme={setThemeMode}
        workspace={workspace()}
        terminal={pathname() === '/terminal'}
        onOpenSearch={props.onOpenSearch}
        setupHref="../../intro/dist/#/intro?preview=1"
        status={status()}
        notifications={notifications()}
        systemCount={pendingCommitCount()}
        systemCountLabel={t('noticesPendingCommits', { count: pendingCommitCount() })}
      >
        {props.children}
      </Shell>

      <NotificationCenter
        center={center}
        open={notificationsOpen()}
        onClose={() => setNotificationsOpen(false)}
      />
    </>
  );
}
