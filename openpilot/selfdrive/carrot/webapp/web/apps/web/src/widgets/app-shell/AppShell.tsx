import { For, Show, createEffect, createMemo, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import { useLocation } from '@solidjs/router';
import {
  Dialog,
  IconBell,
  IconCheck,
  IconDrive,
  IconLogs,
  IconMoreVertical,
  IconRecord,
  IconSearch,
  IconSettings,
  IconSystem,
  IconTerminal,
  IconButton,
  SkipLink,
  SlidingIndicator,
} from '@carrot/ui';
import { NotificationCenter, createNotificationCenter } from './ui/NotificationCenter';
import { pendingCommitCount } from '@/entities/maintenance';
import { recording } from '@/entities/screen-recording';
import { systemCatalog, systemStatus, systemPreference, systemTaskHeading } from '@/entities/system';
import { gitToolsPath } from '@/shared/navigation';
import { emblemSquareUrl } from '@/shared/brand';
import { LOCALES, locale, setLocale, t, type Locale, type MessageKey } from '@/shared/i18n';
import { ThemeSwitch } from '@/features/theme-switch';
import './app-shell.css';

interface NavItem {
  href: string;
  labelKey: MessageKey;
  icon: (props: { class?: string }) => JSX.Element;
}

const NAV_ITEMS: readonly NavItem[] = [
  { href: '/drive', labelKey: 'navDrive', icon: IconDrive },
  { href: '/logs', labelKey: 'navLogs', icon: IconLogs },
  { href: '/settings', labelKey: 'navSettings', icon: IconSettings },
  { href: '/system', labelKey: 'navSystem', icon: IconSystem },
  { href: '/terminal', labelKey: 'navTerminal', icon: IconTerminal },
];

function CountBadge(props: { class: string; count: number }) {
  return (
    <span class={`app-count ${props.class}`} data-visible={props.count > 0 ? 'true' : 'false'}
      data-wide={props.count >= 10 ? 'true' : undefined} aria-hidden="true">
      {props.count > 0 ? props.count : ''}
    </span>
  );
}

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
  const [prefsOpen, setPrefsOpen] = createSignal(false);
  let notificationControls: HTMLSpanElement | undefined;

  // History navigation can replace the page underneath a native modal.
  onSettled(() => {
    const closeSheets = () => {
      setNotificationsOpen(false);
      setPrefsOpen(false);
    };
    window.addEventListener('hashchange', closeSheets);
    return () => window.removeEventListener('hashchange', closeSheets);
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

  const chooseLocale = (next: Locale) => {
    setLocale(next);
  };

  const pathname = () => normalizePath(location.pathname);
  const workspace = () => {
    const path = pathname();
    return path === '/drive' || path === '/terminal' || path.startsWith('/logs/replay/');
  };
  const notificationsLabel = () => {
    const count = unreadCount();
    return count > 0 ? `${t('appNotifications')} ${count}` : t('appNotifications');
  };

  const sectionKey = (): MessageKey => {
    const path = pathname();
    if (path === '/navigation') return 'navDrive';
    return NAV_ITEMS.find(({ href }) => path === href || path.startsWith(href + '/'))?.labelKey ?? 'navSettings';
  };
  function NavLinks(nav: { linkClass: string }) {
    return (
      <For each={NAV_ITEMS}>
        {(item) => {
          const Icon = item.icon;
          const count = () => item.labelKey === 'navSystem' ? pendingCommitCount() : 0;
          return (
            <a
              class={nav.linkClass}
              href={`#${item.href}`}
              aria-current={item.labelKey === sectionKey() ? 'page' : undefined}
              aria-description={count() ? t('noticesPendingCommits', { count: count() }) : undefined}
            >
              <span class="app-nav__icon">
                <Icon class="cw-icon" />
                <Show when={item.labelKey === 'navSystem'}>
                  <CountBadge class="app-nav__count" count={count()} />
                </Show>
              </span>
              <span>{t(item.labelKey)}</span>
            </a>
          );
        }}
      </For>
    );
  }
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

  return (
    <>
      <SkipLink targetId="main-content" label={t('skipToContent')} />
      <span class="cw-visually-hidden" role="status" aria-atomic="true">{pageTitle()}</span>
      <div class="app-shell" data-terminal={pathname() === '/terminal' ? 'true' : undefined} data-workspace={workspace() ? 'true' : undefined}>
        <header class="app-topbar">
          <a class="app-brand" href="#/settings" aria-label={t('homeLabel')}>
            <img class="app-brand__mark" src={emblemSquareUrl} alt="" width="32" height="32" draggable={false} />
            <span class="app-brand__name">{t('appName')}</span>
          </a>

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

          <span class="app-topbar__spacer" />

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
              <CountBadge class="app-notifications__count" count={unreadCount()} />
            </IconButton>
          </span>

          <IconButton
            class="app-search"
            aria-haspopup="dialog"
            aria-keyshortcuts="Control+k Meta+k"
            size="sm"
            label={t('paletteOpenLabel')}
            onClick={() => props.onOpenSearch()}
          >
            <IconSearch />
          </IconButton>

          <IconButton
            class="app-theme-toggle"
            aria-haspopup="dialog"
            size="sm"
            label={`${t('themeLabel')} · ${t('localeLabel')}`}
            onClick={() => setPrefsOpen(true)}
          >
            <IconMoreVertical />
          </IconButton>
        </header>

        <div class="app-body">
          <nav class="app-rail" aria-label={t('navLabel')}>
            <SlidingIndicator
              track={`${location.pathname}|${locale()}`}
              class="cw-indicator--nav"
            />
            <NavLinks linkClass="app-rail__link" />
          </nav>

          <main
            class={`app-main${workspace() ? ' app-main--workspace' : ''}`}
            id="main-content"
            tabindex="-1"
            aria-label={pageTitle()}
          >
            {props.children}
          </main>
        </div>

        <nav class="app-bottomnav" aria-label={t('navLabel')}>
          <SlidingIndicator
            track={`${location.pathname}|${locale()}`}
            class="cw-indicator--bottomnav"
          />
          <NavLinks linkClass="app-bottomnav__link" />
        </nav>
      </div>

      <Dialog
        open={prefsOpen()}
        title={`${t('themeLabel')} · ${t('localeLabel')}`}
        closeLabel={t('close')}
        onClose={() => setPrefsOpen(false)}
      >
        <div class="app-prefs-sheet">
          <div class="app-prefs-group">
            <span class="app-prefs-group__label">{t('themeLabel')}</span>
            <ThemeSwitch />
          </div>
          <div class="app-prefs-group">
            <span class="app-prefs-group__label">{t('localeLabel')}</span>
            <ul class="app-sheet-list">
              <For each={LOCALES}>
                {(item) => (
                  <li>
                    <button
                      type="button"
                      class="app-sheet-option"
                      lang={item.id}
                      aria-pressed={item.id === locale() ? 'true' : 'false'}
                      onClick={() => chooseLocale(item.id)}
                    >
                      <span class="app-sheet-option__copy">
                        <span class="app-sheet-option__title">{item.name}</span>
                      </span>
                      <Show when={item.id === locale()}>
                        <IconCheck class="cw-icon cw-icon--sm" />
                      </Show>
                    </button>
                  </li>
                )}
              </For>
            </ul>
          </div>
          <a href="../../intro/dist/#/intro?preview=1" class="cw-btn cw-btn--ghost" rel="external">
            {t('setupFirst')}
          </a>
        </div>
      </Dialog>

      <NotificationCenter
        center={center}
        open={notificationsOpen()}
        onClose={() => setNotificationsOpen(false)}
      />
    </>
  );
}
