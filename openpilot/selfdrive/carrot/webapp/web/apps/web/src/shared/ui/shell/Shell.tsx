import { For, Show, createSignal, onSettled } from 'solid-js';
import type { JSX } from '@solidjs/web';
import {
  Dialog,
  IconButton,
  IconCheck,
  IconDrive,
  IconLogs,
  IconMoreVertical,
  IconSearch,
  IconSettings,
  IconSystem,
  IconTerminal,
  SegmentedControl,
  SkipLink,
  SlidingIndicator,
} from '@carrot/ui';
import { primaryMenus } from '@/shared/ui/shell-menu';
import './app-shell.css';

const icons = { navDrive: IconDrive, navLogs: IconLogs, navSettings: IconSettings, navSystem: IconSystem, navTerminal: IconTerminal };
export const NAV_ITEMS = primaryMenus.map(item => ({ ...item, icon: icons[item.labelKey] }));

export type ShellNavKey = (typeof NAV_ITEMS)[number]['labelKey'];
export type ShellLabelKey =
  | ShellNavKey
  | 'skipToContent' | 'homeLabel' | 'appName' | 'navLabel' | 'paletteOpenLabel'
  | 'themeLabel' | 'localeLabel' | 'close' | 'themeSystem' | 'themeLight' | 'themeDark' | 'setupFirst';

type ShellTheme = 'system' | 'light' | 'dark';

export interface ShellProps<L extends string> {
  children?: JSX.Element;
  status?: JSX.Element;
  notifications?: JSX.Element;
  languageControls?: () => JSX.Element;
  activeKey: ShellNavKey;
  pageTitle: string;
  emblemSquareUrl: string;
  href: (path: string) => string;
  t: (key: ShellLabelKey) => string;
  locale: L;
  locales: readonly { id: L; name: string }[];
  onChangeLocale: (next: L) => void;
  theme: ShellTheme;
  onChangeTheme: (next: ShellTheme) => void;
  workspace?: boolean;
  terminal?: boolean;
  onOpenSearch?: () => void;
  setupHref?: string;
  systemCount?: number;
  systemCountLabel?: string;
}

export function ShellCountBadge(props: { class: string; count: number }) {
  return (
    <span class={`app-count ${props.class}`} data-visible={props.count > 0 ? 'true' : 'false'}
      data-wide={props.count >= 10 ? 'true' : undefined} aria-hidden="true">
      {props.count > 0 ? props.count : ''}
    </span>
  );
}

export function Shell<L extends string>(props: ShellProps<L>) {
  const [prefsUrl, setPrefsUrl] = createSignal<string>();
  const preferencesLabel = () => `${props.t('themeLabel')} · ${props.t('localeLabel')}`;

  // Dismiss layers own same-URL Back entries. Close here only if the page changed.
  onSettled(() => {
    const closeOnNavigation = () => {
      if (prefsUrl() && prefsUrl() !== window.location.href) setPrefsUrl(undefined);
    };
    window.addEventListener('hashchange', closeOnNavigation);
    window.addEventListener('popstate', closeOnNavigation);
    return () => {
      window.removeEventListener('hashchange', closeOnNavigation);
      window.removeEventListener('popstate', closeOnNavigation);
    };
  });

  function NavLinks(nav: { linkClass: string }) {
    return (
      <For each={NAV_ITEMS}>
        {(item) => {
          const Icon = item.icon;
          const count = () => item.labelKey === 'navSystem' ? (props.systemCount ?? 0) : 0;
          return (
            <a
              class={nav.linkClass}
              href={props.href(item.href)}
              aria-current={item.labelKey === props.activeKey ? 'page' : undefined}
              aria-description={count() ? props.systemCountLabel : undefined}
            >
              <span class="app-nav__icon">
                <Icon class="cw-icon" />
                <Show when={item.labelKey === 'navSystem'}>
                  <ShellCountBadge class="app-nav__count" count={count()} />
                </Show>
              </span>
              <span>{props.t(item.labelKey)}</span>
            </a>
          );
        }}
      </For>
    );
  }

  return (
    <>
      <SkipLink targetId="main-content" label={props.t('skipToContent')} />
      <span class="cw-visually-hidden" role="status" aria-atomic="true">{props.pageTitle}</span>
      <div class="app-shell" data-terminal={props.terminal ? 'true' : undefined} data-workspace={props.workspace ? 'true' : undefined}>
        <header class="app-topbar">
          <a class="app-brand" href={props.href('/settings')} aria-label={props.t('homeLabel')}>
            <img class="app-brand__mark" src={props.emblemSquareUrl} alt="" width="32" height="32" draggable={false} />
            <span class="app-brand__name">{props.t('appName')}</span>
          </a>

          {props.status}
          <span class="app-topbar__spacer" />
          {props.notifications}

          <Show when={props.onOpenSearch}>
            <IconButton
              class="app-search"
              aria-haspopup="dialog"
              aria-keyshortcuts="Control+k Meta+k"
              size="sm"
              label={props.t('paletteOpenLabel')}
              onClick={() => props.onOpenSearch?.()}
            >
              <IconSearch />
            </IconButton>
          </Show>

          <IconButton
            class="app-theme-toggle"
            aria-haspopup="dialog"
            size="sm"
            label={preferencesLabel()}
            onClick={() => setPrefsUrl(window.location.href)}
          >
            <IconMoreVertical />
          </IconButton>
        </header>

        <div class="app-body">
          <nav class="app-rail" aria-label={props.t('navLabel')}>
            <SlidingIndicator
              track={`${props.activeKey}|${props.locale}`}
              class="cw-indicator--nav"
            />
            <NavLinks linkClass="app-rail__link" />
          </nav>

          <main
            class={`app-main${props.workspace ? ' app-main--workspace' : ''}`}
            id="main-content"
            tabindex="-1"
            aria-label={props.pageTitle}
          >
            {props.children}
          </main>
        </div>

        <nav class="app-bottomnav" aria-label={props.t('navLabel')}>
          <SlidingIndicator
            track={`${props.activeKey}|${props.locale}`}
            class="cw-indicator--bottomnav"
          />
          <NavLinks linkClass="app-bottomnav__link" />
        </nav>
      </div>

      <Dialog
        open={Boolean(prefsUrl())}
        title={preferencesLabel()}
        closeLabel={props.t('close')}
        onClose={() => setPrefsUrl(undefined)}
      >
        <div class="app-prefs-sheet">
          <div class="app-prefs-group">
            <span class="app-prefs-group__label">{props.t('themeLabel')}</span>
            <SegmentedControl
              ariaLabel={props.t('themeLabel')}
              size="sm"
              value={props.theme}
              options={[
                { value: 'system', label: props.t('themeSystem') },
                { value: 'light', label: props.t('themeLight') },
                { value: 'dark', label: props.t('themeDark') },
              ]}
              onChange={(value) => props.onChangeTheme(value as ShellTheme)}
            />
          </div>
          <Show keyed when={props.languageControls} fallback={
            <div class="app-prefs-group">
              <span class="app-prefs-group__label">{props.t('localeLabel')}</span>
              <ul class="app-sheet-list">
                <For each={props.locales}>
                  {(item) => (
                    <li>
                      <button
                        type="button"
                        class="app-sheet-option"
                        lang={item.id}
                        aria-pressed={item.id === props.locale ? 'true' : 'false'}
                        onClick={() => props.onChangeLocale(item.id)}
                      >
                        <span class="app-sheet-option__copy">
                          <span class="app-sheet-option__title">{item.name}</span>
                        </span>
                        <Show when={item.id === props.locale}>
                          <IconCheck class="cw-icon cw-icon--sm" />
                        </Show>
                      </button>
                    </li>
                  )}
                </For>
              </ul>
            </div>
          }>{controls => controls()}</Show>
          <Show when={props.setupHref}>
            <a href={props.setupHref} class="cw-btn cw-btn--ghost" rel="external">
              {props.t('setupFirst')}
            </a>
          </Show>
        </div>
      </Dialog>
    </>
  );
}
