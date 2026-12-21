import '../app/bootstrap';
import { render } from '@solidjs/web';
import { createEffect, createSignal, For, onSettled, Show } from 'solid-js';
import { ConnectionStatus, deviceLocale, rememberLocale } from '@carrot/device-entry';
import { DetailHeader } from '@/shared/ui/detail-header';
import { emblemSquareUrl } from '@/shared/brand';
import { createLayerHistory } from '@/shared/lib/layer-history';
import { LOCALES, type Locale } from '@/shared/lib/shell-copy';
import { setThemeMode, themeMode } from '@/shared/theme';
import { Shell } from '@/shared/ui/shell';
import { auditHref, createDeviceNavigation } from './navigation';
import { currentMenu, labels, parentMenu, submenu, systemGroups, topMenu, type Menu } from './menus';
import { Spinner } from '@carrot/ui';
import { createSettingsSource, SettingsView, settingsTitle } from './settings';
import { MenuList, MenuSearch } from './MenuList';
import { StockView } from './stock/StockView';
import { SystemStatus } from './system/SystemStatus';
import { labels as updateLabels } from './update/labels';
import { createUpdateSource } from './update/source';
import { UpdateView } from './update/UpdateView';
import { VehicleView } from './vehicle/VehicleView';

function DeviceApp() {
  const [locale, setLocale] = createSignal<Locale>(deviceLocale());
  const [query, setQuery] = createSignal<string>();
  const nav = createDeviceNavigation(createLayerHistory(), next => {
    setQuery(undefined);
    const settingsStep = next.page === 'settings' && route().page === 'settings';
    const stockGroup = next.path === '/system/device' && route().path === next.path;
    setRoute(next);
    if (settingsStep || stockGroup) return;
    requestAnimationFrame(() => {
      if (route().href !== next.href) return;
      document.getElementById('main-content')?.focus({ preventScroll: true });
      window.scrollTo(0, 0);
    });
  });
  const [route, setRoute] = createSignal(nav.initial);
  const t = (key: Menu['labelKey']) => labels[locale()][key];
  const menu = () => currentMenu(route());
  const inSettings = () => route().page === 'settings';
  const system = () => menu().href === '/system';
  const advanced = () => route().path === '/system/update/git';
  const update = () => route().path === '/system/update' || advanced();
  const vehicle = () => route().path === '/system/vehicle';
  const fromIntro = () => route().href === '/system/vehicle?from=intro';
  const settings = createSettingsSource(() => inSettings() || !!query()?.trim(), () => route().href === auditHref);
  const updates = createUpdateSource(settings.capabilities);
  const pendingLabel = () => updates.count() ? updateLabels[locale()].pending(updates.count()) : undefined;
  const currentSettings = () => inSettings() ? settings.snapshot() : undefined;
  const title = () => {
    const data = currentSettings();
    return data ? settingsTitle(data, route().href, locale()) : t(menu().labelKey);
  };
  const loading = () => inSettings() && settings.status() === 'settingsLoading';
  const connectionLabel = () => {
    const status = settings.status();
    return inSettings() && status ? t(status) : undefined;
  };
  const changeLocale = (value: Locale) => {
    setLocale(value);
    rememberLocale(value);
  };

  createEffect(() => ({ lang: locale(), title: title() }), value => {
    document.documentElement.lang = value.lang;
    document.title = value.title + ' · ' + t('appName');
  });

  onSettled(() => {
    function click(event: MouseEvent) {
      if (event.defaultPrevented || event.button !== 0 || event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;
      const link = event.target instanceof Element && event.target.closest<HTMLAnchorElement>('a[href^="/"]');
      if (!link || link.target || link.rel === 'external' || link.origin !== location.origin || link.hasAttribute('download')) return;
      if (link.pathname === '/intro' || link.pathname.startsWith('/intro/')) return;
      event.preventDefault();
      setQuery(undefined);
      nav.navigate(link.pathname + link.search);
    }
    function key(event: KeyboardEvent) {
      if (event.defaultPrevented || event.isComposing || event.altKey || event.shiftKey) return;
      if ((event.ctrlKey || event.metaKey) && event.key.toLowerCase() === 'k' && !document.querySelector('dialog[open]')) {
        event.preventDefault();
        setQuery('');
      }
    }
    document.addEventListener('click', click);
    document.addEventListener('keydown', key);
    return () => {
      document.removeEventListener('click', click);
      document.removeEventListener('keydown', key);
      nav.dispose();
    };
  });

  return (
    <>
      <Shell activeKey={topMenu(route()).labelKey} pageTitle={title()} href={path => path}
        emblemSquareUrl={emblemSquareUrl} locale={locale()} locales={LOCALES} t={t}
        onChangeLocale={changeLocale} theme={themeMode()} onChangeTheme={setThemeMode}
        systemCount={updates.count()} systemCountLabel={pendingLabel()}
        setupHref="/intro" onOpenSearch={() => setQuery('')}>
        <div class="cw-page">
          <Show when={currentSettings()} fallback={
            <Show when={parentMenu(menu())} fallback={
              <header class="cw-page-head"><h1 class="cw-page-head__title">{title()}</h1></header>
            }>{parent =>
              <DetailHeader title={title()} backLabel={t(fromIntro() ? 'setupFirst' : parent().labelKey)}
                back={fromIntro() ? '/intro' : parent().href} />
            }</Show>
          }>{data => <SettingsView snapshot={data()} href={route().href} locale={locale()} save={settings.save}
            features={settings.capabilities()} tools={settings.tools} profiles={settings.profiles} navigate={nav.navigate} closeAudit={nav.closeAudit} />}</Show>
          <ConnectionStatus locale={locale()} onCapabilities={settings.setCapabilities}
            hideConnected={!!currentSettings() || loading() || vehicle() || system() || update() || route().path === '/system/device'} connectedLabel={connectionLabel()} />
          <Show when={update() && settings.capabilities()}>
            <UpdateView source={updates} locale={locale()} features={settings.capabilities()} advanced={advanced()} />
          </Show>
          <Show when={vehicle() && settings.capabilities()}>
            <VehicleView locale={locale()} features={settings.capabilities()} />
          </Show>
          <Show when={route().path === '/system/device' && settings.capabilities()}>
            <StockView href={route().href} locale={locale()} features={settings.capabilities()} navigate={nav.navigate} />
          </Show>
          <Show when={loading()}>
            <p class="cw-supporting-text" role="status"><Spinner size="sm" /> {t('settingsLoading')}</p>
          </Show>
          <Show when={system()} fallback={
            <Show when={submenu(menu()).length}><MenuList entries={submenu(menu())} t={t} /></Show>
          }>
            <Show when={settings.capabilities()}>
              <SystemStatus locale={locale()} features={settings.capabilities()} />
            </Show>
            <For each={systemGroups}>{group =>
              <section class="app-prefs-group">
                <h2 class="cw-section-title">{t(group.title)}</h2>
                <MenuList entries={group.items} t={t} updateDetail={pendingLabel()} />
              </section>
            }</For>
          </Show>
        </div>
      </Shell>
      <MenuSearch t={t} query={query()} change={setQuery} locale={locale()}
        snapshot={settings.snapshot()} settingsStatus={settings.status()} />
    </>
  );
}

const root = document.getElementById('root');
if (!root) throw new Error('Missing root');
render(DeviceApp, root);
