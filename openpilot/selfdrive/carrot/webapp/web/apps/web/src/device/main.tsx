import '../app/bootstrap';
import { homeEntry } from '@carrot/device-entry/intro';
import { render } from '@solidjs/web';
import { createEffect, createMemo, createSignal, For, onSettled, Show } from 'solid-js';
import { ConnectionStatus, createPreferences, defaultLocale, rememberLocale, savedLocale } from '@carrot/device-entry';
import { Languages, PlaybackPreferences, UploadPreference } from './preferences';
import { NavigationDisplay } from './preferences/NavigationDisplay';
import { DiagnosticTools } from './diagnostics';
import { SshKeysView } from './ssh';
import { ObdView } from './obd';
import { BluetoothView } from './bluetooth';
import { AssistantView } from './assistant';
import { installVoice, type PhoneSearch } from './assistant/voice';
import { MapboxView } from './mapbox';
import { DetailHeader } from '@/shared/ui/detail-header';
import { emblemSquareUrl } from '@/shared/brand';
import { createLayerHistory } from '@/shared/lib/layer-history';
import { LOCALES, type Locale } from '@/shared/lib/shell-copy';
import { setThemeMode, themeMode } from '@/shared/theme';
import { NotificationButton, Shell } from '@/shared/ui/shell';
import { createLayout } from './drive/layout';
import { DestinationView } from './destination';
import { DriveView } from './drive/DriveView';
import { LogsView } from './logs/LogsView';
import { toolsLabels } from './drive/tools-labels';
import { createRecording } from './recording';
import { createPlayback } from './sound';
import { createDeviceStream } from './stream';
import { createJobInbox } from './notifications/source';
import { JobCenter } from './notifications/JobCenter';
import { labels as notifications } from './notifications/labels';
import { auditHref, profilesHref, infoHref, createDeviceNavigation, type DeviceRoute, type Restoration } from './navigation';
import { currentMenu, diagnosticTool, gitToolsPath, labels, mapboxHref, sshKeysHref, navigationDisplayPath, parentMenu, submenu, systemGroups, topMenu, visionPath, type Menu } from './menus';
import { supportsFeature } from '@carrot/protocol';
import { IconRecord, Spinner } from '@carrot/ui';
import { createSettingsSource, SettingsView, settingsTitle } from './settings';
import { MenuList, MenuSearch } from './MenuList';
import { StockView } from './stock/StockView';
import { SystemStatus } from './system/SystemStatus';
import { createSystemSource } from './system/source';
import { labels as updateLabels } from './update/labels';
import { createUpdateSource } from './update/source';
import { UpdateView } from './update/UpdateView';
import { VehicleView } from './vehicle/VehicleView';
import { VisionView } from './vision';
import { ModelsView } from './models';
import { RecoveryActions } from './terminal/recovery';
import { createOwner } from './terminal/owner-socket';
import { OwnerStatus } from './terminal/owner';
import { TerminalView } from './terminal';
import { PowerView } from './power';
import { BackupView } from './backup';

function DeviceApp(props: { initial?: NonNullable<Awaited<ReturnType<typeof homeEntry>>> }) {
  const [selectedLocale, setLocale] = createSignal<Locale | undefined>(savedLocale());
  const [query, setQuery] = createSignal<string | PhoneSearch>();
  const hasTypedQuery = () => {
    const search = query();
    return typeof search === 'string' && !!search.trim();
  };
  const [notice, setNotice] = createSignal<string | null>();
  const closeNotices = () => setNotice(undefined);
  function openNotices(id: string | null = '') {
    document.querySelector<HTMLButtonElement>('.app-notifications')?.focus({ preventScroll: true });
    inbox.dismissError();
    setNotice(id);
  }
  function visit(href: string, id: string | null) {
    closeNotices();
    if (href === route().href) {
      requestAnimationFrame(() => document.getElementById('main-content')?.focus());
      return;
    }
    nav.navigate(href, false, false, id);
  }
  const [settingsRestore, setSettingsRestore] = createSignal<Restoration>();
  let focusLayout: ResizeObserver | undefined;
  const nav = createDeviceNavigation(createLayerHistory(), (next, restore) => {
    focusLayout?.disconnect();
    setQuery(undefined);
    const settingsStep = next.page === 'settings' && route().page === 'settings';
    setSettingsRestore(settingsStep ? restore : undefined);
    const stockGroup = next.path === '/system/device' && route().path === next.path;
    const infoStep = next.path === '/system' && route().path === next.path;
    setRoute(next);
    closeNotices();
    if (restore?.notification !== undefined) {
      const id = restore.notification;
      requestAnimationFrame(() => {
        if (route().href !== next.href || document.querySelector('dialog[open]')) return;
        window.scrollTo(0, restore.scroll);
        openNotices(id);
      });
      return;
    }
    if (!restore?.search && (settingsStep || stockGroup || infoStep)) return;
    requestAnimationFrame(() => {
      if (route().href !== next.href || document.querySelector('dialog[open]')) return;
      const main = document.getElementById('main-content');
      if (next.page === 'terminal' && document.activeElement?.closest('.terminal-screen')) return;
      const launcher = restore?.search ? document.querySelector<HTMLElement>('.app-search')
        : restore && main?.querySelector<HTMLElement>(`a[href="${CSS.escape(restore.link)}"]`);
      (launcher ?? main)?.focus({ preventScroll: true });
      window.scrollTo(0, restore?.scroll ?? 0);
      if (main && launcher && !restore?.search) {
        // A policy or status row can arrive after focus was restored. Only
        // follow layout shifts while the user is still on the original link.
        const reveal = () => launcher.scrollIntoView({ block: 'nearest' });
        reveal();
        const observer = focusLayout = new ResizeObserver(() => {
          if (document.activeElement === launcher && launcher.isConnected) reveal();
          else observer.disconnect();
        });
        observer.observe(main);
      }
    });
  });
  const [route, setRoute] = createSignal(nav.initial);
  const t = (key: Menu['labelKey']) => labels[locale()][key];
  const menu = () => currentMenu(route());
  const inSettings = () => route().page === 'settings';
  const system = () => menu().href === '/system';
  const advanced = () => route().path === gitToolsPath;
  const update = () => route().path === '/system/update' || advanced();
  const vehicle = () => route().path === '/system/vehicle';
  const vision = () => route().path === visionPath;
  const power = () => route().path === '/system/danger';
  const models = () => route().path === '/system/models';
  const backup = () => route().path === '/system/backup';
  const fromIntro = () => route().href === '/system/vehicle?from=intro';
  const obd = () => route().path === '/system/diagnostics/obd';
  const bluetooth = () => route().path === '/system/diagnostics/bluetooth';
  const assistant = () => route().path === '/system/diagnostics/assistant';
  const tool = createMemo(() => diagnosticTool(route()));
  const sshKeys = () => route().href === sshKeysHref;
  const mapbox = () => route().href === mapboxHref;
  const navigationDisplay = () => route().path === navigationDisplayPath;
  const needsSettings = () => inSettings() || navigationDisplay();
  const settings = createSettingsSource(() => needsSettings() || hasTypedQuery(), () => route().href === auditHref);
  const preferences = createPreferences(settings.capabilities);
  const locale = createMemo(() => {
    const lang = vision() && new URLSearchParams(route().href.split('?')[1]).get('lang');
    if (lang === 'ko' || lang === 'en') return lang;
    if (lang === 'zh') return 'zh-Hans';
    return selectedLocale() ?? defaultLocale(preferences.data()?.web_language);
  });
  const preferenceArea = createMemo(() => {
    const { path, href } = route();
    if (href === '/system/diagnostics?focus=upload') return 'upload';
    if (path !== '/logs') return;
    const params = new URLSearchParams(href.split('?')[1]);
    if (params.get('filter') === 'screen') return;
    return params.has('video') || params.get('filter') === 'dashcam' ? 'replay' : 'upload';
  });
  const dashcam = createMemo(() => {
    if (route().path !== '/logs') return;
    const params = new URLSearchParams(route().href.split('?')[1]);
    if (params.has('video')) return;
    const features = settings.capabilities();
    if (!features) return;
    if (supportsFeature(features, 'read_screen_recordings')) return features;
    if (params.get('filter') !== 'screen' && supportsFeature(features, 'read_dashcam_routes')
      && supportsFeature(features, 'read_dashcam_segments')) return features;
  });
  const playback = () => !dashcam() && preferences.supported() && preferenceArea() === 'replay';
  const destination = () => route().page === 'navigation';
  const terminal = () => route().page === 'terminal';
  const owner = createOwner(() => supportsFeature(settings.capabilities(), 'support_stream'), terminal);
  const driving = () => route().path === '/drive';
  const layout = createLayout(preferences);
  const updates = createUpdateSource(settings.capabilities);
  const soundEnabled = () => Boolean(preferences.data()?.web_sound_enabled);
  const stream = createDeviceStream(settings.capabilities, system, driving, soundEnabled);
  const recording = createRecording(settings.capabilities, stream);
  const sound = createPlayback({
    stream, enabled: soundEnabled,
    supported: () => supportsFeature(settings.capabilities(), 'read_sound_config')
      && supportsFeature(settings.capabilities(), 'read_sound_asset')
      && supportsFeature(settings.capabilities(), 'stream'),
    volume: () => Number(preferences.data()?.web_sound_volume ?? 0),
  });
  const systemSource = createSystemSource(
    createMemo(() => system() || update() ? settings.capabilities() : undefined), stream,
  );
  const inbox = createJobInbox(settings.capabilities, stream, () => notice() !== undefined, updates.refresh);
  const pendingLabel = () => updates.count() ? updateLabels[locale()].pending(updates.count()) : undefined;
  const currentSettings = () => inSettings() ? settings.snapshot() : undefined;
  const titleOf = (target: DeviceRoute) => {
    const data = target.page === 'settings' && settings.snapshot();
    if (target.href === auditHref) return t('audit');
    if (target.href === profilesHref) return t('profile');
    if (target.href === infoHref) return t('systemDeviceInfoTitle');
    return data ? settingsTitle(data, target.href, locale()) : t(currentMenu(target).labelKey);
  };
  const title = () => titleOf(route());
  const origin = () => {
    const previous = route().previous;
    return previous && { href: previous.href, title: titleOf(previous) };
  };
  const parent = () => {
    const up = parentMenu(menu());
    if (route().previous && nav.fromNotification()) return origin();
    if (!up && !(inSettings() && route().href !== '/settings') && route().href !== infoHref) return;
    if (fromIntro()) return { href: '/intro', title: t('setupFirst') };
    const fallback = up ?? topMenu(route());
    return origin() ?? { href: fallback.href, title: t(fallback.labelKey) };
  };
  const loading = () => needsSettings() && settings.status() === 'settingsLoading';
  const connectionLabel = () => {
    const status = settings.status();
    return needsSettings() && status ? t(status) : undefined;
  };
  const changeLocale = (value?: Locale) => {
    if (vision() && route().href !== visionPath) nav.navigate(visionPath, true);
    setLocale(value);
    rememberLocale(value);
  };

  createEffect(() => ({ lang: locale(), title: title() }), value => {
    document.documentElement.lang = value.lang;
    document.title = value.title + ' · ' + t('appName');
  });

  onSettled(() => {
    const stopVoice = installVoice({ settings, locale, search: query, show: setQuery, navigate: href => nav.navigate(href) });
    function click(event: MouseEvent) {
      if (event.defaultPrevented || event.button !== 0 || event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;
      const link = event.target instanceof Element && event.target.closest<HTMLAnchorElement>('a[href^="/"]');
      if (!link || link.target || link.rel === 'external' || link.origin !== location.origin || link.hasAttribute('download')) return;
      const back = link.hasAttribute('data-route-back');
      if (link.pathname === '/intro' || link.pathname.startsWith('/intro/')) {
        if (back) {
          event.preventDefault();
          location.replace(link.href);
        }
        return;
      }
      event.preventDefault();
      const search = query() !== undefined;
      setQuery(undefined);
      const href = link.pathname + link.search;
      if (back) nav.back(href);
      else nav.navigate(href, false, search);
    }
    function key(event: KeyboardEvent) {
      if (event.defaultPrevented || event.isComposing || event.altKey || event.shiftKey) return;
      if (event.target instanceof Element && event.target.closest('.terminal-screen')) return;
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
      focusLayout?.disconnect();
      stopVoice();
      nav.dispose();
    };
  });

  return (
    <>
      <Shell workspace={driving() || terminal()} terminal={terminal()} activeKey={topMenu(route()).labelKey} pageTitle={title()} href={path => path}
        emblemSquareUrl={emblemSquareUrl} locale={locale()} locales={LOCALES} t={t}
        onChangeLocale={changeLocale} theme={themeMode()} onChangeTheme={setThemeMode}
        languageControls={preferences.supported() ? () => (
          <Languages locale={locale()} source={preferences} selected={selectedLocale()} choose={changeLocale} />
        ) : undefined}
        systemCount={updates.count()} systemCountLabel={pendingLabel()}
        status={
          <Show when={recording.active()}>
            <span class="app-rec">
              <IconRecord class="cw-icon cw-icon--sm" />
              <span class="app-rec__text" role="status" aria-label={toolsLabels[locale()].active}>{toolsLabels[locale()].rec}</span>
              <Show when={recording.elapsed()}>{elapsed =>
                <span role="timer" aria-label={toolsLabels[locale()].elapsed}>{elapsed()}</span>
              }</Show>
            </span>
          </Show>
        }
        notifications={<>
          <OwnerStatus owner={owner} locale={locale()} terminal={terminal()} />
          <Show when={inbox.supported()}>
            <span class="app-topbar__notifications">
              <NotificationButton label={notifications[locale()].title} unread={inbox.unread()} onOpen={() => openNotices()} />
            </span>
          </Show>
        </>}
        setupHref="/intro" onOpenSearch={() => setQuery('')}>
        <Show when={terminal() && settings.capabilities()}>{features =>
          <TerminalView locale={locale()} features={features()} owner={owner} />
        }</Show>
        <div hidden={terminal() && !!settings.capabilities()} class={driving() ? 'device-drive' : terminal() ? 'cw-page terminal-unavailable' : 'cw-page'}>
          <Show when={!terminal() && !driving() && !dashcam()}>
            <Show when={currentSettings()} fallback={
              <Show when={parent()} fallback={
                <header class="cw-page-head"><h1 class="cw-page-head__title">{title()}</h1></header>
              }>{parent =>
                <DetailHeader title={title()} backLabel={parent().title} back={parent().href} />
              }</Show>
            }>{data => <SettingsView snapshot={data()} href={route().href} locale={locale()} save={settings.save} saveUnit={settings.saveUnit}
              features={settings.capabilities()} tools={settings.tools} catalog={settings.catalog} profiles={settings.profiles} navigate={nav.navigate}
              origin={origin()} restore={settingsRestore()} closePanel={nav.closePanel} />}</Show>
          </Show>
          <Show keyed when={dashcam()}>{features =>
            <LogsView title={t(topMenu(route()).labelKey)} locale={locale()} features={features} source={preferences}
              parent={nav.fromNotification() ? origin() : undefined}
              screen={new URLSearchParams(route().href.split('?')[1]).get('filter') === 'screen'}
              switchTab={screen => nav.navigate(screen ? '/logs?filter=screen' : '/logs', true)}
              sort={new URLSearchParams(route().href.split('?')[1]).get('sort')} />
          }</Show>
          <Show when={driving()}>
            <DriveView title={title()} locale={locale()} features={settings.capabilities()} source={preferences}
              layout={layout} stream={stream} recording={recording} sound={sound} />
          </Show>
          <ConnectionStatus initial={props.initial} locale={locale()} onCapabilities={settings.setCapabilities}
            unavailable={<Show when={terminal()}><RecoveryActions locale={locale()} /></Show>}
            hideConnected={terminal() || driving() || !!dashcam() || destination() || obd() || bluetooth() || !!tool() || sshKeys() || mapbox() || (needsSettings() && !!settings.snapshot()) || loading()
              || assistant() || vehicle() || models() || power() || backup() || vision() || system() || update() || playback()
              || (preferenceArea() === 'upload' && preferences.supported()) || route().path === '/system/device'} connectedLabel={connectionLabel()} />
          <Show when={update() && settings.capabilities()}>
            <UpdateView source={updates} systemSource={systemSource} locale={locale()} features={settings.capabilities()} advanced={advanced()} />
          </Show>
          <Show when={destination()}>
            <DestinationView locale={locale()} features={settings.capabilities()} />
          </Show>
          <Show when={obd() && settings.capabilities()}>{features =>
            <ObdView locale={locale()} features={features()} />
          }</Show>
          <Show when={bluetooth() && settings.capabilities()}>{features =>
            <BluetoothView locale={locale()} features={features()} />
          }</Show>
          <Show when={assistant() && settings.capabilities()}>{features =>
            <AssistantView locale={locale()} features={features()} />
          }</Show>
          <Show when={tool()}>{name =>
            <Show when={settings.capabilities()}>{features =>
              <DiagnosticTools tool={name()} locale={locale()} features={features()} />
            }</Show>
          }</Show>
          <Show when={sshKeys() && settings.capabilities()}>{features =>
            <SshKeysView locale={locale()} features={features()} />
          }</Show>
          <Show when={mapbox() && settings.capabilities()}>{features =>
            <MapboxView locale={locale()} features={features()} />
          }</Show>
          <Show when={navigationDisplay() && settings.snapshot()}>{data =>
            <NavigationDisplay locale={locale()} snapshot={data()} save={settings.save} />
          }</Show>
          <Show when={vehicle() && settings.capabilities()}>
            <VehicleView locale={locale()} features={settings.capabilities()} />
          </Show>
          <Show when={vision()}>
            <VisionView locale={locale()} />
          </Show>
          <Show when={backup()}>
            <BackupView locale={locale()} features={settings.capabilities()} />
          </Show>
          <Show when={power() && settings.capabilities()}>{features =>
            <PowerView locale={locale()} features={features()} />
          }</Show>
          <Show when={models()}>
            <ModelsView locale={locale()} features={settings.capabilities()}
              panel={route().href === '/system/models?panel=gpu' ? 'gpu' : 'library'} />
          </Show>
          <Show when={route().path === '/system/device' && settings.capabilities()}>
            <StockView href={route().href} locale={locale()} features={settings.capabilities()} navigate={nav.navigate} />
          </Show>
          <Show when={loading()}>
            <p class="cw-supporting-text" role="status"><Spinner size="sm" /> {t('settingsLoading')}</p>
          </Show>
          <Show when={system()} fallback={<>
            <Show when={!driving() && !dashcam() && !models() && submenu(menu()).length}><MenuList entries={submenu(menu())} t={t} /></Show>
            <Show when={playback()}>
              <PlaybackPreferences source={preferences} locale={locale()} drive={false} />
            </Show>
            <Show when={!dashcam() && preferenceArea() === 'upload' && settings.capabilities()}>{features =>
              <UploadPreference locale={locale()} features={features()} />
            }</Show>
          </>}>
            <Show when={settings.capabilities()}>
              <SystemStatus source={systemSource} locale={locale()} infoOpen={route().href === infoHref}
                showInfo={() => nav.navigate(infoHref)} closeInfo={nav.closePanel} />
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
      <Show when={inbox.supported() && notice() !== undefined}>
        <JobCenter inbox={inbox} pendingLabel={pendingLabel()} locale={locale()} restore={notice() ?? null} close={closeNotices} visit={visit} />
      </Show>
      <MenuSearch t={t} query={query()} change={setQuery} locale={locale()}
        snapshot={settings.snapshot()} settingsStatus={settings.status()} />
    </>
  );
}

const root = document.getElementById('root');
if (!root) throw new Error('Missing root');
if (['/', '/index.html'].includes(location.pathname) && !location.search && !location.hash) {
  void homeEntry().then(initial => {
    if (initial !== null) render(() => <DeviceApp initial={initial} />, root);
  });
} else render(() => <DeviceApp />, root);
