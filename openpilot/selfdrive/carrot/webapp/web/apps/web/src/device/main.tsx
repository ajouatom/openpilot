import '../app/bootstrap';
import { homeEntry } from '@carrot/device-entry/intro';
import { render } from '@solidjs/web';
import { createEffect, createMemo, createSignal, flush, onSettled, Show } from 'solid-js';
import { ConnectionStatus, createPreferences, createVehicleSource, defaultLocale, rememberLocale, savedLocale } from '@carrot/device-entry';
import { PlaybackPreferences, UploadPreference } from './preferences';
import { NavigationDisplay } from './preferences/NavigationDisplay';
import { DiagnosticsView, syncClockOnce } from './diagnostics';
import { MountView } from './mount';
import { ObdView } from './obd';
import { ShiftView } from './shift';
import { BluetoothView } from './bluetooth';
import { AssistantView } from './assistant';
import { createCommands } from './assistant/commands';
import { installVoice, type PhoneSearch } from './assistant/voice';
import { DetailHeader } from '@/shared/ui/detail-header';
import { emblemSquareUrl } from '@/shared/brand';
import { createLayerHistory } from '@/shared/lib/layer-history';
import { LOCALES, type Locale } from '@/shared/lib/shell-copy';
import { classifyRouteTransition, runRouteViewTransition } from '../shared/navigation/routeTransition';
import { setThemeMode, themeMode } from '@/shared/theme';
import { NotificationButton, Shell } from '@/shared/ui/shell';
import { createLayout } from './drive/layout';
import { DestinationView } from './destination';
import { DriveView } from './drive/DriveView';
import { LogsView } from './logs/LogsView';
import { toolsLabels } from './drive/tools-labels';
import { createRecording } from './recording';
import { createPlayback } from './sound';
import { createEngineSound } from './sound/engine';
import { createDeviceStream } from './stream';
import { createNews } from './notifications/news';
import { createJobInbox } from './notifications/source';
import { currentTip } from './notifications/tip';
import { JobCenter } from './notifications/JobCenter';
import { labels as notifications } from './notifications/labels';
import { infoHref, isSystemHome, createDeviceNavigation, type DeviceRoute, type Restoration } from './navigation';
import { currentMenu, gitToolsPath, isVision, labels, modelsPath, navigationDisplayPath, parentMenu, submenu, topMenu, visionPath, type Menu } from './menus';
import { supportsFeature } from '@carrot/protocol';
import { IconRecord } from '@carrot/ui';
import { LoadingRows } from '@/shared/ui/loading';
import { createSettingsSource, SettingsStart, SettingsView, settingsTitle } from './settings';
import { listOf } from './settings/queries';
import { MenuList } from './MenuList';
import { MenuSearch } from './search';
import { StockView } from './stock/StockView';
import { createAccelerator } from './system/accelerator';
import { labels as systemLabels } from './system/labels';
import { SystemHome } from './system/SystemHome';
import { createSystemSource } from './system/source';
import { labels as updateLabels } from './update/labels';
import { createUpdateSource } from './update/source';
import { UpdateView } from './update/UpdateView';
import { VehiclePicker } from './vehicle/VehiclePicker';
import { ModelsView } from './models';
import { createOwner } from './terminal/owner-socket';
import { OwnerStatus } from './terminal/owner';
import { readTerminalAhead, TerminalView } from './terminal';
import { PowerView } from './power';
import { BackupView } from './backup';

function DeviceApp(props: { initial?: NonNullable<Awaited<ReturnType<typeof homeEntry>>> }) {
  const [selectedLocale, setLocale] = createSignal<Locale | undefined>(savedLocale());
  const [query, setQuery] = createSignal<string | PhoneSearch>();
  const hasTypedQuery = () => {
    const search = query();
    return typeof search === 'string' && !!search.trim();
  };
  const [noticesOpen, setNoticesOpen] = createSignal(false);
  const closeNotices = () => setNoticesOpen(false);
  function openNotices() {
    // The update tip can disappear. Give the dialog a persistent return target.
    document.querySelector<HTMLButtonElement>('.app-notifications')?.focus({ preventScroll: true });
    inbox.dismissError();
    setNoticesOpen(true);
  }
  function visit(href: string) {
    closeNotices();
    if (href === route().href) requestAnimationFrame(() => document.getElementById('main-content')?.focus());
    else nav.navigate(href);
  }
  const [settingsRestore, setSettingsRestore] = createSignal<Restoration>();
  const [foundSetting, setFoundSetting] = createSignal<string>();
  const [headerStatus, setHeaderStatus] = createSignal<string>();
  const [diagnosticsRestored, setDiagnosticsRestored] = createSignal(false);
  let focusLayout: ResizeObserver | undefined;
  const nav = createDeviceNavigation(createLayerHistory(), (next, restore, moved) => {
    focusLayout?.disconnect();
    setQuery(undefined);
    const settingsStep = next.page === 'settings' && route().page === 'settings';
    setSettingsRestore(settingsStep ? restore : undefined);
    const stockGroup = next.path === '/system/device' && route().path === next.path;
    const panelStep = isSystemHome(next) && isSystemHome(route());
    const driveStep = next.path === '/drive' && route().path === next.path;
    // The filter, the order and the player change under the control that was used.
    const logsStep = next.path === '/logs' && route().path === next.path && !!dashcam();
    const diagnosticsStep = next.path === '/system/diagnostics' && route().path === next.path;
    setDiagnosticsRestored(!!restore);
    const modelTab = models() && currentMenu(next).href === '/system/models';
    const inPlace = settingsStep || stockGroup || panelStep || driveStep || logsStep || diagnosticsStep || modelTab;
    const settle = () => {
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
    };
    // One level down or up slides on a phone, as the settings do.
    runRouteViewTransition(inPlace || moved ? null : classifyRouteTransition(route().href, next.href), () => {
      setRoute(next);
      closeNotices();
      if (inPlace && !restore?.search) return;
      if (!document.documentElement.dataset.routeTransition) return void requestAnimationFrame(settle);
      // The new page needs its place before the browser takes its picture.
      flush();
      settle();
    });
  });
  const [route, setRoute] = createSignal(nav.initial);
  const t = (key: Menu['labelKey']) => labels[locale()][key];
  const menu = () => currentMenu(route());
  const inSettings = () => route().page === 'settings';
  const system = () => isSystemHome(route());
  const advanced = () => route().path === gitToolsPath;
  const update = () => route().path === '/system/update' || advanced();
  const vehicle = () => route().path === '/system/vehicle';
  const vision = () => isVision(route());
  const power = () => route().path === '/system/danger';
  const models = () => route().path === modelsPath;
  const backup = () => route().path === '/system/backup';
  const fromIntro = () => route().href === '/system/vehicle?from=intro';
  const mount = () => route().path === '/system/diagnostics/mount';
  const obd = () => route().path === '/system/diagnostics/obd';
  const shift = () => route().path === '/system/diagnostics/shift';
  const bluetooth = () => route().path === '/system/diagnostics/bluetooth';
  const assistant = () => route().path === '/system/diagnostics/assistant';
  const diagnostics = () => route().path === '/system/diagnostics';
  const navigationDisplay = () => route().path === navigationDisplayPath;
  const needsSettings = () => inSettings() || navigationDisplay();
  // A finger on the link to the system page. Its readings start before the tap ends.
  const [towardSystem, setTowardSystem] = createSignal(false);
  // Settings are the largest answer. Read them before they are opened: once the first
  // page is there, and when a finger touches a link to them after a change.
  const [settingsAhead, setSettingsAhead] = createSignal(false);
  const settings = createSettingsSource(() => needsSettings() || bluetooth() || hasTypedQuery() || settingsAhead());
  const readSettingsAhead = () => { if (!settings.known()) setSettingsAhead(true); };
  const preferences = createPreferences(settings.capabilities);
  const locale = createMemo(() => {
    const lang = vision() && new URLSearchParams(route().href.split('?')[1]).get('lang');
    if (lang === 'ko' || lang === 'en') return lang;
    if (lang === 'zh') return 'zh-Hans';
    return selectedLocale() ?? defaultLocale(preferences.data()?.web_language);
  });
  const preferenceArea = createMemo(() => {
    const { path, href } = route();
    if (path !== '/logs') return;
    const params = new URLSearchParams(href.split('?')[1]);
    if (params.get('filter') === 'screen') return;
    return params.has('video') || params.get('filter') === 'dashcam' ? 'replay' : 'upload';
  });
  const dashcam = createMemo(() => {
    if (route().path !== '/logs') return;
    const params = new URLSearchParams(route().href.split('?')[1]);
    const features = settings.capabilities();
    if (!features) return;
    if (supportsFeature(features, 'read_screen_recordings')) return features;
    if (params.get('filter') !== 'screen' && supportsFeature(features, 'read_dashcam_routes')
      && supportsFeature(features, 'read_dashcam_segments')) return features;
  });
  const playback = () => !dashcam() && preferences.supported() && preferenceArea() === 'replay';
  const destination = () => route().page === 'navigation';
  const terminal = () => route().page === 'terminal';
  // Once opened, the terminal waits behind the other pages with its last screen.
  const terminalOpened = createMemo<boolean>(opened => !!opened || (terminal() && !!settings.capabilities()));
  const owner = createOwner(() => supportsFeature(settings.capabilities(), 'support_stream'), terminal, preferences);
  const driving = () => route().path === '/drive';
  const layout = createLayout(preferences);
  const accelerator = createAccelerator(settings.capabilities);
  const vehicles = createVehicleSource(createMemo(() => system() || towardSystem() ? settings.capabilities() : undefined));
  const updates = createUpdateSource(settings.capabilities);
  const soundEnabled = () => Boolean(preferences.data()?.web_sound_enabled);
  const stream = createDeviceStream(settings.capabilities, () => system() || diagnostics(), driving, soundEnabled, mount);
  const recording = createRecording(settings.capabilities, stream);
  const sound = createPlayback({
    stream, enabled: soundEnabled,
    supported: () => supportsFeature(settings.capabilities(), 'read_sound_config')
      && supportsFeature(settings.capabilities(), 'read_sound_asset')
      && supportsFeature(settings.capabilities(), 'stream'),
    volume: () => Number(preferences.data()?.web_sound_volume ?? 0),
  });
  const engine = createEngineSound({ volume: () => Number(preferences.data()?.web_sound_volume ?? 1) });
  const readsSystem = () => system() || towardSystem() || update() || diagnostics();
  const systemSource = createSystemSource(createMemo(() => readsSystem() ? settings.capabilities() : undefined), stream);
  const news = createNews(settings.capabilities, updates, () => {
    const data = systemSource.result();
    return !readsSystem() ? undefined : typeof data === 'object' ? data : 'reading';
  }, settings.snapshot);
  const inbox = createJobInbox(settings.capabilities, stream, noticesOpen, news, updates.refresh);
  const tip = createMemo(() => noticesOpen() ? undefined : currentTip(inbox));
  const pendingLabel = () => updates.count() ? updateLabels[locale()].pending(updates.count()) : undefined;
  const currentSettings = () => inSettings() ? settings.snapshot() : undefined;
  const title = () => {
    const { page, href } = route();
    const data = page === 'settings' && settings.snapshot();
    // Panels open over the system home. Its heading stays in place behind them.
    if (system()) return t('navSystem');
    if (dashcam()) return t(topMenu(route()).labelKey);
    return data ? settingsTitle(data, href, locale()) : t(menu().labelKey);
  };
  const parent = () => {
    if (system()) return;
    const up = parentMenu(menu()) ?? (inSettings() && route().href !== '/settings' ? topMenu(route()) : undefined);
    if (!up) return;
    return { href: up.href, title: t(up.href === '/system' ? 'systemBackToList' : up.href === '/system/diagnostics' ? 'toDiagnostics' : up.labelKey) };
  };
  const closeVehicle = () => {
    if (fromIntro()) location.replace('/intro');
    else nav.closePanel();
  };
  const [checked, setChecked] = createSignal(false);
  // Settings and system pages show the outline of what is coming. After a failed
  // lookup, the next one keeps its message and its button.
  const starting = () => !checked() && (inSettings() || route().page === 'system');
  const settingsStart = () => inSettings() && (starting() || settings.status() === 'settingsLoading' || settings.status() === 'settingsFailed');
  const loading = () => navigationDisplay() && settings.status() === 'settingsLoading';
  const menuList = () => !driving() && !dashcam() && !models() && !update() && !diagnostics() && submenu(menu()).length > 0;
  // For pages that appear only with the server's features. The others have their own outline.
  const outline = () => loading() || (starting() && !inSettings() && !system() && !models() && !menuList());
  const connectionLabel = () => {
    const status = settings.status();
    return needsSettings() && status ? t(status) : undefined;
  };
  const changeLocale = (value?: Locale) => {
    if (vision() && route().href !== visionPath) nav.navigate(visionPath, true);
    setLocale(value);
    rememberLocale(value);
    // Other browsers that never chose a language follow the last choice made on this device.
    const code = value === 'zh-Hans' ? 'zh' : value;
    if (code && preferences.writable() && preferences.data()?.web_language !== code) void preferences.save('web_language', code);
  };

  createEffect(settings.capabilities, syncClockOnce);
  createEffect(settings.capabilities, features => {
    if (!features) return;
    const timer = window.setTimeout(() => { if (!document.hidden && !driving()) readSettingsAhead(); }, 1500);
    return () => window.clearTimeout(timer);
  });
  createEffect(towardSystem, on => {
    if (!on) return;
    const timer = window.setTimeout(() => setTowardSystem(false), 1000);
    return () => window.clearTimeout(timer);
  });
  createEffect(() => settingsAhead() && (!!settings.snapshot() || settings.status() === 'settingsFailed' || settings.status() === 'settingsUnsupported'),
    done => { if (done) setSettingsAhead(false); });
  // The destination screen is a step of the navigation, and the window is named after the whole.
  const pageTitle = () => destination() ? t('systemNavi') : title();
  createEffect(() => ({ lang: locale(), title: pageTitle() }), value => {
    document.documentElement.lang = value.lang;
    document.title = value.title + ' · ' + t('appName');
  });

  const commands = createCommands({ settings, locale, navigate: href => nav.navigate(href) });

  onSettled(() => {
    const stopVoice = installVoice({ settings, locale, search: query, show: setQuery, navigate: href => nav.navigate(href) });
    function click(event: MouseEvent) {
      if (event.defaultPrevented || event.button !== 0 || event.altKey || event.ctrlKey || event.metaKey || event.shiftKey) return;
      // Native dialogs return focus to the element that was active when they opened.
      // WebKit can leave it on the page after a tap on a button.
      const invoker = event.target instanceof Element
        && event.target.closest<HTMLElement>(':is(button:enabled, a[href])[aria-haspopup="dialog"]');
      if (invoker && invoker !== document.activeElement && !document.querySelector('dialog[open]')) invoker.focus({ preventScroll: true });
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
      // A setting found by search shows in its list, where it can be changed right away.
      const setting = link.dataset.reveal ? link.pathname + link.search : undefined;
      const href = setting ? listOf(setting) : link.pathname + link.search;
      setFoundSetting(setting);
      if (back) nav.back(href);
      else nav.navigate(href, false, search);
    }
    function key(event: KeyboardEvent) {
      if (event.defaultPrevented || event.isComposing || event.altKey || event.shiftKey) return;
      if (event.target instanceof Element && event.target.closest('.terminal-screen')) return;
      if (!(event.ctrlKey || event.metaKey) || event.key.toLowerCase() !== 'k') return;
      event.preventDefault();
      // Keep the current editor or confirmation on top. In the search itself the
      // shortcut returns to the input without discarding the words.
      const dialog = document.querySelector('dialog[open]');
      if (dialog) {
        if (dialog.classList.contains('command-palette')) dialog.querySelector<HTMLInputElement>('input')?.focus();
        return;
      }
      if (document.activeElement === document.body) document.querySelector<HTMLElement>('.app-search')?.focus({ preventScroll: true });
      setQuery('');
    }
    function press(event: PointerEvent) {
      const href = event.target instanceof Element && event.target.closest('a[href^="/"]')?.getAttribute('href');
      if (!href) return;
      if (href.startsWith('/settings')) readSettingsAhead();
      else if (href === '/terminal') readTerminalAhead();
      else if (href === '/system') setTowardSystem(true);
    }
    document.addEventListener('pointerdown', press, { passive: true });
    document.addEventListener('click', click);
    document.addEventListener('keydown', key);
    return () => {
      document.removeEventListener('pointerdown', press);
      document.removeEventListener('click', click);
      document.removeEventListener('keydown', key);
      focusLayout?.disconnect();
      stopVoice();
      nav.dispose();
    };
  });

  return (
    <>
      <Shell workspace={driving() || terminal()} terminal={terminal()} activeKey={topMenu(route()).labelKey} pageTitle={pageTitle()} href={path => path}
        emblemSquareUrl={emblemSquareUrl} locale={locale()} locales={LOCALES} t={t}
        onChangeLocale={changeLocale} theme={themeMode()} onChangeTheme={setThemeMode}
        systemCount={updates.count()} systemCountLabel={pendingLabel()}
        status={<>
          <Show when={accelerator()?.connected && accelerator()}>{device =>
            <a class="app-gpu" href="/system/models" data-connected="true"
              aria-label={systemLabels[locale()].acceleratorHint(device().kind)}
              title={systemLabels[locale()].acceleratorHint(device().kind)}>{device().kind}</a>
          }</Show>
          <Show when={recording.active()}>
            <span class="app-rec">
              <IconRecord class="cw-icon cw-icon--sm" />
              <span class="app-rec__text" role="status" aria-label={toolsLabels[locale()].active}>{toolsLabels[locale()].rec}</span>
              <Show when={recording.elapsed()}>{elapsed =>
                <span role="timer" aria-label={toolsLabels[locale()].elapsed}>{elapsed()}</span>
              }</Show>
            </span>
          </Show>
        </>}
        notifications={<>
          <OwnerStatus owner={owner} locale={locale()} terminal={terminal()} />
          <Show when={inbox.supported()}>
            <span class="app-topbar__notifications">
              <NotificationButton label={notifications[locale()].title} unread={inbox.unread()} onOpen={openNotices}
                tip={tip() && notifications[locale()].tip[tip()!]} />
            </span>
          </Show>
        </>}
        setupHref="/intro" onOpenSearch={() => setQuery('')}>
        <Show when={terminalOpened() && settings.capabilities()}>{features =>
          <TerminalView shown={terminal()} locale={locale()} features={features()} owner={owner} />
        }</Show>
        <div hidden={terminal() && !!settings.capabilities()} class={driving() ? 'device-drive' : terminal() ? 'cw-page terminal-unavailable' : mount() ? 'cw-page mount-shell' : 'cw-page'}>
          <Show when={settingsStart()}>
            <SettingsStart failed={settings.status() === 'settingsFailed'} locale={locale()} loading={t('settingsLoading')} error={t('settingsFailed')} retry={settings.reload} />
          </Show>
          <Show when={!terminal() && !driving() && !dashcam() && !settingsStart()}>
            <Show when={currentSettings()} fallback={
              <Show when={parent()} fallback={
                <header class="cw-page-head"><h1 class="cw-page-head__title">{title()}</h1></header>
              }>{parent =>
                <DetailHeader title={title()} backLabel={parent().href === '/system' ? t('systemBackToList') : parent().title} back={parent().href}>
                  <Show when={headerStatus()}>
                    <span class="cw-supporting-text detail-header__meta" role="status">{headerStatus()}</span>
                  </Show>
                </DetailHeader>
              }</Show>
            }>{data => <SettingsView snapshot={data()} href={route().href} locale={locale()} save={settings.save} saveUnit={settings.saveUnit}
              features={settings.capabilities()} tools={settings.tools} catalog={settings.catalog} profiles={settings.profiles} navigate={nav.navigate}
              found={foundSetting()} onFound={() => setFoundSetting(undefined)}
              restore={settingsRestore()} closePanel={nav.closePanel} />}</Show>
          </Show>
          <Show keyed when={dashcam()}>{features =>
            <LogsView title={title()} locale={locale()} features={features} source={preferences} inbox={inbox}
              href={route().href} navigate={nav.navigate} />
          }</Show>
          <Show when={driving()}>
            <DriveView title={title()} locale={locale()} features={settings.capabilities()} source={preferences}
              layout={layout} stream={stream} recording={recording} sound={sound}
              link={new URLSearchParams(route().href.split('?')[1]).get('panel')} takeLink={() => nav.navigate('/drive', true)} />
          </Show>
          <ConnectionStatus initial={props.initial} locale={locale()} onCapabilities={settings.setCapabilities}
            hideConnected={terminal() || driving() || !!dashcam() || destination() || mount() || obd() || shift() || bluetooth() || diagnostics() || (needsSettings() && !!settings.snapshot()) || settingsStart() || loading()
              || assistant() || models() || power() || backup() || system() || update() || playback()
              || (preferenceArea() === 'upload' && preferences.supported()) || route().path === '/system/device'} connectedLabel={connectionLabel()}
              hideChecking={starting()} onChecked={() => setChecked(true)} />
          <Show when={update() && settings.capabilities()}>
            <UpdateView source={updates} systemSource={systemSource} locale={locale()} features={settings.capabilities()} advanced={advanced()} />
          </Show>
          <Show when={destination()}>
            <DestinationView locale={locale()} features={settings.capabilities()} />
          </Show>
          <Show when={mount() && settings.capabilities()}>{features =>
            <MountView locale={locale()} features={features()} stream={stream} onStatus={setHeaderStatus} />
          }</Show>
          <Show when={obd() && settings.capabilities()}>{features =>
            <ObdView locale={locale()} features={features()} />
          }</Show>
          <Show when={shift()}><ShiftView locale={locale()} engine={engine} /></Show>
          <Show when={bluetooth() && settings.capabilities()}>{features =>
            <BluetoothView locale={locale()} features={features()}
              car={new URLSearchParams(route().href.split('?')[1]).get('mode') === 'car'}
              snapshot={settings.snapshot()} save={settings.save} onStatus={setHeaderStatus} />
          }</Show>
          <Show when={assistant() && settings.capabilities()}>{features =>
            <AssistantView locale={locale()} features={features()} commands={commands} onStatus={setHeaderStatus} />
          }</Show>
          <Show when={diagnostics() && settings.capabilities()}>{features =>
            <DiagnosticsView locale={locale()} features={features()} href={route().href}
              restored={diagnosticsRestored()} navigate={nav.navigate} />
          }</Show>
          <Show when={navigationDisplay() && settings.snapshot()}>{data =>
            <NavigationDisplay locale={locale()} snapshot={data()} save={settings.save} />
          }</Show>
          <Show when={backup()}>
            <BackupView locale={locale()} features={settings.capabilities()} trackRestore={settings.trackBatch} />
          </Show>
          <Show when={power() && settings.capabilities()}>{features =>
            <PowerView locale={locale()} features={features()} />
          }</Show>
          <Show when={models()}>
            <ModelsView locale={locale()} features={settings.capabilities()} open={href => nav.navigate(href)}
              panel={vision() ? 'onnx' : route().href === '/system/models?panel=gpu' ? 'gpu' : 'library'} />
          </Show>
          <Show when={route().path === '/system/device' && settings.capabilities()}>
            <StockView href={route().href} locale={locale()} features={settings.capabilities()} navigate={nav.navigate} changeLocale={changeLocale} />
          </Show>
          <Show when={outline()}><LoadingRows label={navigationDisplay() ? t('settingsLoading') : systemLabels[locale()].loading} /></Show>
          <Show when={system()} fallback={<>
            <Show when={menuList()}><MenuList entries={submenu(menu())} t={t} /></Show>
            <Show when={playback()}>
              <PlaybackPreferences source={preferences} locale={locale()} drive={false} />
            </Show>
            <Show when={!dashcam() && preferenceArea() === 'upload' && settings.capabilities()}>{features =>
              <UploadPreference locale={locale()} features={features()} />
            }</Show>
          </>}>
            <SystemHome locale={locale()} t={t} features={settings.capabilities()} source={systemSource}
              vehicle={vehicles} accelerator={accelerator()}
              updateLabel={updates.count() ? updateLabels[locale()].pendingUpdate : undefined}
              starting={starting()} infoOpen={route().href === infoHref} showInfo={() => nav.navigate(infoHref)} closeInfo={nav.closePanel} />
            <VehiclePicker open={vehicle() && !!settings.capabilities()} locale={locale()} features={settings.capabilities()}
              source={vehicles} close={closeVehicle} />
          </Show>
        </div>
      </Shell>
      <Show when={inbox.supported() && noticesOpen()}>
        <JobCenter inbox={inbox} settings={settings.snapshot()} locale={locale()} close={closeNotices} visit={visit} />
      </Show>
      <MenuSearch query={query()} change={setQuery} locale={locale()} features={settings.capabilities()}
        snapshot={settings.snapshot()} settingsStatus={settings.status()} reloadSettings={settings.reload} />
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
