import { relative, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';

const root = fileURLToPath(new URL('..', import.meta.url));
const deviceModules = /^(?:packages\/(?:device-entry|protocol)\/|apps\/(?:web|intro)\/src\/device\/)/;
const handoffModules = /^apps\/web\/src\/handoff\//;
const guestModules = /^apps\/web\/src\/device\/guest(?:\.html$|\/)/;
// A guest watches the same terminal. It never gets the owner's connections.
const guestTerminal = /^apps\/web\/src\/(?:device\/terminal\/(?:(?:view|typing|keystrokes|touch-scroll|renderer-style|draft)\.ts|typing-pill\.(?:tsx|css)|terminal\.css)|widgets\/terminal\/(?:presentation\.tsx|terminal\.css)|shared\/ui\/scroll-strip\/(?:index\.ts|ScrollStrip\.tsx|scroll-strip\.css))$/;
const shared = /^(?:packages\/(?:brand|ui|tokens)\/|catalog\/maker\.ts$)/;
// Only presentation, unit formatting, translations and history may be shared with the demo app.
// The layout model and controlled view entry points are shared, not their demo adapters.
const logsView = /^apps\/web\/src\/(?:shared\/ui\/(?:screen-card\/(?:index\.ts|ScreenCard\.tsx)|logs-state\/(?:index\.ts|LogsState\.tsx)|loading\/(?:index\.ts|Loading\.tsx|loading\.css))|entities\/logs\/(?:presentation|format|playback)\.ts|pages\/logs\/(?:(?:logs|replay)\.css|ui\/(?:logs-record-card|logs-tabbar|log-video-player|log-transfer)\.css))$/;
const terminalView = /^apps\/web\/src\/(?:entities\/terminal\/options\.ts|widgets\/terminal\/(?:presentation\.tsx|terminal\.css)|shared\/ui\/scroll-strip\/(?:index\.ts|ScrollStrip\.tsx|scroll-strip\.css))$/;
// The device's own drive screen: its drawing module, the same for recordings, and its font.
const onroad = /^(?:\.\.\/\.\.\/vision\/out\/carrot_(?:vision|replay)\.wasm|\.\.\/\.\.\/\.\.\/ui\/onroad_native\/assets\/fonts\/PretendardVariable\.ttf)$/;
const driveView = /^apps\/web\/src\/(?:entities\/web-settings\/(?:model|layout|types)\.ts|features\/configure-drive-layout\/(?:(?:presentation|content-labels|drive-divider)\.ts|ui\/(?:Drive(?:Layout(?:Dialog|Preview|Section)|AreaFields)\.tsx|drive-layout\.css))|widgets\/drive-workspace\/(?:(?:tools|presentation|drive-fullscreen|drive-ambient)\.ts|(?:DriveSurface|DriveDock|DriveBlank|insights)\.tsx|drive-(?:workspace|live)\.css)|pages\/drive\/drive-page\.css|features\/select-destination\/destination-picker\.css|widgets\/command-palette\/command-palette\.css|shared\/lib\/(?:drive-copy|stage-controls)\/index\.ts)$/;
const presentation = /^apps\/web\/src\/(?:app\/(?:app\.css|bootstrap\.ts)$|shared\/(?:ui\/(?:shell|detail-header|device-info|disclosure-row|preference-row|setting-detail|setting-row|system-card|training-guide)\/|ui\/notification\/(?:index\.ts|NotificationRow\.tsx|notification-center\.css)$|ui\/update\/(?:index\.ts|GitDetails\.tsx|update\.css)$|ui\/system-row\/(?:index\.ts|SystemRow\.tsx)$|ui\/loading\/(?:index\.ts|Loading\.tsx|loading\.css)$|lib\/stock-copy\/(?:index\.ts|languages\.json)$|(?:brand|theme|lib\/(?:shell-copy|notification-copy|calibration-copy|toast|transition|layer-history|setting-units|setting-controls|vehicle-search))\/index\.ts$))/;

// Examine resolved modules, even if the compiler would discard their exports.
export function checkModule(mode, path) {
  if (mode === 'handoff') {
    if (handoffModules.test(path) || shared.test(path)) return;
  } else if (mode === 'guest') {
    if (guestModules.test(path) || shared.test(path) || guestTerminal.test(path)) return;
  } else if (mode === 'device' && !guestModules.test(path)) {
    // The setup wizard shares only the visual template, never the mock state or router.
    if (/^apps\/intro\/src\/(?:app\/app\.css|pages\/intro\/intro\.css|shared\/i18n\/messages\.ts|shared\/brand\/index\.ts|shared\/ui\/(?:Brand|icons)\.tsx|features\/intro\/(?:presentation\.ts|components\/OptionCard\.tsx))$/.test(path)) return;
    // The voice assistant is the installed web's own.
    if (/^\.\.\/\.\.\/web\/src\/features\/tools\/(?:assistant(?:_[a-z]+)?|local_voice|spoken_setting)\.js$/.test(path)) return;
    if (onroad.test(path) || path === '../../../assets/offroad/fcc.html') return;
    if (shared.test(path) || deviceModules.test(path) || presentation.test(path) || driveView.test(path) || terminalView.test(path) || logsView.test(path)) return;
    // Only the offline image adapter is shared. Device backup formats are handled by Rust.
    if (path.startsWith('apps/web/src/shared/lib/backup-image/')) return;
    if (path === 'apps/web/src/shared/lib/bluetooth-copy/index.ts' || path === 'apps/web/src/pages/bluetooth/bluetooth.css') return;
    // Only pure menu definitions may cross the two entry points. The demo router stays out.
    if (path === 'apps/web/src/shared/ui/shell-menu/index.ts' || path === 'apps/web/src/shared/navigation/paths.ts'
      || path === 'apps/web/src/shared/navigation/routeTransition.ts') return;
  } else if (mode === 'demo' && !deviceModules.test(path) && !handoffModules.test(path)) {
    return;
  }
  throw new Error('Unexpected ' + mode + ' dependency: ' + path);
}

export function bundleGuard(mode) {
  if (!['device', 'demo', 'guest', 'handoff'].includes(mode)) throw new Error('Specify demo, device, guest or handoff explicitly');
  return {
    name: 'carrot-build-boundary',
    apply: 'build',
    config() {
      // Never expose arbitrary VITE_* variables to a review or device bundle.
      return { envDir: false, envPrefix: [] };
    },
    generateBundle() {
      for (const id of this.getModuleIds()) {
        if (id.startsWith('\0') || id.startsWith('vite:')) continue;
        const path = relative(root, resolve(id.split('?')[0])).split(sep).join('/');
        if (path.startsWith('node_modules/') || path.includes('/node_modules/')) continue;
        checkModule(mode, path);
      }
    },
  };
}
