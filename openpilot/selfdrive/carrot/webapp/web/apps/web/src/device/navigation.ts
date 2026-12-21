export type DevicePage = 'drive' | 'navigation' | 'logs' | 'settings' | 'system' | 'terminal';
export type DeviceRoute = { page: DevicePage; path: string; href: string };

type LayerHistory = {
  listen(): () => void;
  navigate(write: () => void): void;
};

export const auditHref = '/settings?panel=fingerprint';
const lastPageKey = 'cw-device-last-page-v1';
const topMenus = new Set(['/drive', '/logs', '/settings', '/system']);
const legacyMenus = new Map([['carrot', '/drive'], ['setting', '/settings'], ['tools', '/system'], ['logs', '/logs']]);
const systemPaths = new Set([
  '/system', '/system/update', '/system/update/git', '/system/models', '/system/backup', '/system/danger',
  '/system/diagnostics', '/system/diagnostics/obd', '/system/diagnostics/bluetooth', '/system/diagnostics/assistant',
  '/system/device', '/system/navigation', '/system/vehicle',
]);
const identifier = /^[a-zA-Z0-9_-]{1,128}$/;

// Only forward known page selectors. In particular, never round-trip a session,
// search string, action, redirect target or arbitrary hash in history entries.
function resolveRoute(href: string, start: string): DeviceRoute | undefined {
  const [address, hash] = href.split('#', 2);
  const entry = address.split('?')[0];
  const root = entry === '' || entry === '/' || entry === '/index.html';
  const link = root && hash && hash !== '/' ? (hash.startsWith('/') ? hash : '/' + hash) : address;
  const query = link.indexOf('?');
  const raw = query < 0 ? link : link.slice(0, query);
  if (raw.includes('//')) return;
  const params = new URLSearchParams(query < 0 ? '' : link.slice(query + 1));
  const read = (key: string) => {
    const values = params.getAll(key);
    return values.length === 1 ? values[0] : '';
  };
  let path = raw.replace(/\/$/, '');
  if (!path || path === '/index.html') {
    const page = read('page');
    if (!identifier.test(page)) return resolveRoute(start, start);
    path = '/' + page;
  }
  if (!path.startsWith('/')) return;
  path = legacyMenus.get(path.slice(1)) ?? path;
  if (path === '/navigation.html') path = '/navigation';
  if (path === '/system/terminal') path = '/terminal';
  if (path === '/system' && read('panel') === 'vehicle') path = '/system/vehicle';
  if (path === '/system/display' || path === '/system/preferences') path = '/system';
  if (path === '/system/web') {
    if (read('tab') === 'upload') return { page: 'system', path: '/system/diagnostics', href: '/system/diagnostics?focus=upload' };
    path = read('tab') === 'navigation' ? '/system/navigation' : '/system';
  }
  if (path === '/system/device') {
    if (read('group') === 'display') path = '/system';
    if (read('group') === 'navigation') path = '/system/navigation';
  }

  const selectors = new URLSearchParams();
  function keep(key: string, allowed: RegExp) {
    const value = read(key);
    if (allowed.test(value)) selectors.set(key, value);
  }
  const replay = /^\/(?:drive|logs)\/replay\/([a-zA-Z0-9_-]{1,128})$/.exec(path);
  if (replay) path = '/logs';
  let page: DevicePage;
  if (path === '/logs' || /^\/logs\/trips\/[a-zA-Z0-9_-]{1,128}$/.test(path)) {
    page = 'logs';
    keep('filter', /^(screen|dashcam)$/);
    keep('sort', /^(oldest|newest)$/);
    if (replay) selectors.set('video', replay[1]);
    else keep('video', identifier);
    if (selectors.has('video')) {
      keep('analysis', /^1$/);
      keep('at', /^\d{1,6}(?:\.\d{1,6})?$/);
    }
  } else if (path === '/settings' || /^\/settings\/[a-zA-Z0-9_-]{1,128}$/.test(path)) {
    page = 'settings';
    keep('group', identifier);
    keep('item', identifier);
    if (path === '/settings' && !selectors.size) keep('panel', /^fingerprint$/);
  } else if (systemPaths.has(path)) {
    page = 'system';
    if (path === '/system/device') keep('group', /^(device|network|toggles|software|developer)$/);
    if (path === '/system/vehicle') keep('from', /^intro$/);
    if (path === '/system/models') keep('panel', /^(library|onnx|gpu)$/);
    if (path === '/system/diagnostics') keep('focus', /^(upload|ssh-keys|mapbox-token|system-console|tmux-capture|tmux-send|time-sync)$/);
  } else if (path === '/drive') page = 'drive';
  else if (path === '/navigation') page = 'navigation';
  else if (path === '/terminal') page = 'terminal';
  else return;
  const search = selectors.toString();
  return { page, path, href: search ? path + '?' + search : path };
}

export function createDeviceNavigation(
  layers: LayerHistory,
  onChange: (route: DeviceRoute) => void,
  browser: Pick<Window, 'history' | 'location' | 'localStorage' | 'addEventListener' | 'removeEventListener'> = window,
) {
  const { history, location } = browser;
  let start = '/settings';
  try {
    const saved = browser.localStorage.getItem(lastPageKey)
      ?? legacyMenus.get(browser.localStorage.getItem('carrot_web_last_page') ?? '');
    if (saved && topMenus.has(saved)) start = saved;
  } catch { /* Private browsing may disable storage. */ }

  function remember({ page }: DeviceRoute) {
    const menu = page === 'navigation' ? '/drive' : '/' + page;
    if (!topMenus.has(menu)) return;
    start = menu;
    try { browser.localStorage.setItem(lastPageKey, menu); } catch { /* Session only. */ }
  }

  function readLocation() {
    const href = location.pathname + location.search + location.hash;
    const route = resolveRoute(href, start) ?? { page: 'settings' as const, path: '/settings', href: '/settings' };
    if (route.href !== href) history.replaceState(history.state, '', route.href);
    return route;
  }

  const initial = readLocation();
  remember(initial);
  let current = initial;
  let disposed = false;
  function change(next: DeviceRoute) {
    // A layer guard pop has the same URL. Leave focus to the dismissing dialog.
    if (current.href === next.href) return;
    current = next;
    remember(next);
    onChange(next);
  }
  const stopLayers = layers.listen();
  const pop = () => change(readLocation());
  browser.addEventListener('popstate', pop);
  function navigate(href: string, replace = false) {
    const next = resolveRoute(href, start);
    if (!next || disposed) return;
    layers.navigate(() => {
      if (disposed || current.href === next.href) return;
      if (replace) history.replaceState(null, '', next.href);
      else history.pushState(next.href === auditHref && current.page === 'settings' ? { audit: true } : null, '', next.href);
      change(next);
    });
  }
  function dispose() {
    disposed = true;
    browser.removeEventListener('popstate', pop);
    stopLayers();
  }
  function closeAudit() {
    if (disposed || current.href !== auditHref) return;
    if (history.state?.audit) history.back();
    else navigate('/settings', true);
  }
  return { initial, navigate, closeAudit, dispose };
}
