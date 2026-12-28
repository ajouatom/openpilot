import { isMenuTarget, modelsPath } from './menus.ts';

export type DevicePage = 'drive' | 'navigation' | 'logs' | 'settings' | 'system' | 'terminal';
export type DeviceRoute = { page: DevicePage; path: string; href: string };

export const legacyMenus = new Map([['carrot', '/drive'], ['setting', '/settings'], ['tools', '/system'], ['logs', '/logs']]);
const identifier = /^[a-zA-Z0-9_-]{1,128}$/;

// Only forward known page selectors. In particular, never round-trip a session,
// search string, action, redirect target or arbitrary hash in history entries.
export function resolveRoute(href: string, start: string): DeviceRoute | undefined {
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
  function keepMenu(key: string) {
    const value = read(key);
    if (value && isMenuTarget(path + '?' + key + '=' + value)) selectors.set(key, value);
  }
  const replay = /^\/(?:drive|logs)\/replay\/([a-zA-Z0-9_-]{1,128})$/.exec(path);
  if (replay) path = '/logs';
  let page: DevicePage;
  if (path === '/xiaoge' || (path === modelsPath && read('panel') === 'onnx')) {
    page = 'system';
    path = modelsPath;
    selectors.set('panel', 'onnx');
    keep('lang', /^(ko|en|zh)$/);
  } else if (path === '/logs' || /^\/logs\/trips\/[a-zA-Z0-9_-]{1,128}$/.test(path)) {
    page = 'logs';
    keepMenu('filter');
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
    if (path === '/settings' && !selectors.has('group')) keep('profile', identifier);
    keep('item', identifier);
    if (path === '/settings' && !selectors.size) {
      if (!params.has('profiles')) keepMenu('panel');
      if (!params.has('panel')) keepMenu('profiles');
    }
  } else if (isMenuTarget(path)) {
    page = path.split('/')[1] as DevicePage;
    if (path === '/system') keepMenu('panel');
    if (path === '/drive') keep('panel', /^(layout|destination|billing)$/);
    if (path === '/navigation') keepMenu('from');
    if (path === '/system/device') keepMenu('group');
    if (path === '/system/vehicle') keep('from', /^intro$/);
    if (path === modelsPath) keep('panel', /^(library|gpu)$/);
    if (path === '/system/diagnostics') keepMenu('focus');
    if (path === '/system/diagnostics/bluetooth') keep('mode', /^car$/);
  } else return;
  const search = selectors.toString();
  return { page, path, href: search ? path + '?' + search : path };
}
