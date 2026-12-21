import { auditHref, infoHref, profilesHref, rememberedMenus, topMenu } from './menus.ts';
import { legacyMenus, resolveRoute, type DeviceRoute, type DeviceTarget } from './routes.ts';

export { auditHref, infoHref, profilesHref };
export type { DeviceRoute, DevicePage } from './routes.ts';

type LayerHistory = {
  listen(): () => void;
  navigate(write: () => void): void;
};

// Only store canonical, in-app destinations. Search text, drafts and dialog
// contents stay out of both the browser history and last-menu storage.
export type Restoration = { link: string; scroll: number; search: boolean; notification?: string | null };
type Visit = Restoration & { href: string; from: string };
type Browser = Pick<Window, 'history' | 'location' | 'localStorage' | 'scrollY' | 'addEventListener' | 'removeEventListener'>;
const lastPageKey = 'cw-device-last-page-v1';

// Null returns to the update notice. A job link retains only its identifier.
function restoration({ link, scroll, search, notification }: Restoration): Restoration {
  const result: Restoration = { link, scroll, search };
  if (!search && (notification === null || (typeof notification === 'string' && /^[a-zA-Z0-9_-]{1,128}$/.test(notification)))) {
    result.notification = notification;
  }
  return result;
}

export function createDeviceNavigation(
  layers: LayerHistory,
  onChange: (route: DeviceRoute, restore?: Restoration) => void,
  browser: Browser = window,
) {
  const { history, location } = browser;
  let start = '/settings';
  try {
    const saved = browser.localStorage.getItem(lastPageKey)
      ?? legacyMenus.get(browser.localStorage.getItem('carrot_web_last_page') ?? '');
    if (saved && rememberedMenus.has(saved)) start = saved;
  } catch { /* Private browsing may disable storage. */ }

  function remember(route: DeviceRoute) {
    const menu = topMenu(route).href;
    if (!rememberedMenus.has(menu)) return;
    start = menu;
    try { browser.localStorage.setItem(lastPageKey, menu); } catch { /* Session only. */ }
  }

  function readLocation() {
    const href = location.pathname + location.search + location.hash;
    const route = resolveRoute(href, start) ?? resolveRoute('/settings', start)!;
    if (route.href !== href) history.replaceState(history.state, '', route.href);
    return route;
  }

  let visit: Visit | undefined;
  function withOrigin(route: DeviceTarget): DeviceRoute {
    const entry = history.state?.cwVisit;
    const from = entry?.href === route.href && typeof entry.from === 'string'
      ? resolveRoute(entry.from, start) : undefined;
    visit = from && from.href === entry.from && from.href !== route.href
      && typeof entry.link === 'string' && resolveRoute(entry.link, start)?.href === entry.link
      && Number.isFinite(entry.scroll) && typeof entry.search === 'boolean'
      ? { href: route.href, from: from.href, ...restoration(entry) } : undefined;
    return visit ? { ...route, previous: from } : route;
  }

  const initial = withOrigin(readLocation());
  remember(initial);
  let current = initial;
  let disposed = false;
  let returning = false;
  function change(next: DeviceTarget, restore?: Restoration) {
    // A layer guard pop has the same URL. Leave focus to the dismissing dialog.
    if (current.href === next.href) return;
    current = withOrigin(next);
    remember(current);
    onChange(current, restore);
  }
  const stopLayers = layers.listen();
  function pop() {
    returning = false;
    const next = readLocation();
    const restore = visit?.from === next.href ? restoration(visit) : undefined;
    change(next, restore);
  }
  browser.addEventListener('popstate', pop);

  function returnToOrigin() {
    returning = true;
    history.back();
  }

  function navigate(href: string, replace = false, search = false, notification?: string | null) {
    const next = resolveRoute(href, start);
    if (!next || disposed) return;
    layers.navigate(() => {
      if (disposed || returning || current.href === next.href) return;
      if (replace) {
        // Switching back to the group we searched from must not duplicate it.
        if (visit?.from === next.href) return returnToOrigin();
        // Tab changes preserve the link that originally opened the screen.
        history.replaceState(visit ? { cwVisit: { ...visit, href: next.href } } : null, '', next.href);
      } else {
        const cwVisit: Visit = {
          href: next.href, from: current.href,
          ...restoration({ link: next.href, scroll: browser.scrollY ?? 0, search, notification }),
        };
        history.pushState({ cwVisit }, '', next.href);
      }
      change(next);
    });
  }

  function back(fallback: string) {
    if (disposed || returning) return;
    const departing = current;
    layers.navigate(() => {
      if (disposed || returning || departing !== current) return;
      if (visit) {
        returnToOrigin();
      } else {
        // Direct links have no known in-app predecessor. Leave external Back alone.
        const parent = resolveRoute(fallback, start);
        if (!parent || parent.href === current.href) return;
        history.replaceState(null, '', parent.href);
        change(parent);
      }
    });
  }
  function closePanel() {
    if (current.href === infoHref) back('/system');
    else if (current.href === profilesHref || current.href === auditHref) back('/settings');
  }
  function dispose() {
    disposed = true;
    browser.removeEventListener('popstate', pop);
    stopLayers();
  }
  return { initial, navigate, back, closePanel, dispose, fromNotification: () => visit?.notification !== undefined };
}
