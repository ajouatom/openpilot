import { auditHref, infoHref, profilesHref, rememberedMenus, topMenu } from './menus.ts';
import { legacyMenus, resolveRoute, type DeviceRoute } from './routes.ts';

export { auditHref, infoHref, profilesHref };
export const vehiclePath = '/system/vehicle';
/** Device info and the vehicle picker are dialogs over this screen, each with its own address. */
export const isSystemHome = ({ path }: DeviceRoute) => path === '/system' || path === vehiclePath;
export type { DeviceRoute, DevicePage } from './routes.ts';

type LayerHistory = {
  listen(): () => void;
  navigate(write: () => void): void;
};

// Only store canonical, in-app destinations. Search text, drafts and dialog
// contents stay out of both the browser history and last-menu storage.
export type Restoration = { link: string; scroll: number; search: boolean };
type Visit = Restoration & { href: string; from: string };
type Browser = Pick<Window, 'history' | 'location' | 'localStorage' | 'scrollY' | 'addEventListener' | 'removeEventListener'>;
const lastPageKey = 'cw-device-last-page-v1';

export function createDeviceNavigation(
  layers: LayerHistory,
  /** `moved` is set when the browser has already animated its own Back gesture. */
  onChange: (route: DeviceRoute, restore?: Restoration, moved?: boolean) => void,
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
  function withOrigin(route: DeviceRoute): DeviceRoute {
    const entry = history.state?.cwVisit;
    const from = entry?.href === route.href && typeof entry.from === 'string'
      ? resolveRoute(entry.from, start) : undefined;
    visit = from && from.href === entry.from && from.href !== route.href
      && typeof entry.link === 'string' && resolveRoute(entry.link, start)?.href === entry.link
      && Number.isFinite(entry.scroll) && typeof entry.search === 'boolean'
      ? { href: route.href, from: from.href, link: entry.link, scroll: entry.scroll, search: entry.search } : undefined;
    return route;
  }

  const initial = withOrigin(readLocation());
  remember(initial);
  let current = initial;
  let disposed = false;
  let returning = false;
  function change(next: DeviceRoute, restore?: Restoration, moved = false) {
    // A layer guard pop has the same URL. Leave focus to the dismissing dialog.
    if (current.href === next.href) return;
    current = withOrigin(next);
    remember(current);
    onChange(current, restore, moved);
  }
  const stopLayers = layers.listen();
  function pop(event?: PopStateEvent) {
    returning = false;
    const next = readLocation();
    const restore = visit?.from === next.href ? { link: visit.link, scroll: visit.scroll, search: visit.search } : undefined;
    change(next, restore, !!event?.hasUAVisualTransition);
  }
  browser.addEventListener('popstate', pop);

  function returnToOrigin() {
    returning = true;
    history.back();
  }

  function navigate(href: string, replace = false, search = false) {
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
        const cwVisit: Visit = { href: next.href, from: current.href, link: next.href, scroll: browser.scrollY ?? 0, search };
        history.pushState({ cwVisit }, '', next.href);
      }
      change(next);
    });
  }

  /** The header's Back always leads to the list this screen belongs to. */
  function back(parent: string) {
    if (disposed || returning) return;
    const departing = current;
    layers.navigate(() => {
      if (disposed || returning || departing !== current) return;
      const target = resolveRoute(parent, start);
      if (!target || target.href === current.href) return;
      if (visit?.from === target.href) return returnToOrigin();
      // Direct links have no known in-app predecessor. Leave external Back alone.
      if (!visit) {
        history.replaceState(null, '', target.href);
        return change(target);
      }
      const cwVisit: Visit = { href: target.href, from: current.href, link: target.href, scroll: 0, search: false };
      history.pushState({ cwVisit }, '', target.href);
      change(target);
    });
  }
  function closePanel() {
    if (current.href === infoHref || current.path === vehiclePath) navigate('/system', true);
    else if (current.href === profilesHref || current.href === auditHref) navigate('/settings', true);
    // A setting opens over its list.
    else if (current.page === 'settings') navigate(current.href.replace(/[?&]item=[^&]*/, ''), true);
  }
  function dispose() {
    disposed = true;
    browser.removeEventListener('popstate', pop);
    stopLayers();
  }
  return { initial, navigate, back, closePanel, dispose };
}
