import { Loading, createEffect, createSignal, onSettled } from 'solid-js';
import { useLocation, useNavigate, type RouteSectionProps } from '@solidjs/router';
import { Spinner } from '@carrot/ui';
import { LoadingDelay } from '@/shared/ui/loading';
import { t } from '@/shared/i18n';
import { loadSystem } from '@/entities/system';
import { currentVehicle } from '@/entities/vehicle';
import { loadSettings, setSettingsBrand } from '@/entities/settings-catalog';
import { classifyRouteTransition, finishRouteViewTransition, runRouteViewTransition, saveListPosition } from '@/shared/navigation';
import { rememberPage } from './start-page';
import { AppShell } from '@/widgets/app-shell';
import { CommandPalette } from '@/widgets/command-palette';

export function AppFrame(props: RouteSectionProps) {
  const [paletteOpen, setPaletteOpen] = createSignal(false);
  const location = useLocation();
  const navigate = useNavigate();
  createEffect(() => location.pathname, rememberPage);
  createEffect(() => currentVehicle().brand, (brand) => setSettingsBrand(brand));

  onSettled(() => {
    void loadSettings();
    void loadSystem();
    const onKeyDown = (event: KeyboardEvent) => {
      if (event.defaultPrevented || event.isComposing || event.altKey || event.shiftKey) return;
      if (!(event.ctrlKey || event.metaKey) || event.key.toLowerCase() !== 'k') return;
      event.preventDefault();
      // Keep the current editor or confirmation on top. A repeated shortcut in
      // search returns to the existing input without discarding the query.
      const dialog = document.querySelector('dialog[open]');
      if (dialog) {
        if (dialog.classList.contains('command-palette')) dialog.querySelector<HTMLInputElement>('input[type="search"]')?.focus();
        return;
      }
      if (document.activeElement === document.body) {
        document.querySelector<HTMLElement>('.app-search')?.focus({ preventScroll: true });
      }
      setPaletteOpen(true);
    };
    const onAppClick = (event: MouseEvent) => {
      if (
        event.defaultPrevented ||
        event.button !== 0 ||
        event.metaKey ||
        event.ctrlKey ||
        event.shiftKey ||
        event.altKey
      ) {
        return;
      }
      const target = event.target as HTMLElement | null;
      // Native dialogs restore focus to the element active at showModal().
      // WebKit may leave focus on the page after a tap on a button or video link.
      const invoker = target?.closest<HTMLElement>(':is(button:enabled, a[href])[aria-haspopup="dialog"]');
      if (invoker && invoker !== document.activeElement) invoker.focus({ preventScroll: true });
      const anchor = target?.closest<HTMLAnchorElement>('a[href^="#/"]');
      // Some anchors save richer list state and start playback in their own handler.
      if (!anchor || anchor.hasAttribute('data-managed-navigation') || anchor.target === '_blank' || anchor.hasAttribute('download')) return;

      const rawHref = anchor.getAttribute('href');
      if (!rawHref || !rawHref.startsWith('#/')) return;
      const nextPath = rawHref.slice(1);
      const kind = classifyRouteTransition(location.pathname, nextPath);
      if (!kind) {
        finishRouteViewTransition();
        return;
      }

      event.preventDefault();
      event.stopPropagation();
      if (kind === 'pop' && window.history.state?.listPath === nextPath) {
        // hashHistory also animates browser Back. Pop the matching entry once.
        navigate(-1);
        return;
      }
      const key = anchor.dataset.listKey;
      if (kind === 'push' && key) {
        const listPath = location.pathname;
        saveListPosition(key);
        runRouteViewTransition(kind, () => navigate(nextPath, { state: { listPath } }));
        return;
      }
      runRouteViewTransition(kind, () => navigate(nextPath));
    };

    const closeSearch = () => setPaletteOpen(false);
    window.addEventListener('hashchange', closeSearch);
    window.addEventListener('keydown', onKeyDown);
    document.addEventListener('click', onAppClick, true);
    return () => {
      window.removeEventListener('hashchange', closeSearch);
      window.removeEventListener('keydown', onKeyDown);
      document.removeEventListener('click', onAppClick, true);
    };
  });

  return (
    <>
      <AppShell onOpenSearch={() => setPaletteOpen(true)}>
        <Loading fallback={
          <LoadingDelay>
            <p class="cw-supporting-text" role="status"><Spinner size="sm" /> {t('pageLoading')}</p>
          </LoadingDelay>
        }>{props.children}</Loading>
      </AppShell>
      <CommandPalette open={paletteOpen()} onClose={() => setPaletteOpen(false)} />
    </>
  );
}
