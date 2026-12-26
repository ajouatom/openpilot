import { lazy, onSettled, type Component } from 'solid-js';
import { Button } from '@carrot/ui';
import { t } from '@/shared/i18n';

// Hash navigation can outlive a deployment. Only refresh automatically when
// the server actually points at a new entry script, never for an offline tab.
async function entryChanged(signal: AbortSignal) {
  const selector = 'script[type="module"][src]';
  const current = document.querySelector(selector)?.getAttribute('src');
  if (!current) return false;
  try {
    const response = await fetch(location.href, { cache: 'no-store', signal });
    if (!response.ok || !response.headers.get('content-type')?.includes('text/html')) return false;
    const html = new DOMParser().parseFromString(await response.text(), 'text/html');
    const next = html.querySelector(selector)?.getAttribute('src');
    return Boolean(next && next !== current);
  } catch {
    return false;
  }
}

function PageUnavailable() {
  let notice: HTMLElement | undefined;
  onSettled(() => {
    const controller = new AbortController();
    // The router writes the new hash after mounting this component. An active
    // fallback, rather than the old URL, identifies the pending request.
    void entryChanged(controller.signal).then(changed => {
      if (changed && !controller.signal.aborted && notice?.isConnected && !document.querySelector('dialog[open]')) {
        location.reload();
      }
    });
    return () => controller.abort();
  });
  return (
    <section ref={notice} class="cw-page" role="alert">
      <h1 class="cw-section-title">{t('pageUnavailable')}</h1>
      <div><Button variant="primary" onClick={() => location.reload()}>{t('pageReload')}</Button></div>
    </section>
  );
}

// An unhandled lazy import rejection can halt updates in the entire shell.
// Let the router commit the requested URL before offering recovery.
export function lazyPage<K extends string>(load: () => Promise<Record<K, Component>>, name: K) {
  return lazy(() => load().then(module => ({ default: module[name] }), () => ({ default: PageUnavailable })));
}
