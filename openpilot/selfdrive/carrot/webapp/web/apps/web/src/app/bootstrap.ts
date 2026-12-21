import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import './app.css';
import '@carrot/ui/styles.css';

import { faviconUrl } from '@/shared/brand';
import { initLocale } from '@/shared/i18n';
import { initTheme } from '@/shared/theme';

function installFavicon(): void {
  let link = document.querySelector<HTMLLinkElement>('link[rel="icon"]');
  if (!link) {
    link = document.createElement('link');
    link.rel = 'icon';
    document.head.appendChild(link);
  }
  link.type = 'image/svg+xml';
  link.href = faviconUrl;
}

function installInputModality(): void {
  const rootEl = document.documentElement;
  const onPointer = () => {
    rootEl.dataset.inputModality = 'pointer';
  };
  const onKeyDown = (event: KeyboardEvent) => {
    if (event.metaKey || event.ctrlKey || event.altKey) return;
    if (
      event.key === 'Tab' ||
      event.key === 'ArrowUp' ||
      event.key === 'ArrowDown' ||
      event.key === 'ArrowLeft' ||
      event.key === 'ArrowRight' ||
      event.key === 'Home' ||
      event.key === 'End' ||
      event.key === 'Enter' ||
      event.key === ' '
    ) {
      rootEl.dataset.inputModality = 'keyboard';
    }
  };
  window.addEventListener('pointerdown', onPointer, true);
  window.addEventListener('keydown', onKeyDown, true);
}

installFavicon();
installInputModality();
initTheme();
initLocale();
