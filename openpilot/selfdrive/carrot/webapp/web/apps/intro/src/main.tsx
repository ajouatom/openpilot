import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import '@carrot/brand/badge-font.css';
import './app/app.css';
import '@carrot/ui/styles.css';
import './pages/intro/intro.css';

import { render } from '@solidjs/web';
import { Router } from './app/router';
import { faviconUrl } from './shared/brand';
import { initLocale } from './shared/i18n';
import { initTheme } from './shared/theme';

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

installFavicon();
initTheme();
initLocale();

const root = document.getElementById('root');
if (!root) throw new Error('Root element #root is missing');

render(() => <Router>{(props) => props.children}</Router>, root);
