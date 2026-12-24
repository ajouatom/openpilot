// Pre-paint theme + locale. Keep this inline script minimal; production CSP
// will allow it by build-hash rather than 'unsafe-inline'.
(function () {
  try {
    var mode = localStorage.getItem('cw-theme-mode');
    var saved = localStorage.getItem('cw-theme');
    var prefersLight = window.matchMedia && window.matchMedia('(prefers-color-scheme: light)').matches;
    var theme;
    if (mode === 'light' || mode === 'dark') theme = mode;
    else if (mode !== 'system' && (saved === 'light' || saved === 'dark')) theme = saved;
    else theme = prefersLight ? 'light' : 'dark';
    document.documentElement.dataset.theme = theme;
    var locale = localStorage.getItem('cw-locale');
    if (locale === 'ko' || locale === 'en' || locale === 'zh-Hans') {
      document.documentElement.lang = locale;
    }
  } catch (error) {
    // Keep markup defaults (dark theme, Korean).
  }
})();
