const pages = {
  carrot: '/drive',
  setting: '/settings',
  tools: '/system',
  logs: '/logs',
  terminal: '/terminal',
} as const;
type InitialPage = keyof typeof pages;
const key = 'cw-last-page-v1';

/** Never reopen confirmations, searches, specific videos or a preview from history. */
export function rememberPage(path: string) {
  const page = path === '/navigation' ? 'carrot'
    : (Object.keys(pages) as InitialPage[]).find(id => path === pages[id] || path.startsWith(pages[id] + '/'));
  if (page) {
    try { localStorage.setItem(key, page); } catch { /* No persistent storage. */ }
  }
}

export function resolveStartPage() {
  if (location.hash && location.hash !== '#/') return;
  let page: InitialPage = 'setting';
  try {
    const saved = localStorage.getItem(key);
    if (saved && Object.hasOwn(pages, saved)) page = saved as InitialPage;
  } catch { /* Default to settings. */ }
  history.replaceState(history.state, '', '#' + pages[page]);
}
