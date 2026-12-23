import { Button } from '@carrot/ui';
import { render } from '@solidjs/web';
import { createSignal, Show } from 'solid-js';
import emblem from '@carrot/brand/assets/icons/favicon-48.png?inline';
import { messages } from './messages';
import './handoff.css';

function preference(key: string) {
  try {
    return localStorage.getItem(key);
  } catch {
    return null;
  }
}

const saved = preference('cw-device-locale');
// Respect the legacy server's injected web setting without fetching settings.
const legacy = (window as Window & {
  __CARROT_BOOTSTRAP__?: { webSettings?: { web_language?: string } };
}).__CARROT_BOOTSTRAP__?.webSettings?.web_language;
const language = legacy === 'ko' || legacy === 'en' || legacy === 'zh'
  ? legacy : navigator.language.split('-')[0];
const locale = saved === 'ko' || saved === 'en' || saved === 'zh-Hans'
  ? saved : language === 'zh' ? 'zh-Hans' : language === 'ko' ? 'ko' : 'en';
const t = messages[locale];
document.documentElement.lang = locale;
const scheme = matchMedia('(prefers-color-scheme: light)');
const mode = preference('cw-device-theme-mode');
function updateTheme() {
  document.documentElement.dataset.theme = mode === 'light' || mode === 'dark'
    ? mode : scheme.matches ? 'light' : 'dark';
}
updateTheme();
scheme.addEventListener('change', updateTheme);
const recovery = new URL('/', location.href);
recovery.port = '6999';

async function request(path: string, method: 'GET' | 'POST') {
  const controller = new AbortController();
  const timeout = setTimeout(() => controller.abort(), 5000);
  try {
    const response = await fetch(path, {
      method, signal: controller.signal, cache: 'no-store', redirect: 'error',
    });
    const body = await response.json().catch(() => null);
    return { status: response.status, ok: response.ok, body };
  } catch {
    return undefined;
  } finally {
    clearTimeout(timeout);
  }
}

type State = 'idle' | 'sending' | 'checking' | 'waiting' | 'uncertain' | 'rejected' | 'unavailable';
const [state, setState] = createSignal<State>('idle');
const [sent, setSent] = createSignal(false);
const busy = () => ['sending', 'checking', 'waiting', 'uncertain'].includes(state());

async function probe(attempts: number) {
  for (let i = 0; i < attempts; i++) {
    if (i) await new Promise(resolve => setTimeout(resolve, 5000));
    const result = await request('/api/v1/health', 'GET');
    const build = result?.body?.server_build_id;
    if (result?.ok && typeof build === 'string' && build.trim()) {
      location.replace('/');
      return;
    }
  }
  setState('unavailable');
}

async function restart() {
  if (sent() || busy() || !window.confirm(t.confirm)) return;
  setSent(true);
  setState('sending');
  const result = await request('/api/reboot', 'POST');
  if (result && (result.body?.ok === false || (result.status >= 400 && result.status < 500))) {
    setSent(false);
    setState('rejected');
    return;
  }
  // The legacy server may disconnect before its response reaches the browser.
  setState(result?.ok && result.body?.ok === true ? 'waiting' : 'uncertain');
  await probe(24);
}

function check() {
  if (busy()) return;
  setState('checking');
  void probe(1);
}

render(() => (
  <main data-state={state()}>
    <img src={emblem} alt="" width="48" height="48" />
    <h1>{t.title}</h1>
    <p role="status" aria-atomic="true">{t[state()]}</p>
    <div class="actions">
      <Button class="restart" variant="primary" disabled={sent() || busy()} onClick={restart}>{t.restart}</Button>
      <Button class="check" disabled={busy()} onClick={check}>{t.check}</Button>
    </div>
    <Show when={state() === 'unavailable'}>
      <a href={recovery.href}>{t.recovery}</a>
    </Show>
  </main>
), document.getElementById('root')!);
