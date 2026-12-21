import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import '@carrot/ui/styles.css';
import './styles.css';

import emblem from '@carrot/brand/assets/mark/carrot-emblem-square.svg?url';
import favicon from '@carrot/brand/assets/icons/favicon.svg?url';
import { Button, Spinner } from '@carrot/ui';
import { render } from '@solidjs/web';
import { createSignal, onSettled, Show } from 'solid-js';
import { discover } from './discovery';

const messages = {
  ko: {
    intro: 'Carrot Pilot 첫 설정',
    web: 'Carrot Web으로 돌아가기',
    checking: '서버 연결을 확인하고 있습니다.',
    offline: '서버에 연결할 수 없습니다. 기기와 같은 네트워크에 있는지 확인하세요.',
    incompatible: '서버가 이 버전의 웹을 지원하지 않습니다.',
    unpaired: '서버에 연결했습니다. 이 시험판에서는 기기 인증을 사용할 수 없습니다.',
    retry: '다시 확인',
  },
  en: {
    intro: 'Carrot Pilot setup',
    web: 'Back to Carrot Web',
    checking: 'Checking the server connection…',
    offline: 'Cannot reach the server. Check that you are on the same network as the device.',
    incompatible: 'This server does not support this version of the web app.',
    unpaired: 'Connected to the server. Device pairing is unavailable in this test build.',
    retry: 'Check again',
  },
  'zh-Hans': {
    intro: 'Carrot Pilot 初始设置',
    web: '返回 Carrot Web',
    checking: '正在检查服务器连接。',
    offline: '无法连接服务器。请检查是否与设备连接到同一网络。',
    incompatible: '服务器不支持此版本的网页应用。',
    unpaired: '已连接服务器。此测试版本暂不支持设备配对。',
    retry: '重新检查',
  },
};

type State = 'checking' | Awaited<ReturnType<typeof discover>>;

export type DeviceLocale = keyof typeof messages;
const localeKey = 'cw-device-locale';

// Presentation preferences work before pairing. No credentials or device
// settings are read from browser storage.
export function deviceLocale(): DeviceLocale {
  try {
    const saved = localStorage.getItem(localeKey);
    if (saved === 'ko' || saved === 'zh-Hans' || saved === 'en') return saved;
  } catch { /* Storage may be disabled. */ }
  const language = navigator.language.split('-')[0];
  return language === 'zh' ? 'zh-Hans' : language === 'ko' ? 'ko' : 'en';
}

export function rememberLocale(locale: DeviceLocale) {
  try { localStorage.setItem(localeKey, locale); } catch { /* Session only. */ }
}

export function ConnectionStatus(props: { locale: DeviceLocale }) {
  const [state, setState] = createSignal<State>('checking');
  const check = async () => {
    setState('checking');
    setState(await discover());
  };
  onSettled(() => { void check(); });
  return (
    <div class="device-connection">
      <p role="status" aria-atomic="true">
        <Show when={state() === 'checking'}><Spinner size="sm" /></Show>
        {messages[props.locale][state()]}
      </p>
      <Button size="sm" variant="secondary" disabled={state() === 'checking'} onClick={() => void check()}>
        {messages[props.locale].retry}
      </Button>
    </div>
  );
}

export function startIntro() {
  const root = document.getElementById('root');
  if (!root) throw new Error('Missing root');
  root.classList.add('device-intro');
  const locale = deviceLocale();
  const text = messages[locale];
  document.documentElement.lang = locale;
  document.title = text.intro;
  const scheme = matchMedia('(prefers-color-scheme: light)');
  const applyTheme = () => {
    let mode: string | null = null;
    try { mode = localStorage.getItem('cw-device-theme-mode'); } catch { /* Use OS theme. */ }
    document.documentElement.dataset.theme = mode === 'light' || mode === 'dark'
      ? mode : scheme.matches ? 'light' : 'dark';
  };
  applyTheme();
  scheme.addEventListener('change', applyTheme);
  const icon = document.createElement('link');
  icon.rel = 'icon';
  icon.href = favicon;
  document.head.append(icon);

  render(() => (
    <main class="cw-page">
      <img src={emblem} alt="" />
      <h1 class="cw-page-head__title">{text.intro}</h1>
      <ConnectionStatus locale={locale} />
      <a class="cw-btn cw-btn--ghost" href="/">{text.web}</a>
    </main>
  ), root);
}
