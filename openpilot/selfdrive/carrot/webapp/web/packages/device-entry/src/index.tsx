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
    checking: '서버 연결을 확인하고 있습니다.',
    offline: '서버에 연결할 수 없습니다. 기기와 같은 네트워크에 있는지 확인하세요.',
    incompatible: '서버가 이 버전의 웹을 지원하지 않습니다.',
    unpaired: '서버에 연결했습니다. 이 시험판에서는 기기 인증을 사용할 수 없습니다.',
    retry: '다시 확인',
  },
  en: {
    intro: 'Carrot Pilot setup',
    checking: 'Checking the server connection…',
    offline: 'Cannot reach the server. Check that you are on the same network as the device.',
    incompatible: 'This server does not support this version of the web app.',
    unpaired: 'Connected to the server. Device pairing is unavailable in this test build.',
    retry: 'Check again',
  },
  'zh-Hans': {
    intro: 'Carrot Pilot 初始设置',
    checking: '正在检查服务器连接。',
    offline: '无法连接服务器。请检查是否与设备连接到同一网络。',
    incompatible: '服务器不支持此版本的网页应用。',
    unpaired: '已连接服务器。此测试版本暂不支持设备配对。',
    retry: '重新检查',
  },
};

type State = 'checking' | Awaited<ReturnType<typeof discover>>;

// No session bootstrap yet. Never fall back to demo data or browser settings.
export function start(app: 'web' | 'intro') {
  const root = document.getElementById('root');
  if (!root) throw new Error('Missing root');
  const lang = navigator.language.split('-')[0];
  const locale = lang === 'zh' ? 'zh-Hans' : lang === 'ko' ? 'ko' : 'en';
  const text = messages[locale];
  document.documentElement.lang = locale;
  document.title = app === 'intro' ? text.intro : 'Carrot Web';
  const scheme = matchMedia('(prefers-color-scheme: light)');
  const applyTheme = () => { document.documentElement.dataset.theme = scheme.matches ? 'light' : 'dark'; };
  applyTheme();
  scheme.addEventListener('change', applyTheme);
  const icon = document.createElement('link');
  icon.rel = 'icon';
  icon.href = favicon;
  document.head.append(icon);

  render(() => {
    const [state, setState] = createSignal<State>('checking');
    const check = async () => {
      setState('checking');
      setState(await discover());
    };
    onSettled(() => { void check(); });
    return (
      <main class="cw-page">
        <img src={emblem} alt="" />
        <h1 class="cw-page-head__title">{document.title}</h1>
        <p role="status" aria-atomic="true">
          <Show when={state() === 'checking'}><Spinner size="sm" /></Show>
          {text[state()]}
        </p>
        <Button disabled={state() === 'checking'} onClick={() => void check()}>{text.retry}</Button>
      </main>
    );
  }, root);
}
