import '@carrot/tokens/tokens.css';
import '@carrot/brand/fonts.css';
import '@carrot/ui/styles.css';
import './styles.css';

import emblem from '@carrot/brand/assets/mark/carrot-emblem-square.svg?url';
import favicon from '@carrot/brand/assets/icons/favicon.svg?url';
import { Button, Spinner } from '@carrot/ui';
import { render } from '@solidjs/web';
import { createSignal, onSettled, Show } from 'solid-js';
import type { Capabilities } from '@carrot/protocol';
import { discover } from './discovery';
import { createVehicleSource } from './vehicle';
export { createVehicleSource };

const messages = {
  ko: {
    intro: 'Carrot Pilot 첫 설정',
    vehicle: '차량 선택', pending: '다음에 기기를 다시 시작하면 적용됩니다.',
    vehicleError: '차량 정보를 불러올 수 없습니다.',
    web: 'Carrot Web으로 돌아가기',
    checking: '서버 연결을 확인하고 있습니다.',
    offline: '서버에 연결할 수 없습니다. 기기와 같은 네트워크에 있는지 확인하세요.',
    incompatible: '서버가 이 버전의 웹을 지원하지 않습니다.',
    connected: '서버에 연결했습니다.',
    retry: '다시 확인',
  },
  en: {
    intro: 'Carrot Pilot setup',
    vehicle: 'Select vehicle', pending: 'Applies after the next restart.',
    vehicleError: 'Could not load vehicle information.',
    web: 'Back to Carrot Web',
    checking: 'Checking the server connection…',
    offline: 'Cannot reach the server. Check that you are on the same network as the device.',
    incompatible: 'This server does not support this version of the web app.',
    connected: 'Connected to the server.',
    retry: 'Check again',
  },
  'zh-Hans': {
    intro: 'Carrot Pilot 初始设置',
    vehicle: '选择车辆', pending: '将在下次重启后生效。',
    vehicleError: '无法加载车辆信息。',
    web: '返回 Carrot Web',
    checking: '正在检查服务器连接。',
    offline: '无法连接服务器。请检查是否与设备连接到同一网络。',
    incompatible: '服务器不支持此版本的网页应用。',
    connected: '已连接服务器。',
    retry: '重新检查',
  },
};

type State = 'checking' | 'connected' | 'offline' | 'incompatible';

export type DeviceLocale = keyof typeof messages;
const localeKey = 'cw-device-locale';

// Browser display preferences are separate from the device settings file.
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

export function ConnectionStatus(props: {
  locale: DeviceLocale;
  onCapabilities?: (value: Capabilities | undefined) => void;
  hideConnected?: boolean;
  connectedLabel?: string;
}) {
  const [state, setState] = createSignal<State>('checking');
  const check = async () => {
    setState('checking');
    props.onCapabilities?.(undefined);
    const result = await discover();
    setState(typeof result === 'string' ? result : 'connected');
    if (typeof result !== 'string') props.onCapabilities?.(result);
  };
  onSettled(() => { void check(); });
  return (
    <Show when={!props.hideConnected || state() !== 'connected'}>
      <div class="device-connection" data-state={state()}>
        <p role="status" aria-atomic="true">
          <Show when={state() === 'checking'}><Spinner size="sm" /></Show>
          {state() === 'connected' && props.connectedLabel ? props.connectedLabel : messages[props.locale][state()]}
        </p>
        <Button size="sm" variant="secondary" disabled={state() === 'checking'} onClick={() => void check()}>
          {messages[props.locale].retry}
        </Button>
      </div>
    </Show>
  );
}

function IntroVehicle(props: { locale: DeviceLocale }) {
  const [caps, setCaps] = createSignal<Capabilities>();
  const source = createVehicleSource(caps);
  const text = messages[props.locale];
  return (
    <>
      <ConnectionStatus locale={props.locale} onCapabilities={setCaps} hideConnected={!!source.snapshot()} />
      <Show when={source.status() === 'error'}>
        <p role="alert">{text.vehicleError}</p>
      </Show>
      <Show when={source.snapshot()}>{data =>
        <>
          <p role="status">{data().selected || data().fingerprint}</p>
          <Show when={data().restart_required}><p class="cw-supporting-text">{text.pending}</p></Show>
          <a class="cw-btn cw-btn--secondary" href="/system/vehicle?from=intro">{text.vehicle}</a>
        </>
      }</Show>
    </>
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
      <IntroVehicle locale={locale} />
      <a class="cw-btn cw-btn--ghost" href="/">{text.web}</a>
    </main>
  ), root);
}
