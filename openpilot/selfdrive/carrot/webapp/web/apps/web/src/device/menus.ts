import { enShell, koShell, zhShell, type Locale } from '../shared/lib/shell-copy/index.ts';
import { primaryMenus } from '../shared/ui/shell-menu/index.ts';
import { gitToolsPath } from '../shared/navigation/paths.ts';
import { deviceGroups } from '../shared/lib/stock-copy/index.ts';
import { copy } from './settings/labels.ts';
import { labels as stock } from './stock/labels.ts';
import type { DeviceRoute } from './routes';
export { gitToolsPath };

const ko = {
  ...koShell,
  systemConsole: '시스템 콘솔', diagReport: '진단 보고서', tmuxCapture: 'tmux 캡처', tmuxSend: 'tmux 전송', clockSync: '시간 동기화',
  uploadServer: '업로드 서버', systemNavi: 'Carrot 내비게이션',
  vision: 'ONNX 진단', mapbox: 'Mapbox 토큰', sshKeys: 'SSH 키', sshLookup: 'GitHub 공개키',
  setupFirst: '초기 설정', searchMenus: '메뉴·설정·날짜·파일명 검색', update: '업데이트', git: '고급 Git',
  models: '모델·eGPU', backup: '백업·복원', diagnostics: '진단·연결', danger: '전원·초기화',
  bluetooth: '블루투스 리모컨', assistant: 'CarrotAssist', obd: 'OBD 진단기', mount: '설치 각도',
  settingsLoading: '설정을 불러오는 중…', settingsFailed: '설정을 불러오지 못했습니다.',
  settingsUnsupported: '이 서버에서는 설정 조회를 지원하지 않습니다.',
  trip: '주행 요약', replay: '영상 재생', destination: '목적지',
  systemBackToList: '시스템 목록으로', toDiagnostics: '진단으로 돌아가기', updateTip: '업데이트 가능',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  ...enShell,
  systemConsole: 'System console', diagReport: 'Diagnostic report', tmuxCapture: 'tmux capture', tmuxSend: 'tmux send', clockSync: 'Sync time',
  uploadServer: 'Upload server', systemNavi: 'Carrot Navigation',
  vision: 'ONNX diagnostics', mapbox: 'Mapbox token', sshKeys: 'SSH keys', sshLookup: 'GitHub public keys',
  setupFirst: 'Initial setup', searchMenus: 'Menu, setting, date or file', update: 'Update', git: 'Advanced Git',
  models: 'Models · eGPU', backup: 'Backup & restore', diagnostics: 'Diagnostics & connections',
  danger: 'Power & reset', bluetooth: 'Bluetooth remotes', assistant: 'CarrotAssist',
  obd: 'OBD diagnostics', mount: 'Mounting angle',
  settingsLoading: 'Loading settings…', settingsFailed: 'Could not load settings.',
  settingsUnsupported: 'This server does not support reading settings.',
  trip: 'Trip summary', replay: 'Video player', destination: 'Destination',
  systemBackToList: 'Back to system', toDiagnostics: 'Back to diagnostics', updateTip: 'Update available',
};
const zh: Labels = {
  ...zhShell,
  systemConsole: '系统控制台', diagReport: '诊断报告', tmuxCapture: 'tmux 捕获', tmuxSend: 'tmux 发送', clockSync: '同步时间',
  uploadServer: '上传服务器', systemNavi: 'Carrot 导航',
  vision: 'ONNX 诊断', mapbox: 'Mapbox 令牌', sshKeys: 'SSH 密钥', sshLookup: 'GitHub 公钥',
  setupFirst: '初始设置', searchMenus: '搜索菜单、设置、日期或文件名', update: '更新', git: '高级 Git',
  models: '模型·eGPU', backup: '备份与恢复', diagnostics: '诊断与连接', danger: '电源与重置',
  bluetooth: '蓝牙遥控器', assistant: 'CarrotAssist', obd: 'OBD 诊断', mount: '安装角度',
  settingsLoading: '正在加载设置…', settingsFailed: '无法加载设置。',
  settingsUnsupported: '此服务器不支持读取设置。',
  trip: '行程摘要', replay: '视频播放', destination: '目的地',
  systemBackToList: '返回系统列表', toDiagnostics: '返回诊断', updateTip: '有可用更新',
};
function localize(locale: Locale, shell: Labels) {
  const { profile, audit, favorites, modified } = copy[locale];
  const { dvDevice, dvNetwork, dvToggles, dvSoftware, dvDeveloper } = stock[locale];
  return { ...shell, profile, audit, favorites, modified, dvDevice, dvNetwork, dvToggles, dvSoftware, dvDeveloper };
}
export const labels = { ko: localize('ko', ko), en: localize('en', en), 'zh-Hans': localize('zh-Hans', zh) };
export type Menu = { href: string; labelKey: keyof typeof labels.ko; parent?: string };

export const auditHref = '/settings?panel=fingerprint';
export const profilesHref = '/settings?profiles=1';
export const favoritesHref = '/settings?group=__favorites';
export const modifiedHref = '/settings?group=__modified';
export const infoHref = '/system?panel=info';
export const destinationHref = '/drive?panel=destination';
export const modelsPath = '/system/models';
/** The diagnostics tab. The old `/xiaoge/` address still opens it. */
export const visionPath = modelsPath + '?panel=onnx';
export const isVision = ({ path, href }: { path: string; href: string }) =>
  path === modelsPath && new URLSearchParams(href.split('?')[1]).get('panel') === 'onnx';
export const sshKeysHref = '/system/diagnostics?focus=ssh-keys';
export const mapboxHref = '/system/diagnostics?focus=mapbox-token';
export const navigationDisplayPath = '/system/navigation';
// These rows open in place on the diagnostics page.
const diagnosticFocus = ['ssh-keys', 'mapbox-token', 'upload', 'system-console', 'tmux-capture', 'tmux-send', 'time-sync'];
export const systemNavi = '/navigation?from=system';

const children = <Key extends keyof Labels>(parent: string, links: Record<string, Key>): (Menu & { labelKey: Key })[] =>
  Object.entries(links).map(([suffix, labelKey]) => ({ href: parent + suffix, parent, labelKey }));

export const systemGroups = [
  { title: 'systemGroupMaintain', items: children('/system', {
    '/update': 'update', '/models': 'models', '/backup': 'backup',
  }) },
  { title: 'systemGroupSupport', items: children('/system', {
    '/diagnostics': 'diagnostics', '/danger': 'danger',
  }) },
  { title: 'setupGroup', items: children('/system', {
    '/vehicle': 'appVehicle', '/device': 'setupDevice', '/navigation': 'prefNavigation',
  }) },
] as const;
export type SystemMenuKey = (typeof systemGroups)[number]['items'][number]['labelKey'];

const menus: readonly Menu[] = [
  ...primaryMenus,
  { href: '/navigation', labelKey: 'destination', parent: '/drive' },
  { href: systemNavi, labelKey: 'destination', parent: '/system/diagnostics' },
  ...children('/logs', { '?filter=dashcam': 'logsFilterDashcam', '?filter=screen': 'logsFilterScreen' }),
  ...systemGroups.flatMap((group): readonly Menu[] => group.items),
  { href: gitToolsPath, labelKey: 'git', parent: '/system/update' },
  ...children('/system/diagnostics', { '/bluetooth': 'bluetooth', '/mount': 'mount', '/obd': 'obd', '/assistant': 'assistant' }),
];

// These destinations already have a launcher or a tab in their parent screen.
const shortcuts = [
  destinationHref, infoHref, profilesHref, auditHref, favoritesHref, modifiedHref, visionPath,
  ...diagnosticFocus.map(focus => '/system/diagnostics?focus=' + focus),
  ...deviceGroups.map(({ id }) => '/system/device?group=' + id),
];
const byHref = new Map(menus.map(menu => [menu.href, menu]));
const destinations = new Set([...menus.map(menu => menu.href), ...shortcuts]);
export const isMenuTarget = (href: string) => destinations.has(href);
export const rememberedMenus = new Set<string>(primaryMenus.filter(item => item.href !== '/terminal').map(item => item.href));

export function currentMenu(route: DeviceRoute): Menu {
  const direct = byHref.get(route.href);
  if (direct) return direct;
  if (route.path.startsWith('/logs/trips/')) return { ...route, labelKey: 'trip', parent: '/logs' };
  if (route.path === '/logs') {
    const params = new URLSearchParams(route.href.split('?')[1]);
    if (params.has('video')) return { ...route, labelKey: 'replay', parent: '/logs' };
    const filter = params.get('filter');
    if (filter) return byHref.get('/logs?filter=' + filter)!;
  }
  return byHref.get(route.path) ?? byHref.get('/' + route.page)!;
}

export function topMenu(route: DeviceRoute) {
  // Choosing a destination is part of driving, also when it was opened from diagnostics.
  const path = route.page === 'navigation' ? '/drive' : '/' + route.page;
  return primaryMenus.find(item => item.href === path)!;
}

export function submenu(menu: Menu) {
  return menus.filter(item => item.parent === menu.href);
}

export function parentMenu(menu: Menu) {
  return menu.parent ? byHref.get(menu.parent) : undefined;
}
