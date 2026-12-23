import { enShell, koShell, zhShell, type Locale } from '../shared/lib/shell-copy/index.ts';
import { primaryMenus } from '../shared/ui/shell-menu/index.ts';
import { gitToolsPath } from '../shared/navigation/paths.ts';
import { deviceGroups } from '../shared/lib/stock-copy/index.ts';
import { copy } from './settings/labels.ts';
import { labels as stock } from './stock/labels.ts';
import { RECOVERY_PORT } from './terminal/recovery-address.ts';
import { recoveryLabels } from './terminal/recovery-labels.ts';
import type { DeviceRoute } from './routes';
export { gitToolsPath };

const ko = {
  ...koShell,
  consoleReport: '시스템 콘솔·진단 보고서', tmuxLog: 'tmux 캡처·전송', clockSync: '시간 동기화',
  vision: 'ONNX 진단', mapbox: 'Mapbox 키', sshKeys: 'SSH 키 관리', sshLookup: 'GitHub 공개키',
  setupFirst: '초기 설정', searchMenus: '메뉴와 설정 검색', update: '업데이트', git: '고급 Git',
  models: '모델·eGPU', backup: '백업·복원', diagnostics: '진단·연결', danger: '전원·초기화',
  bluetooth: '블루투스 리모컨', assistant: 'CarrotAssist 도우미', obd: 'OBD 진단',
  settingsLoading: '설정을 불러오는 중입니다.', settingsFailed: '설정을 불러올 수 없습니다.',
  settingsUnsupported: '이 서버에서는 설정 조회를 지원하지 않습니다.',
  trip: '주행 요약', replay: '영상 재생',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  ...enShell,
  consoleReport: 'System console and diagnostic report', tmuxLog: 'Capture and send tmux logs', clockSync: 'Time sync',
  vision: 'ONNX diagnostics', mapbox: 'Mapbox keys', sshKeys: 'Manage SSH keys', sshLookup: 'GitHub public keys',
  setupFirst: 'Initial setup', searchMenus: 'Search menus and settings', update: 'Updates', git: 'Advanced Git',
  models: 'Models and eGPU', backup: 'Backup and restore', diagnostics: 'Diagnostics and connections',
  danger: 'Power and reset', bluetooth: 'Bluetooth remote', assistant: 'CarrotAssist',
  obd: 'OBD diagnostics',
  settingsLoading: 'Loading settings…', settingsFailed: 'Could not load settings.',
  settingsUnsupported: 'This server does not support reading settings.',
  trip: 'Trip summary', replay: 'Video player',
};
const zh: Labels = {
  ...zhShell,
  consoleReport: '系统控制台与诊断报告', tmuxLog: '捕获并发送 tmux 日志', clockSync: '时间同步',
  vision: 'ONNX 诊断', mapbox: 'Mapbox 密钥', sshKeys: '管理 SSH 密钥', sshLookup: 'GitHub 公钥',
  setupFirst: '初始设置', searchMenus: '搜索菜单和设置', update: '更新', git: '高级 Git',
  models: '模型和 eGPU', backup: '备份和还原', diagnostics: '诊断与连接', danger: '电源和重置',
  bluetooth: '蓝牙遥控器', assistant: 'CarrotAssist 助手', obd: 'OBD 诊断',
  settingsLoading: '正在加载设置。', settingsFailed: '无法加载设置。',
  settingsUnsupported: '此服务器不支持读取设置。',
  trip: '行程摘要', replay: '视频播放',
};
function localize(locale: Locale, shell: Labels) {
  const { profile, audit, favorites } = copy[locale];
  const { dvDevice, dvNetwork, dvToggles, dvSoftware, dvDeveloper } = stock[locale];
  return { ...shell, profile, audit, favorites, dvDevice, dvNetwork, dvToggles, dvSoftware, dvDeveloper };
}
export const labels = { ko: localize('ko', ko), en: localize('en', en), 'zh-Hans': localize('zh-Hans', zh) };
export type Menu = { href: string; labelKey: keyof typeof labels.ko; parent?: string; detailKey?: keyof Labels };

export const auditHref = '/settings?panel=fingerprint';
export const profilesHref = '/settings?profiles=1';
export const favoritesHref = '/settings?group=__favorites';
export const infoHref = '/system?panel=info';
export const visionPath = '/xiaoge/';
export const sshKeysHref = '/system/diagnostics?focus=ssh-keys';
export const mapboxHref = '/system/diagnostics?focus=mapbox-token';
export const navigationDisplayPath = '/system/navigation';
const diagnosticFocus = {
  'system-console': 'consoleReport', 'tmux-capture': 'tmuxLog', 'time-sync': 'clockSync',
} as const;
export function diagnosticTool(route: DeviceRoute) {
  if (route.path !== '/system/diagnostics') return;
  const focus = new URLSearchParams(route.href.split('?')[1]).get('focus');
  if (focus === 'tmux-send') return focus;
  if (focus && Object.hasOwn(diagnosticFocus, focus)) return focus as keyof typeof diagnosticFocus;
}
const systemNavi = '/navigation?from=system';

const children = (parent: string, links: Record<string, keyof Labels>): Menu[] =>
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

const menus: readonly Menu[] = [
  ...primaryMenus,
  { href: '/navigation', labelKey: 'driveNaviTitle', parent: '/drive' },
  { href: sshKeysHref, labelKey: 'sshKeys', parent: '/system/diagnostics' },
  { href: mapboxHref, labelKey: 'mapbox', parent: '/system/diagnostics' },
  { href: systemNavi, labelKey: 'driveNaviTitle', parent: '/system/diagnostics' },
  ...children('/logs', { '?filter=dashcam': 'logsFilterDashcam', '?filter=screen': 'logsFilterScreen' }),
  ...systemGroups.flatMap(group => group.items),
  { href: visionPath, labelKey: 'vision', parent: '/system/models' },
  { href: gitToolsPath, labelKey: 'git', parent: '/system/update' },
  ...children('/system/diagnostics', { '/bluetooth': 'bluetooth', '/obd': 'obd', '/assistant': 'assistant' }),
  ...Object.entries(diagnosticFocus).map(([focus, labelKey]) => ({
    href: '/system/diagnostics?focus=' + focus, labelKey, parent: '/system/diagnostics',
  })),
];

// These destinations already have a launcher or a tab in their parent screen.
const shortcuts: Menu[] = [
  { href: infoHref, labelKey: 'systemDeviceInfoTitle', detailKey: 'navSystem' },
  { href: profilesHref, labelKey: 'profile', detailKey: 'navSettings' },
  { href: auditHref, labelKey: 'audit', detailKey: 'navSettings' },
  { href: favoritesHref, labelKey: 'favorites', detailKey: 'navSettings' },
  ...deviceGroups.map(({ id, title }) => ({
    href: '/system/device?group=' + id, labelKey: title, detailKey: 'setupDevice' as const,
  })),
];
const byHref = new Map(menus.map(menu => [menu.href, menu]));
const destinations = new Set([...menus, ...shortcuts].map(menu => menu.href));
export const isMenuTarget = (href: string) => destinations.has(href);
export const rememberedMenus = new Set<string>(primaryMenus.filter(item => item.href !== '/terminal').map(item => item.href));

export function currentMenu(route: DeviceRoute): Menu {
  const direct = byHref.get(diagnosticTool(route) === 'tmux-send'
    ? '/system/diagnostics?focus=tmux-capture' : route.href);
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
  const path = route.page === 'navigation' ? (route.href === systemNavi ? '/system' : '/drive') : '/' + route.page;
  return primaryMenus.find(item => item.href === path)!;
}

export function submenu(menu: Menu) {
  return menus.filter(item => item.parent === menu.href);
}

export function parentMenu(menu: Menu) {
  return menu.parent ? byHref.get(menu.parent) : undefined;
}

const normalize = (value: string) => value.toLowerCase().replace(/[\s·]/g, '');
const recoveryNames = [RECOVERY_PORT, ...Object.values(recoveryLabels).map(copy => normalize(copy.title))];
const index = [...shortcuts, ...menus.filter(item => item.href !== systemNavi)].map(item => ({
  item,
  names: Object.values(labels).map(copy => normalize(copy[item.labelKey]
    + (item.labelKey === 'setupDevice' ? ' ' + copy.setupDeviceDetails : '')
    + (item.href === sshKeysHref ? ' ' + copy.sshLookup : '')
    + (item.labelKey === 'assistant' ? ' ChatGPT' : '')
    + (item.href === visionPath ? ' xiaoge' : ''))).concat(item.href === '/terminal' ? recoveryNames : []),
}));

export function searchMenus(search: string) {
  const query = normalize(search);
  if (!query) return [];
  return index.filter(entry => entry.names.some(name => name.includes(query))).map(entry => entry.item);
}
