import { enShell, koShell, zhShell } from '@/shared/lib/shell-copy';
import { NAV_ITEMS } from '@/shared/ui/shell';
import type { DeviceRoute } from './navigation';

const ko = {
  ...koShell,
  setupFirst: '초기 설정', searchMenus: '메뉴와 설정 검색', update: '업데이트', git: '고급 Git',
  models: '모델·eGPU', backup: '백업·복원', diagnostics: '진단·연결', danger: '전원·초기화',
  bluetooth: '블루투스 리모컨', assistant: '원격 지원', obd: 'OBD 진단',
  settingsLoading: '설정을 불러오는 중입니다.', settingsFailed: '설정을 불러올 수 없습니다.',
  settingsUnsupported: '이 서버에서는 설정 조회를 지원하지 않습니다.',
  trip: '주행 요약', replay: '영상 재생',
};
type Labels = Record<keyof typeof ko, string>;
const en: Labels = {
  ...enShell,
  setupFirst: 'Initial setup', searchMenus: 'Search menus and settings', update: 'Updates', git: 'Advanced Git',
  models: 'Models and eGPU', backup: 'Backup and restore', diagnostics: 'Diagnostics and connections',
  danger: 'Power and reset', bluetooth: 'Bluetooth remote', assistant: 'Remote support',
  obd: 'OBD diagnostics',
  settingsLoading: 'Loading settings…', settingsFailed: 'Could not load settings.',
  settingsUnsupported: 'This server does not support reading settings.',
  trip: 'Trip summary', replay: 'Video player',
};
const zh: Labels = {
  ...zhShell,
  setupFirst: '初始设置', searchMenus: '搜索菜单和设置', update: '更新', git: '高级 Git',
  models: '模型和 eGPU', backup: '备份和还原', diagnostics: '诊断与连接', danger: '电源和重置',
  bluetooth: '蓝牙遥控器', assistant: '远程支持', obd: 'OBD 诊断',
  settingsLoading: '正在加载设置。', settingsFailed: '无法加载设置。',
  settingsUnsupported: '此服务器不支持读取设置。',
  trip: '行程摘要', replay: '视频播放',
};
export const labels = { ko, en, 'zh-Hans': zh };
export type Menu = { href: string; labelKey: keyof Labels; parent?: string };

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
  ...NAV_ITEMS,
  { href: '/navigation', labelKey: 'driveNaviTitle', parent: '/drive' },
  ...children('/logs', { '?filter=dashcam': 'logsFilterDashcam', '?filter=screen': 'logsFilterScreen' }),
  ...systemGroups.flatMap(group => group.items),
  ...children('/system/update', { '/git': 'git' }),
  ...children('/system/diagnostics', { '/bluetooth': 'bluetooth', '/obd': 'obd', '/assistant': 'assistant' }),
];

export function currentMenu(route: DeviceRoute): Menu {
  const direct = menus.find(item => item.href === route.href);
  if (direct) return direct;
  if (route.path.startsWith('/logs/trips/')) return { ...route, labelKey: 'trip', parent: '/logs' };
  if (route.page === 'logs' && new URL(route.href, location.origin).searchParams.has('video')) {
    return { ...route, labelKey: 'replay', parent: '/logs' };
  }
  return menus.find(item => item.href === route.path) ?? menus.find(item => item.href === '/' + route.page)!;
}

export function topMenu(route: DeviceRoute) {
  const path = route.page === 'navigation' ? '/drive' : '/' + route.page;
  return NAV_ITEMS.find(item => item.href === path)!;
}

export function submenu(menu: Menu) {
  return menus.filter(item => item.parent === menu.href);
}

export function parentMenu(menu: Menu) {
  return menus.find(item => item.href === menu.parent);
}

const normalize = (value: string) => value.toLowerCase().replace(/[\s·]/g, '');
const index = menus.map(item => ({
  item,
  names: [ko, en, zh].map(copy => normalize(copy[item.labelKey]
    + (item.labelKey === 'setupDevice' ? ' ' + copy.setupDeviceDetails : ''))),
}));

export function searchMenus(search: string) {
  const query = normalize(search);
  if (!query) return [];
  return index.filter(entry => entry.names.some(name => name.includes(query))).map(entry => entry.item);
}
