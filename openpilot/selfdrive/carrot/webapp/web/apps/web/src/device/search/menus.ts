import { LOCALES, type Locale } from '../../shared/lib/shell-copy/index.ts';
import { driveLayoutCopy } from '../../shared/lib/drive-copy/index.ts';
import { deviceGroups } from '../../shared/lib/stock-copy/index.ts';
import { overviewLabels } from '../diagnostics/overview-labels.ts';
import { toolsLabels } from '../drive/tools-labels.ts';
import { auditHref, destinationHref, favoritesHref, gitToolsPath, infoHref, labels, modifiedHref, profilesHref, visionPath } from '../menus.ts';
import { labels as backup } from '../backup/labels.ts';
import { labels as power } from '../power/labels.ts';
import { labels as system } from '../system/labels.ts';
import { labels as update } from '../update/labels.ts';
import { policyLabels } from '../update/policy-labels.ts';
import { createIndex, type Entry, type Result } from './rank.ts';

// Other everyday words for the same place.
const aliases = {
  ko: { navigation: '내비 네비 네비게이션 지도 검색 길찾기', remote: '페어링 키 등록 매핑', vehicle: '핑거프린트', logs: '전송 다운로드', files: '파일 정보', state: '기기 상태', account: '연결', angle: '카메라 각도 보정 캘리브레이션 피치 요 롤 거치' },
  en: { navigation: 'navigation directions map search', remote: 'pairing key mapping', vehicle: 'fingerprint', logs: 'send download', files: 'file info', state: 'device status', account: 'connection', angle: 'camera angle calibration pitch yaw roll mount' },
  'zh-Hans': { navigation: '导航 地图 搜索 路线', remote: '配对 按键 映射', vehicle: '指纹', logs: '发送 下载', files: '文件信息', state: '设备状态', account: '连接', angle: '摄像头 角度 校准 俯仰 偏航 横滚 支架' },
} satisfies Record<Locale, unknown>;

// A word from another language still finds the menu, but the name on screen decides the order.
const everywhere = (name: (locale: Locale) => string) => LOCALES.map(item => name(item.id));

function entries(locale: Locale): Entry[] {
  const t = labels[locale];
  const { details } = system[locale];
  const tools = overviewLabels[locale];
  const also = aliases[locale];
  const git = update[locale];
  const auto = policyLabels[locale];
  // The tasks inside a screen lead to the screen. Nothing runs from here.
  const tasks = {
    update: [git.check, git.versions, git.install, git.branches, git.history, 'pull'],
    models: [t.vision],
    backup: Object.values(backup[locale].rows).map(([title]) => title),
    diagnostics: [tools.destination, tools.assistant, t.sshKeys, t.mapbox, t.uploadServer,
      t.systemConsole, t.tmuxCapture, t.tmuxSend, t.clockSync, t.systemDeviceInfoTitle, ...everywhere(lang => labels[lang].diagReport)],
    danger: Object.values(power[locale].actions).map(([title]) => title),
  };
  const maintain = (key: 'update' | 'models' | 'backup' | 'diagnostics' | 'danger'): Entry => ({
    title: t[key], href: '/system/' + key, detail: t.navSystem + ' › ' + details[key],
    terms: [key, ...everywhere(lang => labels[lang][key]), ...tasks[key]],
  });
  const tool = (focus: string, title: keyof typeof t, detail: string, key: keyof typeof labels.ko, ...terms: string[]): Entry => ({
    title: t[title], href: '/system/diagnostics?focus=' + focus, detail, terms: [...everywhere(lang => labels[lang][key]), ...terms],
  });
  const page = (href: string, key: keyof typeof t, detail?: string, ...terms: string[]): Entry =>
    ({ href, title: t[key], detail, terms: [...everywhere(lang => labels[lang][key]), ...terms] });
  const layout = driveLayoutCopy[locale];
  return [
    page('/drive', 'navDrive', undefined, 'drive', layout.driveSound, toolsLabels[locale].record, layout.driveControlDock),
    page('/logs', 'navLogs', undefined, 'logs'),
    page('/settings', 'navSettings', undefined, 'settings'),
    page('/system', 'navSystem', undefined, 'system', t.systemDeviceInfoTitle, also.state),
    page('/terminal', 'navTerminal', undefined, 'terminal', 'shell', 'SSH'),
    page('/system/vehicle', 'appVehicle', t.navSystem, details.appVehicle, also.vehicle),
    page('/system/device', 'setupDevice', details.setupDevice, t.dvDevice, ...everywhere(lang => labels[lang].setupDeviceDetails)),
    page('/system/navigation', 'prefNavigation', details.prefNavigation),
    // The first group is what the screen opens with, so the screen itself stands for it.
    ...deviceGroups.slice(1).map(({ id, title }) => page('/system/device?group=' + id, title, t.setupDevice)),
    tool('ssh-keys', 'sshKeys', tools.sshDetail, 'sshKeys', ...everywhere(lang => labels[lang].sshLookup)),
    tool('mapbox-token', 'mapbox', tools.mapboxDetail, 'mapbox'),
    tool('upload', 'uploadServer', tools.uploadDetail, 'uploadServer'),
    tool('system-console', 'systemConsole', tools.consoleDetail, 'systemConsole'),
    tool('tmux-capture', 'tmuxCapture', tools.captureDetail, 'tmuxCapture'),
    tool('tmux-send', 'tmuxSend', tools.sendDetail, 'tmuxSend'),
    tool('time-sync', 'clockSync', tools.clockDetail, 'clockSync'),
    page(infoHref, 'systemDeviceInfoTitle', tools.infoDetail),
    page('/system/diagnostics/assistant', 'assistant', tools.assistantDetail, 'ChatGPT', also.account, 'assistant', ...everywhere(lang => overviewLabels[lang].assistant)),
    page('/system/diagnostics/mount', 'mount', tools.mountDetail, also.angle, 'calibration'),
    page('/system/diagnostics/obd', 'obd', t.navSystem, 'OBD2', 'BLE', 'DTC'),
    page(visionPath, 'vision', t.navSystem, 'xiaoge', 'ONNX'),
    page(auditHref, 'audit', t.navSettings, 'fingerprint'),
    page(destinationHref, 'systemNavi', tools.destinationDetail, also.navigation, 'navigation', 'Mapbox', ...everywhere(lang => labels[lang].destination)),
    page('/system/diagnostics/bluetooth', 'bluetooth', tools.bluetoothDetail, also.remote, 'Bluetooth', 'HID'),
    { href: '/drive?panel=layout', title: layout.driveLayoutTitle, detail: t.navDrive,
      terms: [...everywhere(lang => driveLayoutCopy[lang].driveLayoutTitle), layout.driveLayoutHud, layout.driveLayoutMode,
        layout.driveLayoutRatio, layout.driveContentVision, layout.driveContentNavigation, layout.driveContentInsights] },
    page('/logs', 'logsFilterDashcam', t.navLogs, also.logs),
    page('/logs?filter=screen', 'logsFilterScreen', t.navLogs, also.files),
    page(favoritesHref, 'favorites', t.navSettings),
    page(modifiedHref, 'modified', t.navSettings),
    page(profilesHref, 'profile', t.navSettings),
    ...(['update', 'models', 'backup', 'diagnostics', 'danger'] as const).map(maintain),
    page(gitToolsPath, 'git', t.navSystem + ' › ' + t.update, git.branches, git.history, git.repository, git.restore),
    { href: '/system/update', title: auto.pull, detail: t.navSystem, terms: [...everywhere(lang => policyLabels[lang].pull), auto.reboot] },
  ];
}

const indexes = new Map<Locale, ReturnType<typeof createIndex>>();

export function searchMenus(query: string, locale: Locale = 'ko'): Result[] {
  let index = indexes.get(locale);
  if (!index) indexes.set(locale, index = createIndex(entries(locale)));
  return index(query);
}
