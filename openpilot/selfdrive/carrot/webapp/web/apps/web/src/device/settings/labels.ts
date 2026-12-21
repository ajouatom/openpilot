import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  settings: koShell.navSettings, readOnly: '읽기 전용', current: '현재 값', default: '기본값',
  unavailable: '값을 확인할 수 없음', empty: '표시할 설정이 없습니다.', children: '세부 설정',
  on: '켬', off: '끔', auto: '자동',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  settings: enShell.navSettings, readOnly: 'Read only', current: 'Current value', default: 'Default',
  unavailable: 'Unavailable', empty: 'No settings to display.', children: 'Additional settings',
  on: 'On', off: 'Off', auto: 'Automatic',
};
const zh: Copy = {
  settings: zhShell.navSettings, readOnly: '只读', current: '当前值', default: '默认值',
  unavailable: '无法获取', empty: '没有可显示的设置。', children: '详细设置',
  on: '开启', off: '关闭', auto: '自动',
};
export const copy = { ko, en, 'zh-Hans': zh };
