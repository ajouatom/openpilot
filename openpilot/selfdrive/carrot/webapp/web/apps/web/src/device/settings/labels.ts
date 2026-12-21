import { enShell, koShell, zhShell } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  settings: koShell.navSettings, readOnly: '읽기 전용', current: '현재 값', default: '기본값',
  unavailable: '값을 확인할 수 없음', empty: '표시할 설정이 없습니다.', children: '세부 설정',
  on: '켬', off: '끔', auto: '자동',
  draft: '변경할 값', decrease: '값 줄이기', increase: '값 늘리기', invalid: '정수를 입력해 주세요.',
  cancel: '취소', close: koShell.close, apply: '확인', save: '저장', saving: '저장 중…',
  saved: '저장된 값을 확인했습니다.', conflict: '기기 값이 변경되었습니다. 현재 값을 확인해 주세요.',
  failed: '저장하지 못했습니다.', unknown: '저장 여부를 확인할 수 없습니다. 현재 값을 확인해 주세요.',
};
type Copy = Record<keyof typeof ko, string>;
const en: Copy = {
  settings: enShell.navSettings, readOnly: 'Read only', current: 'Current value', default: 'Default',
  unavailable: 'Unavailable', empty: 'No settings to display.', children: 'Additional settings',
  on: 'On', off: 'Off', auto: 'Automatic',
  draft: 'New value', decrease: 'Decrease value', increase: 'Increase value', invalid: 'Enter a whole number.',
  cancel: 'Cancel', close: enShell.close, apply: 'OK', save: 'Save', saving: 'Saving…',
  saved: 'Saved and verified.', conflict: 'The value changed on the device. Check the current value.',
  failed: 'Could not save.', unknown: 'Could not confirm the save. Check the current value.',
};
const zh: Copy = {
  settings: zhShell.navSettings, readOnly: '只读', current: '当前值', default: '默认值',
  unavailable: '无法获取', empty: '没有可显示的设置。', children: '详细设置',
  on: '开启', off: '关闭', auto: '自动',
  draft: '新值', decrease: '减小数值', increase: '增大数值', invalid: '请输入整数。',
  cancel: '取消', close: zhShell.close, apply: '确定', save: '保存', saving: '正在保存…',
  saved: '已保存并验证。', conflict: '设备上的值已更改。请检查当前值。',
  failed: '保存失败。', unknown: '无法确认是否已保存。请检查当前值。',
};
export const copy = { ko, en, 'zh-Hans': zh };
