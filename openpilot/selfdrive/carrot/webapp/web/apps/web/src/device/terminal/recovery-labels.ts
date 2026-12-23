import type { Locale } from '../../shared/lib/shell-copy/index.ts';

const ko = {
  title: '복구', address: '복구 주소', open: '복구 열기', newTab: '새 탭에서 열림',
  copy: '복구 주소 복사', shortCopy: '복사', copied: '복구 주소를 복사했습니다.', manual: '선택한 복구 주소를 직접 복사하세요.',
};

const en: typeof ko = {
  title: 'Recovery', address: 'Recovery URL', open: 'Open recovery', newTab: 'Opens in a new tab',
  copy: 'Copy recovery URL', shortCopy: 'Copy', copied: 'Recovery URL copied.', manual: 'Copy the selected recovery URL manually.',
};

const zh: typeof ko = {
  title: '恢复', address: '恢复地址', open: '打开恢复页面', newTab: '在新标签页中打开',
  copy: '复制恢复地址', shortCopy: '复制', copied: '已复制恢复地址。', manual: '请手动复制选中的恢复地址。',
};

export const recoveryLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
