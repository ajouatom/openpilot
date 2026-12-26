import type { Locale } from '@/shared/lib/shell-copy';

const ko = {
  copyTitle: '터미널 내용 복사', copyHint: '필요한 부분만 길게 눌러 고를 수도 있습니다.', copyAll: '복사', output: '터미널 내용',
  copied: '복사했습니다.', manual: '선택된 글을 길게 눌러 직접 복사해 주세요.',
  pasteTitle: '붙여넣기', pasteHint: '아래 칸을 길게 눌러 붙여넣으세요.', command: '붙여넣을 명령',
  insert: '입력만', run: '실행', close: '닫기',
};
const en: typeof ko = {
  copyTitle: 'Copy terminal output', copyHint: 'Press and hold to select only the part you need.', copyAll: 'Copy', output: 'Terminal output',
  copied: 'Copied.', manual: 'Press and hold the selected text to copy it.',
  pasteTitle: 'Paste', pasteHint: 'Press and hold the field below to paste.', command: 'Command to paste',
  insert: 'Insert only', run: 'Run', close: 'Close',
};
const zh: typeof ko = {
  copyTitle: '复制终端内容', copyHint: '也可以长按，只选择需要的部分。', copyAll: '复制', output: '终端内容',
  copied: '已复制。', manual: '请长按选中的文本手动复制。',
  pasteTitle: '粘贴', pasteHint: '请长按下方输入框进行粘贴。', command: '要粘贴的命令',
  insert: '仅输入', run: '运行', close: '关闭',
};

export const clipboardLabels: Record<Locale, typeof ko> = { ko, en, 'zh-Hans': zh };
